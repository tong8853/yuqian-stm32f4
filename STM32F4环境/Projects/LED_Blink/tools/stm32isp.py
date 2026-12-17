#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""STM32F4 串口 ISP 下载工具 (AN3155 协议, 8E1)

用法:
    python stm32isp.py probe  [-p COM9]
    python stm32isp.py flash  <hex文件> [-p COM9] [--no-verify] [--sector-only]
    python stm32isp.py read   <addr> <len> [-p COM9]

前提: BOOT0=1(3V3), BOOT1=0(GND), 按一下 RESET 进入系统存储器 Bootloader.
下载完成后需把 BOOT0 恢复 0, 再按 RESET 运行用户程序.
"""
import argparse
import os
import sys
import time

import serial

ACK = 0x79
NACK = 0x1F
SYNC = 0x7F

CMD_GET = 0x00
CMD_GET_ID = 0x02
CMD_READ = 0x11
CMD_GO = 0x21
CMD_WRITE = 0x31
CMD_ERASE = 0x43
CMD_EXT_ERASE = 0x44

STM32F4_PIDS = {
    0x0413: "STM32F40x/F41x (F405/407/415/417)",
    0x0419: "STM32F42x/F43x",
    0x0423: "STM32F401xB/C",
    0x0433: "STM32F401xD/E",
    0x0442: "STM32F446",
    0x0447: "STM32F722/F723",
}


class IspError(Exception):
    pass


class Stm32Isp:
    def __init__(self, port, baud=115200, timeout=180.0):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser = None
        self.verbose = True

    # ---------------- low level ----------------
    def open(self):
        self.ser = serial.Serial()
        self.ser.port = self.port
        self.ser.baudrate = self.baud
        self.ser.bytesize = serial.EIGHTBITS
        self.ser.parity = serial.PARITY_EVEN     # Bootloader 固定 8E1
        self.ser.stopbits = serial.STOPBITS_ONE
        self.ser.timeout = 0.5
        self.ser.write_timeout = 2.0
        # 本板 CH340 的 DTR#/RTS# 悬空, 必须保持不驱动
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def _read(self, n, timeout):
        self.ser.timeout = timeout
        data = self.ser.read(n)
        return data

    def _wait_ack(self, timeout=1.0, what=""):
        """等 ACK. 跳过 0x00: CH340 驱动会把校验错的字节替换成 0x00 塞进流里."""
        end = time.time() + timeout
        while time.time() < end:
            data = self._read(1, max(0.05, end - time.time()))
            if not data:
                continue
            b = data[0]
            if b == ACK:
                return True
            if b == NACK:
                raise IspError("收到 NACK%s" % (": " + what if what else ""))
            if b == 0x00:
                continue
            raise IspError("收到异常字节 0x%02X%s" % (b, (": " + what) if what else ""))
        raise IspError("等待 ACK 超时%s" % (": " + what if what else ""))

    def _read_exact(self, n, timeout=1.0):
        """严格读 n 个字节 (数据域里 0x00 是合法值, 不能跳过)."""
        out = b""
        end = time.time() + timeout
        while len(out) < n and time.time() < end:
            data = self._read(n - len(out), max(0.05, end - time.time()))
            if data:
                out += data
        return out

    def _send(self, data, delay=0.0):
        """delay>0 时逐字节发送并留间隔: 该片 Bootloader 对紧贴的命令字节会解析错."""
        if delay > 0:
            for b in data:
                self.ser.write(bytes([b]))
                self.ser.flush()
                time.sleep(delay)
        else:
            self.ser.write(bytes(data))
            self.ser.flush()

    @staticmethod
    def _xor(data):
        c = 0
        for b in data:
            c ^= b
        return c

    # ---------------- commands ----------------
    def sync(self, tries=3):
        """0x7F 同步. 返回 'ack' / 'nack'(已在Bootloader但状态异常) / None(无应答)."""
        for _ in range(tries):
            self.ser.reset_input_buffer()
            self._send([SYNC], 0.005)
            data = self._read(1, 0.6)
            if data == b"\x79":
                return "ack"
            if data == b"\x1f":
                return "nack"
            time.sleep(0.15)
        return None

    def connect(self, wait=3.0):
        """等待(可选)用户按复位后进入 Bootloader, 并校验 GET_ID 可用.

        板上 CH340 的 DTR/RTS 悬空, 无法软件复位, 所以这里持续 ping,
        用户按 RESET 的瞬间芯片重新做自动波特率, 之后即可正常通信.
        """
        deadline = time.time() + max(wait, 1.0)
        last = None
        while time.time() < deadline:
            st = self.sync(tries=1)
            if st is not None:
                try:
                    pid = self.get_id()
                    return pid
                except IspError as e:
                    last = e
                    time.sleep(0.25)
                    continue
            time.sleep(0.08)
        raise IspError("进入 Bootloader 失败%s —— 请确认 BOOT0=3V3/BOOT1=GND 后按一下复位"
                       % ((" (" + str(last) + ")") if last else ""))

    def get(self):
        """返回 (版本, 命令数). 帧: ACK, 版本, N, N+1 字节命令列表, ACK."""
        self.ser.reset_input_buffer()
        self._send([CMD_GET, 0xFF], 0.01)
        self._wait_ack(1.0, "GET")
        head = self._read_exact(2, 1.0)
        if len(head) != 2:
            raise IspError("GET 头字段不全")
        version = (head[0] >> 4, head[0] & 0x0F)
        count = head[1] + 1
        cmds = self._read_exact(count, 3.0)
        if len(cmds) != count:
            raise IspError("GET 命令列表不完整 (%d/%d)" % (len(cmds), count))
        self._wait_ack(1.0, "GET")
        return version, count

    def get_id(self):
        self.ser.reset_input_buffer()
        self._send([CMD_GET_ID, 0xFD], 0.01)
        self._wait_ack(1.0, "GET_ID")
        n = self._read_exact(1, 1.0)
        if not n:
            raise IspError("GET_ID 未返回长度")
        count = n[0] + 1
        pid = self._read_exact(count, 1.0)
        if len(pid) != count:
            raise IspError("GET_ID 未返回 PID")
        self._wait_ack(1.0, "GET_ID")
        value = 0
        for b in pid:
            value = (value << 8) | b
        return value

    def mass_erase(self):
        """Extended Erase 全片擦除 (0xFFFF 特殊值)."""
        self.ser.reset_input_buffer()
        self._send([CMD_EXT_ERASE, 0xBB], 0.01)
        self._wait_ack(1.0, "EXT_ERASE")
        self._send([0xFF, 0xFF, 0x00], 0.01)
        self._wait_ack(self.timeout, "mass erase")
        # 部分芯片擦除后还会多发一个 ACK
        extra = self._read(1, 0.2)
        if extra and extra[0] != ACK:
            pass

    def write_memory(self, addr, data):
        assert len(data) % 4 == 0 and 0 < len(data) <= 256
        self.ser.reset_input_buffer()
        self._send([CMD_WRITE, 0xCE], 0.01)
        self._wait_ack(1.0, "WRITE")
        ab = [(addr >> 24) & 0xFF, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF]
        self._send(ab + [self._xor(ab)], 0.005)
        self._wait_ack(1.0, "WRITE addr")
        payload = [len(data) - 1] + list(data)
        self._send(payload + [self._xor(payload)], 0.0002)
        self._wait_ack(5.0, "WRITE data")

    def read_memory(self, addr, length):
        out = bytearray()
        while length > 0:
            n = min(256, length)
            self.ser.reset_input_buffer()
            self._send([CMD_READ, 0xEE], 0.01)
            self._wait_ack(1.0, "READ")
            ab = [(addr >> 24) & 0xFF, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF]
            self._send(ab + [self._xor(ab)], 0.005)
            self._wait_ack(1.0, "READ addr")
            self._send([n - 1, (n - 1) ^ 0xFF], 0.01)
            self._wait_ack(1.0, "READ n")
            chunk = self._read(n, 2.0)
            if len(chunk) != n:
                raise IspError("READ 数据不完整 (%d/%d)" % (len(chunk), n))
            out += chunk
            addr += n
            length -= n
        return bytes(out)

    def go(self, addr=0x08000000):
        self.ser.reset_input_buffer()
        self._send([CMD_GO, 0xDE], 0.01)
        self._wait_ack(1.0, "GO")
        ab = [(addr >> 24) & 0xFF, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF]
        self._send(ab + [self._xor(ab)], 0.005)
        self._wait_ack(1.0, "GO addr")


# ---------------- Intel HEX ----------------
def hex_to_bin(path):
    mem = {}
    base = 0
    with open(path, "r", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(":"):
                continue
            raw = bytes.fromhex(line[1:])
            count, addr, rtype = raw[0], (raw[1] << 8) | raw[2], raw[3]
            payload = raw[4:4 + count]
            if rtype == 0x00:
                for i, b in enumerate(payload):
                    mem[base + addr + i] = b
            elif rtype == 0x04:
                base = ((payload[0] << 8) | payload[1]) << 16
            elif rtype == 0x02:
                base = ((payload[0] << 8) | payload[1]) << 4
            elif rtype == 0x01:
                break
    if not mem:
        raise IspError("HEX 文件为空: %s" % path)
    start = min(mem)
    end = max(mem) + 1
    buf = bytearray(0xFF for _ in range(end - start))
    for a, b in mem.items():
        buf[a - start] = b
    # 补齐到 4 字节对齐
    while len(buf) % 4:
        buf.append(0xFF)
    return start, bytes(buf)


def human(n):
    return "%.1f KB" % (n / 1024.0)


def do_probe(args):
    isp = Stm32Isp(args.port, args.baud)
    print("[1] 打开 %s @ %d 8E1 ..." % (args.port, args.baud))
    isp.open()
    print("[2] 同步 (最多等 %ds, 期间可按复位) ..." % args.wait)
    try:
        pid = isp.connect(args.wait)
    except IspError as e:
        isp.close()
        print("!! %s" % e)
        return 2
    print("    OK, 已握手")
    print("    芯片 PID = 0x%04X  ->  %s" % (pid, STM32F4_PIDS.get(pid, "未知/非F4")))
    isp.close()
    print("[3] 探测完成: 当前确实处于串口 ISP 下载模式")
    return 0


def do_flash(args):
    start, blob = hex_to_bin(args.hex)
    print("固件: %s" % os.path.basename(args.hex))
    print("      起始 0x%08X, 长度 %d 字节 (%s)" % (start, len(blob), human(len(blob))))
    if start != 0x08000000:
        print("!! 警告: 起始地址不是 0x08000000 (0x%08X)" % start)
    isp = Stm32Isp(args.port, args.baud)
    print("[1] 打开 %s @ %d 8E1 ..." % (args.port, args.baud))
    isp.open()
    print("[2] 同步 (最多等 %ds, 期间可按复位) ..." % args.wait)
    pid = isp.connect(args.wait)
    print("    PID=0x%04X (%s)" % (pid, STM32F4_PIDS.get(pid, "未知")))
    if pid not in STM32F4_PIDS:
        print("    !! 注意: 该 PID 不在已知 F4 列表中，仍继续")
    print("[3] 全片擦除 ...")
    t0 = time.time()
    isp.mass_erase()
    print("    擦除完成, 用时 %.1fs" % (time.time() - t0))
    print("[4] 写入 Flash ...")
    t0 = time.time()
    addr = start
    total = len(blob)
    written = 0
    while written < total:
        chunk = blob[written:written + 256]
        isp.write_memory(addr, chunk)
        addr += len(chunk)
        written += len(chunk)
        pct = written * 100 // total
        sys.stdout.write("\r    进度 %3d%%  %6d/%6d 字节" % (pct, written, total))
        sys.stdout.flush()
    print("\n    写入完成, 用时 %.1fs" % (time.time() - t0))
    if not args.no_verify:
        print("[5] 校验 ...")
        bad = 0
        off = 0
        while off < total:
            n = min(256, total - off)
            want = blob[off:off + n]
            ok = False
            for attempt in range(3):          # 线路有偶发噪声, 每块最多重读 3 次
                try:
                    if isp.read_memory(start + off, n) == want:
                        ok = True
                        break
                except IspError:
                    time.sleep(0.05)
            if not ok:
                bad += 1
                print("\n    块 0x%08X 校验不一致" % (start + off))
            off += n
            sys.stdout.write("\r    校验 %3d%%" % (off * 100 // total))
            sys.stdout.flush()
        print()
        if bad:
            raise IspError("校验失败: %d 个块不一致" % bad)
        print("    校验通过, 内容完全一致")
    if not args.no_go:
        print("[6] 跳转到用户程序 0x08000000 ...")
        try:
            isp.go(0x08000000)
        except IspError as e:
            print("    (GO 命令应答异常: %s，属正常现象，芯片已跳转)" % e)
    isp.close()
    print("\n完成. 现在把 BOOT0 拨回 0、BOOT1 保持 0，按一下 RESET，程序就开始跑了.")
    return 0


def do_read(args):
    isp = Stm32Isp(args.port, args.baud)
    isp.open()
    isp.connect(args.wait)
    addr = int(args.addr, 0)
    data = isp.read_memory(addr, args.len)
    isp.close()
    for i in range(0, len(data), 16):
        row = data[i:i + 16]
        print("%08X  %s  |%s|" % (
            addr + i,
            " ".join("%02X" % b for b in row),
            "".join(chr(b) if 32 <= b < 127 else "." for b in row)))
    return 0


def main():
    ap = argparse.ArgumentParser(description="STM32F4 串口 ISP 下载")
    ap.add_argument("action", choices=["probe", "flash", "read"])
    ap.add_argument("target", nargs="?", help="hex 文件 (flash 模式)")
    ap.add_argument("-p", "--port", default="COM9")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("--no-verify", action="store_true")
    ap.add_argument("--no-go", action="store_true")
    ap.add_argument("--wait", type=int, default=3, help="等待按复位/进入Bootloader的秒数")
    ap.add_argument("--addr", default="0x08000000")
    ap.add_argument("--len", type=int, default=64)
    args = ap.parse_args()

    try:
        if args.action == "probe":
            return do_probe(args)
        if args.action == "flash":
            if not args.target:
                ap.error("flash 模式需要 hex 文件路径")
            args.hex = args.target
            return do_flash(args)
        if args.action == "read":
            return do_read(args)
    except IspError as e:
        print("\n[失败] %s" % e)
        return 1
    except serial.SerialException as e:
        print("\n[串口错误] %s (端口被占用? FlyMcu/串口助手是否还开着)" % e)
        return 1
    except KeyboardInterrupt:
        print("\n已中断")
        return 130


if __name__ == "__main__":
    sys.exit(main())
