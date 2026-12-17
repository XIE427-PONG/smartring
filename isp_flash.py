#!/usr/bin/env python3
"""
STM32F103 串口 ISP 一键烧录（只用板载 CH340，无需 J-Link/ST-Link）

用法:
    python isp_flash.py                              # 默认烧 sys500_cmd.hex 到 COM3
    python isp_flash.py <hex文件> <COM口>            # 指定文件与端口
    python isp_flash.py --check [hex文件]            # 只解析 HEX，不打开串口

前置条件（手动）:
  1. 关闭野火调试助手 / FlyMcu 等占用 COM3 的程序；
  2. BOOT0 拨到 1，按一次复位键进入系统 bootloader；
  3. 烧完把 BOOT0 拨回 0，再按一次复位键运行。

协议: STM32 AN3155 USART bootloader，115200 8E1（偶校验）。
"""
import sys
import time
import serial

DEFAULT_HEX = r"D:/Demo_Code/Output/freertos_5func.hex"
DEFAULT_PORT = "COM3"
BAUD = 115200
FLASH_BASE = 0x08000000
BLOCK = 256

ACK = 0x79
NACK = 0x1F


def parse_hex(path):
    base = 0
    data = {}
    records = 0
    for line in open(path, "r", encoding="ascii", errors="ignore"):
        line = line.strip()
        if not line.startswith(":"):
            continue
        b = bytes.fromhex(line[1:])
        cnt, off, typ = b[0], (b[1] << 8) | b[2], b[3]
        payload = b[4:-1]
        if (sum(b[:-1]) + b[-1]) & 0xFF:
            raise ValueError("HEX 校验和错误: " + line)
        records += 1
        if typ == 0:
            if len(payload) != cnt:
                raise ValueError("HEX 记录长度不符: " + line)
            for i, v in enumerate(payload):
                data[base + off + i] = v
        elif typ == 4:
            base = int.from_bytes(payload, "big") << 16
        elif typ == 1:
            break
    return data, records


def blocks_of(data):
    if not data:
        return []
    lo, hi = min(data), max(data)
    lo -= lo % BLOCK
    out = []
    a = lo
    while a <= hi:
        chunk = bytearray()
        for i in range(BLOCK):
            chunk.append(data.get(a + i, 0xFF))
        out.append((a, bytes(chunk)))
        a += BLOCK
    return out


class Isp:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, parity=serial.PARITY_EVEN,
                                 bytesize=8, stopbits=1, timeout=0.5)
        self.ser.dtr = False
        self.ser.rts = False

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def ack(self, timeout=1.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            r = self.ser.read(1)
            if r:
                return r[0] == ACK
        return False

    def cmd(self, c):
        self.ser.reset_input_buffer()
        self.ser.write(bytes([c, c ^ 0xFF]))
        return self.ack()

    def sync(self):
        for _ in range(15):
            self.ser.reset_input_buffer()
            self.ser.write(b"\x7f")
            t0 = time.time()
            while time.time() - t0 < 0.25:
                r = self.ser.read(1)
                if r:
                    if r[0] == ACK:
                        return True
                    break
            time.sleep(0.05)
        return False

    def get(self):
        self.ser.reset_input_buffer()
        self.ser.write(b"\x00\xff")
        if not self.ack():
            return b""
        n = self.ser.read(1)
        if not n:
            return b""
        data = self.ser.read(n[0])
        self.ack()
        return data

    def mass_erase(self):
        # Extended Erase (0x44) 优先；F103 多半不支持，退回 Erase (0x43)
        self.ser.reset_input_buffer()
        self.ser.write(b"\x44\xbb")
        if self.ack(0.5):
            self.ser.reset_input_buffer()
            self.ser.write(b"\xff\xff")
            if self.ack(3.0):
                return "Extended Erase"
            # 已被接受但没回 ACK，继续等一会
            if self.ack(3.0):
                return "Extended Erase"
        self.ser.reset_input_buffer()
        self.ser.write(b"\x43\xbc")
        if not self.ack():
            raise RuntimeError("全擦命令被拒绝 (NACK)")
        self.ser.reset_input_buffer()
        self.ser.write(b"\xff\x00")
        if not self.ack(3.0):
            raise RuntimeError("全擦未收到 ACK")
        return "Erase"

    def write_block(self, addr, data):
        self.ser.reset_input_buffer()
        self.ser.write(b"\x31\xce")
        if not self.ack():
            return False
        frame = bytes([(addr >> 24) & 0xFF, (addr >> 16) & 0xFF,
                       (addr >> 8) & 0xFF, addr & 0xFF])
        csum = frame[0] ^ frame[1] ^ frame[2] ^ frame[3]
        payload = bytes([len(data) - 1]) + data
        ck = 0
        for b in payload:
            ck ^= b
        self.ser.reset_input_buffer()
        self.ser.write(frame + bytes([csum]) + payload + bytes([ck]))
        return self.ack(2.0)

    def go(self, addr):
        self.ser.reset_input_buffer()
        self.ser.write(b"\x21\xde")
        if not self.ack():
            return False
        frame = bytes([(addr >> 24) & 0xFF, (addr >> 16) & 0xFF,
                       (addr >> 8) & 0xFF, addr & 0xFF])
        csum = frame[0] ^ frame[1] ^ frame[2] ^ frame[3]
        self.ser.write(frame + bytes([csum]))
        return self.ack()


def main():
    args = sys.argv[1:]
    if args and args[0] == "--check":
        hex_path = args[1] if len(args) > 1 else DEFAULT_HEX
        data, records = parse_hex(hex_path)
        blocks = blocks_of(data)
        print("HEX 自检:", hex_path)
        print("记录数 %d, 数据 %d 字节, 地址 0x%08X..0x%08X, 待写 %d 块"
              % (records, len(data), min(data), max(data), len(blocks)))
        return

    hex_path = args[0] if len(args) > 0 else DEFAULT_HEX
    port = args[1] if len(args) > 1 else DEFAULT_PORT

    data, records = parse_hex(hex_path)
    blocks = blocks_of(data)
    print("固件:", hex_path)
    print("记录 %d, 数据 %d 字节, 地址 0x%08X..0x%08X, 块数 %d"
          % (records, len(data), min(data), max(data), len(blocks)))

    isp = Isp(port)
    try:
        print("同步 bootloader ...")
        if not isp.sync():
            print("烧录失败: 同步失败：确认 BOOT0=1 且已按复位键、串口参数 115200 8E1、串口未被占用")
            print("检查: BOOT0=1、按过复位、J17 跳帽、USB 线接 USB TO UART、助手/FlyMcu 已关闭")
            return 2

        ver = isp.get()
        print("bootloader 版本/命令集:", ver.hex() if ver else "未知")

        mode = isp.mass_erase()
        print("全擦完成 (%s)" % mode)

        total = len(blocks)
        for i, (addr, chunk) in enumerate(blocks, 1):
            ok = False
            for attempt in range(8):
                if isp.write_block(addr, chunk):
                    ok = True
                    break
                time.sleep(0.10)
                # 连续失步时重新与 bootloader 握手，再重发本块
                if attempt == 2 or attempt == 5:
                    isp.sync()
            if not ok:
                print("写入失败 @ 0x%08X" % addr)
                return 3
            print("写入 %2d/%d  0x%08X" % (i, total, addr))
            time.sleep(0.01)

        if not isp.go(FLASH_BASE):
            print("警告: Go 命令未收到 ACK（固件已写入，手动把 BOOT0 拨回 0 再复位即可运行）")
        else:
            print("OK: 固件已烧录并跳转到 0x%08X" % FLASH_BASE)
        return 0
    finally:
        isp.close()


if __name__ == "__main__":
    sys.exit(main())
