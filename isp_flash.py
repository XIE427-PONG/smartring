#!/usr/bin/env python3
"""
STM32F103 串口 ISP 一键烧录（无需 J-Link/ST-Link，只用板载 CH340）

用法:
    python isp_flash.py                         # 默认烧 D:/Demo_Code/Output/cham_echo.hex 到 COM3
    python isp_flash.py <hex文件> <COM口>       # 指定文件与端口
    python isp_flash.py --check                 # 只解析 HEX，不打开串口（自检）

前置条件（必须手动做）:
  1. 在野火多功能调试助手里【关闭串口】，释放 COM3；
  2. BOOT0 跳帽拨到 1（3V3），BOOT1 保持 0，然后按一次复位键进入系统 bootloader；
  3. 烧完把 BOOT0 拨回 0，再按复位键运行程序。

协议: AN3155 USART bootloader，115200 8E1（偶校验，注意不是 8N1）。
"""
import sys
import time
import serial

DEFAULT_HEX = r"D:/Demo_Code/Output/cham_echo.hex"
DEFAULT_PORT = "COM3"
BAUD = 115200
FLASH_BASE = 0x08000000
BLOCK = 256

ACK = 0x79
NACK = 0x1F


def parse_hex(path):
    """解析 Intel HEX（支持扩展线性地址记录），返回 {绝对地址: 字节}。"""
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
            for i, v in enumerate(payload):
                data[base + off + i] = v
        elif typ == 4:
            base = int.from_bytes(payload, "big") << 16
        elif typ == 1:
            break
    return data, records


def blocks_of(data):
    """按 256 字节对齐分块，空洞填 0xFF（与擦除后的 flash 一致）。"""
    if not data:
        return []
    lo, hi = min(data), max(data)
    start = lo & ~(BLOCK - 1)
    end = (hi | (BLOCK - 1)) + 1
    out = []
    for a in range(start, end, BLOCK):
        chunk = bytes(data.get(a + i, 0xFF) for i in range(BLOCK))
        out.append((a, chunk))
    return out


def xor(bs):
    v = 0
    for b in bs:
        v ^= b
    return v


class Bootloader:
    def __init__(self, port):
        self.ser = serial.Serial(
            port=port, baudrate=BAUD, bytesize=8,
            parity=serial.PARITY_EVEN, stopbits=serial.STOPBITS_ONE,
            timeout=1, write_timeout=5,
        )

    def close(self):
        self.ser.close()

    def read_byte(self, timeout):
        self.ser.timeout = timeout
        r = self.ser.read(1)
        return r[0] if r else None

    def ack(self, timeout=3, what=""):
        r = self.read_byte(timeout)
        if r == ACK:
            return True
        raise RuntimeError("等待 ACK 失败(%s): 收到 %s" % (what, "无响应" if r is None else "0x%02X" % r))

    def sync(self):
        for i in range(15):
            self.ser.reset_input_buffer()
            self.ser.write(bytes([0x7F]))
            self.ser.flush()
            try:
                if self.ack(0.5, "同步") is True:
                    return
            except RuntimeError:
                pass
            time.sleep(0.15)
        raise RuntimeError("同步失败：确认 BOOT0=1 且已按复位键、串口参数 115200 8E1、助手已关闭串口")

    def cmd(self, c):
        self.ser.write(bytes([c, c ^ 0xFF]))
        self.ser.flush()
        self.ack(3, "命令 0x%02X" % c)

    def get_version(self):
        self.cmd(0x00)
        self.ser.timeout = 0.4
        r = self.ser.read(64)          # 读尽 Get 命令的全部返回，避免残留字节干扰后续 ACK
        time.sleep(0.1)
        self.ser.reset_input_buffer()
        return r.hex() if r else "未知"

    def erase(self):
        """优先 Extended Erase 全擦，不支持则退回 Erase 全擦。"""
        try:
            self.cmd(0x44)
            self.ser.write(bytes([0xFF, 0xFF, 0x00]))  # 0xFFFF = mass erase, checksum 0x00
            self.ser.flush()
            self.ack(30, "全擦(0x44)")
            return "Extended Erase"
        except RuntimeError:
            self.ser.reset_input_buffer()
            self.cmd(0x43)
            self.ser.write(bytes([0xFF, 0x00]))  # 0xFF = 全擦页号, checksum 0x00
            self.ser.flush()
            self.ack(30, "全擦(0x43)")
            return "Erase"

    def write_block(self, addr, chunk):
        self.cmd(0x31)
        ab = addr.to_bytes(4, "big")
        self.ser.write(ab + bytes([xor(ab)]))
        self.ser.flush()
        self.ack(3, "写地址 0x%08X" % addr)
        n = len(chunk)
        body = bytes([n - 1]) + chunk
        self.ser.write(body + bytes([xor(body)]))
        self.ser.flush()
        self.ack(8, "写数据 0x%08X" % addr)

    def go(self):
        self.cmd(0x21)
        ab = FLASH_BASE.to_bytes(4, "big")
        self.ser.write(ab + bytes([xor(ab)]))
        self.ser.flush()
        self.ack(3, "跳转执行")


def main():
    args = sys.argv[1:]
    if args and args[0] == "--check":
        data, n = parse_hex(DEFAULT_HEX)
        bl = blocks_of(data)
        print("HEX 自检: %s" % DEFAULT_HEX)
        print("记录数 %d, 数据 %d 字节, 地址 0x%08X..0x%08X, 待写 %d 块"
              % (n, len(data), min(data), max(data), len(bl)))
        return 0

    path = args[0] if len(args) > 0 else DEFAULT_HEX
    port = args[1] if len(args) > 1 else DEFAULT_PORT
    data, n = parse_hex(path)
    bl = blocks_of(data)
    print("固件: %s" % path)
    print("记录 %d, 数据 %d 字节, 地址 0x%08X..0x%08X, 块数 %d"
          % (n, len(data), min(data), max(data), len(bl)))

    try:
        bl_dev = Bootloader(port)
    except serial.SerialException as e:
        print("打开 %s 失败: %s" % (port, e))
        print("-> 先在野火多功能调试助手里【关闭串口】释放 COM3")
        return 1

    try:
        print("同步 bootloader ...")
        bl_dev.sync()
        print("已同步, bootloader 版本/命令集: %s" % bl_dev.get_version())
        how = bl_dev.erase()
        print("全擦完成 (%s)" % how)
        for i, (addr, chunk) in enumerate(bl, 1):
            bl_dev.write_block(addr, chunk)
            print("  写入 %d/%d  0x%08X" % (i, len(bl), addr))
        print("写入完成，跳转执行 ...")
        bl_dev.go()
        print("OK: 固件已烧录并跳转到 0x08000000")
        print("现在把 BOOT0 拨回 0，按复位键，打开调试助手即可看到上电提示与回响")
        return 0
    except RuntimeError as e:
        print("烧录失败: %s" % e)
        print("检查: BOOT0=1、按过复位、J17 跳帽、USB 线接 USB TO UART、助手已关闭串口")
        return 1
    finally:
        bl_dev.close()


if __name__ == "__main__":
    sys.exit(main())
