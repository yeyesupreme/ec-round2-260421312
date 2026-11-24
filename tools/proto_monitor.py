#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
T5a 上位机监控与测试脚本（对应固件 Core/Src/protocol.c）

功能:
  1. 实时解析设备上报的 0x10 状态帧（19 字节载荷），打印四关节实际/目标角、pitch、status 位；
  2. 统计帧率、CRC 错误、帧间隔超时（用于「连续 10 分钟无丢帧」判据）；
  3. 下发 0x20 目标角 / 0x21 模式 / 0x22 急停 / 0x23 心跳 / 0x24 版本查询。

用法示例:
  python tools/proto_monitor.py --list
  python tools/proto_monitor.py --port COM5
  python tools/proto_monitor.py --port COM5 --duration 600          # 10 分钟稳定性统计
  python tools/proto_monitor.py --port COM5 --heartbeat 8           # 每秒发一次心跳
  python tools/proto_monitor.py --port COM5 --target 900,1400,1200,300 --duration 2
  python tools/proto_monitor.py --port COM5 --estop
  python tools/proto_monitor.py --port COM5 --mode 3                # 3=清除故障

依赖: pip install pyserial
"""
import argparse
import struct
import sys
import time

# 注意: pyserial 在 main() 内延迟导入——这样纯协议逻辑（CRC/组帧/解析）
# 可在未装 pyserial 的环境下单独导入做离线自测。

SOF = 0xA5
MSG_STATUS = 0x10
MSG_TARGET = 0x20
MSG_MODE = 0x21
MSG_ESTOP = 0x22
MSG_HEARTBEAT = 0x23
MSG_VERSION = 0x24

STATUS_BITS = [
    (0x01, "自动模式"), (0x02, "正在回零"), (0x04, "故障态"),
    (0x08, "正在运动"), (0x10, "I2C失效"), (0x20, "指令超时"),
]


def crc8(data: bytes) -> int:
    """CRC8: poly 0x07, init 0x00, 不反射, 输出不异或（与固件一致）"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def build_frame(msg_type: int, payload: bytes) -> bytes:
    body = bytes([SOF, msg_type, len(payload)]) + payload
    return body + bytes([crc8(body)])


def status_text(st: int) -> str:
    names = [n for bit, n in STATUS_BITS if st & bit]
    return "|".join(names) if names else "正常"


class FrameParser:
    """与固件同构的流式状态机：找帧头 → 类型 → 长度 → 载荷 → CRC"""

    def __init__(self):
        self.state = 0
        self.type = 0
        self.length = 0
        self.payload = bytearray()
        self.frame = bytearray()

    def feed(self, data: bytes):
        """逐字节喂入，yield 出 (type, payload) 通过 CRC 校验的帧"""
        for b in data:
            if self.state == 0:
                if b == SOF:
                    self.frame = bytearray([b])
                    self.state = 1
            elif self.state == 1:
                self.type = b
                self.frame.append(b)
                self.state = 2
            elif self.state == 2:
                self.length = b
                self.frame.append(b)
                self.payload = bytearray()
                self.state = 4 if self.length == 0 else 3
            elif self.state == 3:
                self.payload.append(b)
                self.frame.append(b)
                if len(self.payload) >= self.length:
                    self.state = 4
            elif self.state == 4:
                if crc8(bytes(self.frame)) == b:
                    yield (self.type, bytes(self.payload))
                else:
                    self.crc_errors = getattr(self, "crc_errors", 0) + 1
                self.state = 0


def parse_status(payload: bytes):
    """0x10 载荷 19 字节：8×int16(q1..q4 实际, q1..q4 目标) + int16 pitch + uint8 status"""
    if len(payload) < 19:
        return None
    vals = struct.unpack("<9hB", payload[:19])
    return {
        "act": vals[0:4], "tgt": vals[4:8], "pitch": vals[8], "status": vals[9],
    }


def main():
    global serial, list_ports
    try:
        import serial  # noqa: F401
        from serial.tools import list_ports  # noqa: F401
    except ImportError:
        print("缺少 pyserial，请先执行:  pip install pyserial")
        sys.exit(2)

    ap = argparse.ArgumentParser(description="T5a 上位机监控/测试")
    ap.add_argument("--list", action="store_true", help="列出所有串口")
    ap.add_argument("--port", help="串口名，如 COM5")
    ap.add_argument("--baud", type=int, default=115200, help="波特率（USB CDC 忽略此值）")
    ap.add_argument("--duration", type=float, default=0, help="运行秒数，0=一直运行")
    ap.add_argument("--quiet", action="store_true", help="只打印统计，不逐帧打印")
    ap.add_argument("--target", help="下发 0x20 目标角，四关节 0.1° 逗号分隔，如 900,1400,1200,300")
    ap.add_argument("--mode", type=int, help="下发 0x21 模式：0手动 1自动 2回零 3清故障")
    ap.add_argument("--estop", action="store_true", help="下发 0x22 急停")
    ap.add_argument("--heartbeat", type=float, default=0, help="心跳周期秒，0=不发，如 1")
    ap.add_argument("--version", action="store_true", help="下发 0x24 版本查询")
    args = ap.parse_args()

    if args.list:
        ports = list(list_ports.comports())
        if not ports:
            print("未发现任何串口。请确认 STM32 的 USB 数据线已插入板子 USB 口。")
        for p in ports:
            print(f"  {p.device:12s} {p.description}")
        return

    if not args.port:
        ap.error("需要 --port，或先用 --list 查看可用串口")

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    print(f"已打开 {args.port}，等待状态帧... (Ctrl+C 退出)\n")

    parser = FrameParser()
    parser.crc_errors = 0

    t_start = time.time()
    frames = 0
    last_ts = None
    max_gap = 0.0
    gap_warn = 0
    first = True
    next_hb = t_start + (args.heartbeat if args.heartbeat > 0 else 1e18)

    # 一次性下发指令
    def send(frame: bytes, label: str):
        ser.write(frame)
        ser.flush()
        print(f"  >> 已发送 {label}: {' '.join(f'{x:02X}' for x in frame)}")

    try:
        if args.target:
            q = [int(x) for x in args.target.split(",")]
            if len(q) != 4:
                ap.error("--target 需要 4 个整数")
            payload = struct.pack("<4hHB", q[0], q[1], q[2], q[3], 0, 1)
            send(build_frame(MSG_TARGET, payload), "0x20 目标角")
        if args.mode is not None:
            send(build_frame(MSG_MODE, bytes([args.mode & 0xFF])), "0x21 模式")
        if args.estop:
            send(build_frame(MSG_ESTOP, bytes([1])), "0x22 急停")
        if args.version:
            send(build_frame(MSG_VERSION, b""), "0x24 版本查询")

        while True:
            now = time.time()
            if args.duration > 0 and (now - t_start) >= args.duration:
                break
            if args.heartbeat > 0 and now >= next_hb:
                send(build_frame(MSG_HEARTBEAT, bytes([frames & 0xFF])), "0x23 心跳")
                next_hb = now + args.heartbeat

            data = ser.read(256)
            if not data:
                continue
            for mtype, payload in parser.feed(data):
                if mtype != MSG_STATUS:
                    if mtype == MSG_VERSION and len(payload) >= 2:
                        print(f"  << 版本应答: v{payload[0]}.{payload[1]}")
                    elif mtype == MSG_HEARTBEAT and len(payload) >= 1:
                        print(f"  << 心跳回发 seq={payload[0]}")
                    continue
                st = parse_status(payload)
                if st is None:
                    continue
                frames += 1
                ts = time.time()
                if last_ts is not None:
                    gap = ts - last_ts
                    if gap > max_gap:
                        max_gap = gap
                    if gap > 0.15:      # 20Hz 期望 0.05s，>0.15s 记一次卡顿/丢帧
                        gap_warn += 1
                last_ts = ts

                if not args.quiet or frames == 1:
                    a, g = st["act"], st["tgt"]
                    print(f"[{ts - t_start:7.2f}s] act={a[0]/10:6.1f},{a[1]/10:6.1f},"
                          f"{a[2]/10:6.1f},{a[3]/10:6.1f}  tgt={g[0]/10:6.1f},{g[1]/10:6.1f},"
                          f"{g[2]/10:6.1f},{g[3]/10:6.1f}  pitch={st['pitch']/10:5.1f}  "
                          f"status=0x{st['status']:02X}({status_text(st['status'])})")

    except KeyboardInterrupt:
        pass
    finally:
        elapsed = time.time() - t_start
        print("\n================ 统计 ================")
        print(f"  运行时长      : {elapsed:.1f} s")
        print(f"  状态帧总数    : {frames}")
        if elapsed > 0:
            print(f"  平均帧率      : {frames / elapsed:.2f} Hz（目标 20 Hz）")
        print(f"  最大帧间隔    : {max_gap * 1000:.1f} ms")
        print(f"  间隔>150ms次数: {gap_warn}")
        print(f"  CRC 错误帧    : {getattr(parser, 'crc_errors', 0)}")
        print("=====================================")
        ser.close()


if __name__ == "__main__":
    main()
