#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
USB 热插拔重连测试（任务书 T5a 判据）

测量分两段，避免把「用户从看到提示到实际拔插的等待」算进固件指标：
  1. 枚举耗时  = 端口重现 - 端口消失（含用户拔插间隔 + Windows USB 枚举）
  2. 恢复上报  = 首帧到达 - 端口重现（这是固件侧真正的"重连后恢复上报"延迟）

端口检测用 20 ms 轮询（comports() 实测 6.7 ms/次），精度足够。

运行:  python tools/hotplug_test.py
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from proto_monitor import FrameParser, MSG_STATUS  # noqa: E402

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("缺少 pyserial，请先执行:  pip install pyserial")
    sys.exit(2)

VID, PID = 0x0483, 0x5740
POLL_S = 0.02


def find_port():
    for p in list_ports.comports():
        if p.vid == VID and p.pid == PID:
            return p.device
    return None


def wait_frames(ser, parser, timeout, want):
    got = 0
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            data = ser.read(256)
        except serial.SerialException:
            return got
        if not data:
            continue
        for mtype, _ in parser.feed(data):
            if mtype == MSG_STATUS:
                got += 1
                if got >= want:
                    return got
    return got


def main():
    print("[1] 查找 STM32 CDC 设备 ...")
    port = find_port()
    if port is None:
        print("    未找到 VID_0483&PID_5740，请确认 USB 数据线插好。")
        return 1
    print(f"    找到 {port}")

    print("[2] 确认链路正常 ...")
    ser = serial.Serial(port, 115200, timeout=0.05)
    n = wait_frames(ser, FrameParser(), 3.0, 5)
    if n < 5:
        print(f"    仅收到 {n} 帧，异常退出。")
        ser.close()
        return 1
    print(f"    {n} 帧 OK")

    print(">>> 请拔掉 STM32 板子的 USB 数据线 …")
    # 等端口消失
    t0 = time.time()
    while time.time() - t0 < 60:
        if find_port() is None:
            break
        time.sleep(POLL_S)
    t_down = time.time()
    print(f"    端口已消失（t={t_down:.3f}）")
    try:
        ser.close()
    except Exception:
        pass

    print(">>> 请插回 USB 数据线 …")
    newport = None
    t1 = time.time()
    while time.time() - t1 < 60:
        newport = find_port()
        if newport:
            break
        time.sleep(POLL_S)
    if not newport:
        print("    60 s 内端口未重现，退出。")
        return 1
    t_enum = time.time()
    print(f"    端口重现 {newport}（t={t_enum:.3f}）")

    # 打开并等首帧
    time.sleep(0.05)
    ser2 = serial.Serial(newport, 115200, timeout=0.05)
    n2 = wait_frames(ser2, FrameParser(), 5.0, 1)
    t_first = time.time()

    enum_ms = (t_enum - t_down) * 1000.0
    resume_ms = (t_first - t_enum) * 1000.0

    print("\n================ 结果 ================")
    print(f"  端口                : {newport}")
    print(f"  端口消失→重现       : {enum_ms:8.0f} ms（含拔插间隔+Windows 枚举）")
    print(f"  端口重现→首帧       : {resume_ms:8.0f} ms（固件恢复上报）")
    print(f"  总耗时(消失→首帧)   : {(t_first - t_down) * 1000:8.0f} ms")
    print(f"  首帧收到            : {'是' if n2 >= 1 else '否'}")
    print(f"  固件恢复判据(<=1 s) : {'通过' if (n2 >= 1 and resume_ms <= 1000) else '未通过'}")
    print("=====================================")
    try:
        ser2.close()
    except Exception:
        pass
    return 0 if n2 >= 1 else 1


if __name__ == "__main__":
    sys.exit(main())
