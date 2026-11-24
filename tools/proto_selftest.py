#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
T5a 协议层离线自测（不需要硬件）

用任务书第 8 节的示例帧验证：
  1. CRC8 计算结果与示例一致；
  2. 组帧函数 build_frame 生成的帧与示例逐字节相同；
  3. 流式解析器 FrameParser 能从示例状态帧中正确还原四关节角、pitch、status。

运行:  python tools/proto_selftest.py
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import proto_monitor as pm  # noqa: E402


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def main() -> int:
    ok = True

    print("== 1. 组帧与 CRC 对照任务书示例 ==")
    cases = [
        # (描述, type, payload, 任务书示例整帧)
        ("0x21 模式=自动", 0x21, bytes([2]),
         bytes.fromhex("A5 21 01 02 82")),
        ("0x22 急停=1", 0x22, bytes([1]),
         bytes.fromhex("A5 22 01 01 36")),
        # 任务书示例为版本应答帧，载荷 01 00
        ("0x24 版本应答", 0x24, bytes([0x01, 0x00]),
         bytes.fromhex("A5 24 02 01 00 4B")),
    ]

    for desc, mtype, payload, expect in cases:
        got = pm.build_frame(mtype, payload)
        same = got == expect
        ok = ok and same
        print(f"  {'OK ' if same else 'BAD'} {desc:16s} got=[{hexs(got)}]"
              + ("" if same else f" expect=[{hexs(expect)}]"))

    # 0x20 目标角示例：90.0/140.0/120.0/30.0, 500ms, S曲线(2)
    print("== 2. 0x20 目标角帧对照示例 ==")
    payload20 = struct.pack("<4hHB", 900, 1400, 1200, 300, 500, 2)
    got20 = pm.build_frame(0x20, payload20)
    expect20 = bytes.fromhex("A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB")
    same20 = got20 == expect20
    ok = ok and same20
    print(f"  {'OK ' if same20 else 'BAD'} got=[{hexs(got20)}]")
    if not same20:
        print(f"      expect=[{hexs(expect20)}]")

    print("== 3. 解析状态帧示例 ==")
    # 任务书状态帧示例
    frame = bytes.fromhex(
        "A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8")
    parser = pm.FrameParser()
    frames = list(parser.feed(frame))
    if len(frames) != 1:
        print(f"  BAD 解析出 {len(frames)} 帧，应为 1")
        ok = False
    else:
        mtype, payload = frames[0]
        st = pm.parse_status(payload)
        exp_act = (900, 1400, 1200, 300)
        exp_pitch = 123
        exp_status = 0x01
        good = (mtype == 0x10 and st is not None
                and tuple(st["act"]) == exp_act
                and tuple(st["tgt"]) == exp_act
                and st["pitch"] == exp_pitch
                and st["status"] == exp_status)
        ok = ok and good
        if st:
            print(f"  {'OK ' if good else 'BAD'} type=0x{mtype:02X} "
                  f"act={[v / 10 for v in st['act']]} tgt={[v / 10 for v in st['tgt']]} "
                  f"pitch={st['pitch'] / 10} status=0x{st['status']:02X}")
        else:
            print("  BAD 载荷长度不足")

    print("== 4. CRC 错误帧应被丢弃 ==")
    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    parser2 = pm.FrameParser()
    dropped = list(parser2.feed(bytes(bad)))
    ok = ok and (len(dropped) == 0)
    print(f"  {'OK ' if len(dropped) == 0 else 'BAD'} CRC 被篡改后解析出 {len(dropped)} 帧，应为 0")

    print("\n" + ("全部通过" if ok else "存在失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
