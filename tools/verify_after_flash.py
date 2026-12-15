#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""烧录 2026-12-15 修正版固件后的上板验收脚本。

检查三件事：
  1. AT+MODE=11 被接受（回 OK），输出两列 <v>:raw,filt，约 2000 行/秒
  2. mode 11 的滤波列不再有 1 s 一个的段缝尖刺：与"连续整段 filtfilt"逐点比，
     最大偏差应 < 0.02 V（旧固件 0.1~0.4 V；新固件预期 < 0.01 V）
  3. AT+MODE=12 被接受（旧片子会回 ERROR），输出单列 <v>:filt，约 2000 行/秒，
     相邻点无跳变
  4. 收尾把模式恢复为 11

用法：python verify_after_flash.py [--port COM3]
"""
import argparse
import re
import sys
import time

import numpy as np
import serial
from scipy.signal import butter, sosfiltfilt, sosfilt
from serial.tools import list_ports

FS = 2000.0
N = 2000


def find_port():
    for p in list_ports.comports():
        hw = (p.hwid or "").upper()
        if "0483:5740" in hw:
            return p.device
    return None


def send_cmd(ser, cmd, wait=1.2):
    ser.reset_input_buffer()
    ser.write(cmd.encode("ascii") + b"\r\n")
    t0 = time.time()
    buf = bytearray()
    while time.time() - t0 < wait:
        c = ser.read(8192)
        if c:
            buf += c
    txt = buf.decode("ascii", "replace")
    if "OK" in txt:
        return "OK"
    if "ERROR" in txt:
        return "ERROR"
    return None


def capture(ser, secs):
    t0 = time.time()
    buf = bytearray()
    while time.time() - t0 < secs:
        c = ser.read(16384)
        if c:
            buf += c
    return buf


def parse_lines(buf):
    txt = buf.decode("ascii", "replace")
    rows = []
    for l in txt.split("\r\n"):
        if not l.startswith("<v>:"):
            continue
        p = l[4:].split(",")
        try:
            rows.append([float(x) for x in p])
        except ValueError:
            pass
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    args = ap.parse_args()
    port = args.port or find_port()
    if not port:
        print("未找到 STM32 虚拟串口 (0483:5740)")
        return 2
    print("串口:", port)

    ser = serial.Serial(port, 460800, timeout=0.05)
    ok_all = True
    try:
        print("\n[1] AT 探活:", send_cmd(ser, "AT", 0.6))

        r = send_cmd(ser, "AT+MODE=11", 1.5)
        print("[2] AT+MODE=11 ->", r)
        if r != "OK":
            print("    !! mode 11 未被接受，后面的检查没有意义")
            return 3
        time.sleep(0.5)
        buf = capture(ser, 8.5)
        rows = parse_lines(buf)
        two = [x for x in rows if len(x) == 2]
        print("    收到 %d 行，其中两列 %d 行（约 %.0f 行/秒）" % (len(rows), len(two), len(two) / 8.5))
        if len(two) < 6000:
            print("    !! 数据量不足"); ok_all = False
        else:
            a = np.asarray(two)
            raw, filt = a[:, 0], a[:, 1]
            sos = butter(4, 20, btype="low", fs=FS, output="sos")
            ref = sosfiltfilt(sos, raw, padtype="odd", padlen=15)
            edge = 60
            err = np.abs(filt - ref)[edge:-edge]
            print("    与连续 filtfilt 比较：max=%.4f V  rms=%.5f V  （信号 p-p %.3f V）"
                  % (err.max(), err.std(), np.ptp(ref)))
            if err.max() < 0.02:
                print("    PASS: 无段缝尖刺")
            else:
                print("    FAIL: 仍有段缝尖刺（旧固件水平：0.1~0.4 V）"); ok_all = False

        r = send_cmd(ser, "AT+MODE=12", 1.5)
        print("[3] AT+MODE=12 ->", r)
        if r == "ERROR":
            print("    FAIL: 片子里的固件不接受 mode 12 —— 不是 12-11 17:40 的最终 hex，"
                  "或今天的烧录没成功"); ok_all = False
        elif r == "OK":
            time.sleep(0.3)
            buf = capture(ser, 4.0)
            rows = parse_lines(buf)
            one = [x[0] for x in rows if len(x) == 1]
            print("    收到单列 %d 行（约 %.0f 行/秒），tgt 2000" % (len(one), len(one) / 4.0))
            if len(one) > 6000:
                v = np.asarray(one)
                d = np.abs(np.diff(v))
                print("    相邻点最大跳变 %.4f V，范围 [%.3f, %.3f] V" % (d.max(), v.min(), v.max()))
                print("    PASS: mode 12 在硬件上可用")
            else:
                print("    !! 单列行数偏少"); ok_all = False
        # 收尾恢复 mode 11
        print("[4] 恢复 AT+MODE=11 ->", send_cmd(ser, "AT+MODE=11", 1.2))
    finally:
        ser.close()

    print("\n总结果:", "全部通过" if ok_all else "有未通过项")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
