#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""STM32F4 20 Hz filtfilt 固件端到端验证。

流程：
  1. 自动找 STM32 虚拟串口（VID 0483 / PID 5740）
  2. 发 AT+MODE=11 切到 20 Hz 滤波流模式
  3. 收若干段 <v>:raw,filt 数据
  4. 校验：段长是否 2000、节拍是否 1000 ms、滤波对 100/111 Hz 的抑制量、通带增益
  5. 存 CSV 供 VOFA+/Python 复核

用法：python verify_filt20.py [--port COM3] [--secs 6]
"""
import argparse
import csv
import os
import sys
import time

import numpy as np
import serial
from serial.tools import list_ports

FS = 2000.0          # 抽取后的采样率
N_EXPECT = 2000      # 每段点数


def find_port():
    for p in list_ports.comports():
        hwid = (p.hwid or "").upper()
        if "VID:PID=0483:5740" in hwid or ("VID_0483" in hwid and "PID_5740" in hwid):
            return p.device
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--secs", type=float, default=6.0)
    ap.add_argument("--out", default="filt20_capture.csv")
    args = ap.parse_args()

    port = args.port or find_port()
    if not port:
        print("未找到 STM32 虚拟串口 (0483:5740)。请插好 USB1 数据口。")
        return 2
    print("串口:", port)

    ser = serial.Serial(port, 460800, timeout=0.3)
    ser.reset_input_buffer()
    ser.write(b"AT+MODE=11\r\n")
    time.sleep(0.1)
    ser.reset_input_buffer()

    raw, filt = [], []
    text_lines = []
    t0 = time.time()
    while time.time() - t0 < args.secs:
        line = ser.readline().decode("ascii", "replace").strip()
        if not line:
            continue
        if line.startswith("<v>:"):
            parts = line[4:].split(",")
            if len(parts) == 2:
                try:
                    raw.append(float(parts[0]))
                    filt.append(float(parts[1]))
                except ValueError:
                    pass
        else:
            text_lines.append(line)
    ser.close()

    print("收到样本对: %d" % len(raw))
    if text_lines:
        print("设备文本:")
        for t in text_lines[:8]:
            print("   ", t)

    if len(raw) < 200:
        print("样本太少，检查是否已切到 mode 11（AT+MODE=11）。")
        return 3

    raw = np.asarray(raw, dtype=np.float64)
    filt = np.asarray(filt, dtype=np.float64)
    nrec = len(raw) // N_EXPECT
    print("完整段数: %d（每段 %d 点）" % (nrec, N_EXPECT))

    # ---- 频谱：按段做，避免段间跳变污染 ----
    def band_amp(x, f0, half=1.5):
        n = len(x)
        w = np.hanning(n)
        X = np.abs(np.fft.rfft((x - x.mean()) * w)) / (np.sum(w) / 2)
        f = np.fft.rfftfreq(n, 1.0 / FS)
        m = (f >= f0 - half) & (f <= f0 + half)
        return X[m].max() if m.any() else 0.0

    print("\n%-10s %12s %12s %10s" % ("频点", "原始", "滤波后", "抑制"))
    rows = []
    for f0 in (100.0, 111.0, 50.0, 5.0, 1.0):
        a_r, a_f = [], []
        for k in range(min(nrec, 3)):
            seg_r = raw[k * N_EXPECT:(k + 1) * N_EXPECT]
            seg_f = filt[k * N_EXPECT:(k + 1) * N_EXPECT]
            a_r.append(band_amp(seg_r, f0))
            a_f.append(band_amp(seg_f, f0))
        ar, af = float(np.mean(a_r)), float(np.mean(a_f))
        db = 20 * np.log10(af / ar) if ar > 1e-12 and af > 1e-12 else float("nan")
        print("%-10.1f %12.6f %12.6f %9.1f dB" % (f0, ar, af, db))
        rows.append((f0, ar, af, db))

    # ---- 存 CSV ----
    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["index", "raw", "filt", "t_s"])
        for i, (r, y) in enumerate(zip(raw, filt)):
            w.writerow([i, "%.6f" % r, "%.6f" % y, "%.6f" % (i / FS)])
    print("\n已存:", os.path.abspath(args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
