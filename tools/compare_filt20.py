#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""把设备端 C 实现的 filtfilt 输出，与 SciPy 参考实现逐段比对。

这是最硬的验证：同一段原始数据，一边是 STM32 上跑的 float32 双二阶级联 + 前后向，
一边是 PC 上 scipy.signal.sosfiltfilt(butter(4,20,fs=2000), padtype='odd', padlen=15)。
两者应当逐点吻合（差异只来自 float32 舍入）。

用法：python compare_filt20.py --secs 30
"""
import argparse
import re
import sys
import time

import numpy as np
import serial
from scipy.signal import butter, sosfiltfilt

FS = 2000.0
N = 2000
PADLEN = 15


def find_port():
    from serial.tools import list_ports
    for p in list_ports.comports():
        hwid = (p.hwid or "").upper()
        if "VID:PID=0483:5740" in hwid:
            return p.device
    return None


def capture(secs):
    port = find_port()
    if not port:
        raise SystemExit("未找到 STM32 虚拟串口 (0483:5740)")
    print("串口:", port)
    ser = serial.Serial(port, 460800, timeout=0.3)
    ser.reset_input_buffer()
    ser.write(b"AT+MODE=11\r\n")
    time.sleep(0.1)

    raw, filt, texts = [], [], []
    t0 = time.time()
    while time.time() - t0 < secs:
        ln = ser.readline().decode("ascii", "replace").strip()
        if not ln:
            continue
        if ln.startswith("<v>:"):
            parts = ln[4:].split(",")
            if len(parts) == 2:
                try:
                    raw.append(float(parts[0]))
                    filt.append(float(parts[1]))
                except ValueError:
                    pass
        else:
            texts.append(ln)
    ser.close()
    return np.array(raw, float), np.array(filt, float), texts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=30.0)
    ap.add_argument("--csv", default="filt20_compare.csv")
    args = ap.parse_args()

    raw, filt, texts = capture(args.secs)
    print("样本对:", len(raw))
    for t in texts:
        if t.startswith("#"):
            print("设备:", t)

    nrec = len(raw) // N
    print("完整段数:", nrec)
    if nrec < 2:
        raise SystemExit("段数不足，无法比对")

    sos = butter(4, 20.0, fs=FS, btype="low", output="sos")

    # 记录边界未知：暴力搜索偏移，取残差最小者
    best = (0, float("inf"), None)
    for off in range(N):
        seg_r = raw[off:off + N]
        seg_f = filt[off:off + N]
        if len(seg_r) < N:
            break
        ref = sosfiltfilt(sos, seg_r, padtype="odd", padlen=PADLEN)
        err = float(np.max(np.abs(ref - seg_f)))
        if err < best[1]:
            best = (off, err, ref)
    off, err, ref = best
    print("最优段偏移: %d，首段最大绝对误差: %.3e" % (off, err))

    # 逐段比对
    errs = []
    for k in range(nrec):
        s = off + k * N
        seg_r = raw[s:s + N]
        seg_f = filt[s:s + N]
        if len(seg_r) < N:
            break
        r = sosfiltfilt(sos, seg_r, padtype="odd", padlen=PADLEN)
        d = np.abs(r - seg_f)
        scale = max(1.0, float(np.max(np.abs(seg_r))))
        errs.append((k, float(np.max(d)), float(np.mean(d)), float(np.max(d) / scale)))

    print("\n%-6s %12s %12s %14s" % ("段", "最大误差", "平均误差", "归一化最大误差"))
    for k, mx, mn, nm in errs:
        print("%-6d %12.3e %12.3e %14.3e" % (k, mx, mn, nm))
    print("\n全局最大绝对误差: %.3e" % max(e[1] for e in errs))
    print("全局最大归一化误差: %.3e" % max(e[3] for e in errs))

    # 存比对 CSV（第一段）
    s = off
    ref0 = sosfiltfilt(sos, raw[s:s + N], padtype="odd", padlen=PADLEN)
    with open(args.csv, "w", encoding="utf-8") as f:
        f.write("i,raw,dev_filt,scipy_filt,diff\n")
        for i in range(N):
            f.write("%d,%.6f,%.6f,%.6f,%.3e\n" %
                    (i, raw[s + i], filt[s + i], ref0[i], ref0[i] - filt[s + i]))
    print("比对明细已存:", args.csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
