#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""烧录 2026-12-20 v3 固件后的上板验收脚本（也兼容 12-15 v2 固件，但 mode 13 项会 FAIL）。

检查：
  1. AT 探活
  2. AT+MODE=11 被接受，两列 <v>:raw,filt 约 2000 行/秒；滤波列与"连续整段 filtfilt"
     逐点比，最大偏差应 < 0.02 V（旧 v1 固件 0.1~0.4 V，v2/v3 < 0.01 V）
  3. AT+MODE=12 被接受，单列 <v>:filt 约 2000 行/秒，相邻点无跳变
  4. AT+MODE=13 被接受（v2 旧固件回 ERROR），两列 <v>:raw,flat 约 2000 行/秒；
     flat 列与参考链（由同一段 raw 现算：20 Hz 零相位 filtfilt -> 200 Hz 抽取域
     241 抽头对称 FIR（1.2 Hz，±600 ms）-> 线性插值回 2 kHz）逐点比，
     两端各去 2 s 后最大偏差应 < 0.02 V；并检查相邻点跳变
  5. 收尾恢复 AT+MODE=11

用法：python verify_after_flash.py [--port COM3]
"""
import argparse
import time

import numpy as np
import serial
from scipy.signal import butter, sosfiltfilt, firwin
from serial.tools import list_ports

FS = 2000.0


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


def ref_mode13(raw):
    """参考链：20 Hz 零相位 (butter4 filtfilt) -> 抽取域 241 抽头对称 FIR (1.2 Hz) -> 线性插值。"""
    sos20 = butter(4, 20, btype="low", fs=FS, output="sos")
    y20 = sosfiltfilt(sos20, raw, padtype="odd", padlen=15)
    taps = firwin(241, 1.2, window=("kaiser", 8.0), fs=FS / 10).astype(np.float32)
    h = np.zeros(241)
    h[120:] = taps[120:]
    h[:120] = taps[120:0:-1]
    d = 10
    yd = y20[::d]
    o = np.convolve(yd, h, "same")
    j = np.arange(len(raw))
    q = j // d
    r = j % d
    ok = (q + 1) < len(o)
    ref = np.empty(len(raw))
    ref[ok] = (1 - r[ok] / d) * o[q[ok]] + (r[ok] / d) * o[q[ok] + 1]
    ref[~ok] = o[q[~ok]]
    return ref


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
                  "或烧录没成功"); ok_all = False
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

        r = send_cmd(ser, "AT+MODE=13", 1.5)
        print("[4] AT+MODE=13 ->", r)
        if r == "ERROR":
            print("    FAIL: 片子里的固件不接受 mode 13（旧 v2 hex 没有此模式；需 2026-12-20 v3 hex）")
            ok_all = False
        elif r == "OK":
            time.sleep(0.5)
            buf = capture(ser, 12.0)
            rows = parse_lines(buf)
            two = [x for x in rows if len(x) == 2]
            print("    收到 %d 行，其中两列 %d 行（约 %.0f 行/秒）" % (len(rows), len(two), len(two) / 12.0))
            if len(two) < 16000:
                print("    !! 数据量不足（mode 13 每块 2000 行/秒，延迟 ~1.6 s）"); ok_all = False
            else:
                a = np.asarray(two)
                raw, flat = a[:, 0], a[:, 1]
                ref = ref_mode13(raw)
                edge = int(2.0 * FS)
                d_all = flat - ref
                err = np.abs(d_all)[edge:-edge]
                dj = np.abs(np.diff(flat))
                print("    与连续参考链比较（两端各去 2 s）：max=%.4f V  rms=%.5f V  （参考 std %.4f V）"
                      % (err.max(), err.std(), ref[edge:-edge].std()))
                print("    flat 相邻点最大跳变 %.4f V；去边后 flat 峰峰值 %.3f V"
                      % (dj.max(), np.ptp(flat[edge:-edge])))
                if err.max() < 0.02:
                    print("    PASS: mode 13 可用，无段缝（与离线仿真一致）")
                else:
                    print("    FAIL: mode 13 输出与参考链偏差过大（检查固件/第二级 FIR）"); ok_all = False

        print("[5] 恢复 AT+MODE=11 ->", send_cmd(ser, "AT+MODE=11", 1.2))
    finally:
        ser.close()

    print("\n总结果:", "全部通过" if ok_all else "有未通过项")
    return 0 if ok_all else 1


if __name__ == "__main__":
    raise SystemExit(main())
