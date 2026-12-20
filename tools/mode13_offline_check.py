#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""mode 13（压平模式）离线自检脚本 —— 验证固件算法与设计一致。

流程（与固件的 filt20_stream.c + lp12_fir.c 完全一致，用 float32/int16 仿真）：
  raw 2 kHz
   -> [分块 span 4420 点 = 1210 上文 | 2000 本段 | 1210 下文]
   -> LP20 零相位滤波（butter(4, 20 Hz, fs=2000) sosfiltfilt，奇对称 padlen=15）
   -> 10 倍抽取到 200 Hz（442 点）
   -> 241 抽头对称 FIR（firwin(241, 1.2, kaiser 8, fs=200)，±600 ms，零相位；
      系数 int16 Q20，与 Core/Src/lp12_fir.c 的 s_c[] 表逐项比对）
   -> 201 个抽取域输出 -> 线性插值回 2 kHz（2000 点）
检查：
  1) lp12_fir.c 的 int16 系数表 == 设计值；
  2) 分块输出 vs 对整段连续做同样处理的参考：内部块 max < 0.1 mV（无段缝）；
  3) 若 --data-dir 下有 静息.csv / 惯性力.csv（VOFA+ 导出，I0=raw），打印压平统计。

用法：python tools/mode13_offline_check.py [--data-dir DIR] [--no-fig]
"""
import argparse
import os
import re

import numpy as np
import pandas as pd
from scipy.signal import butter, sosfiltfilt, firwin, freqz

FS = 2000.0
N = 2000
D = 10
CTX = 1210            # 2 kHz samples; = 121 decimated samples, block start on grid
H_D = 120             # decimated-domain half length (120 / 200 Hz = 600 ms)
P0 = CTX // D
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
C_SRC = os.path.join(ROOT, "firmware", "GrainLossMonitor_filt20", "Core", "Src", "lp12_fir.c")


def full_taps(c5):
    h = np.zeros(2 * H_D + 1)
    h[H_D:] = c5
    h[:H_D] = c5[H_D:0:-1]
    return h


def winrms(y, ws, hop=None):
    hop = hop or ws / 2.0
    n = int(round(ws * FS)); h = int(round(hop * FS))
    k = np.arange(int(0.3 * FS), len(y) - n - int(0.3 * FS), h)
    return np.array([np.sqrt((y[i:i + n] ** 2).mean()) for i in k])


def auc(a, b):
    a = np.sort(a)
    return np.searchsorted(a, b).sum() / (len(a) * len(b))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data-dir", default=os.path.join(os.path.expanduser("~"), "Downloads"))
    ap.add_argument("--no-fig", action="store_true")
    args = ap.parse_args()

    # ---- 1) design + C table check ----
    tapsd = firwin(2 * H_D + 1, 1.2, window=("kaiser", 8.0), fs=FS / D).astype(np.float32)
    c = tapsd[H_D:].astype(np.float64)
    q_int = np.round(c * 2 ** 20).astype(np.int64)
    assert q_int.max() <= 32767 and q_int.min() >= -32768
    csrc = open(C_SRC, encoding="utf-8").read()
    body = csrc[csrc.index("s_c["):csrc.index("};", csrc.index("s_c["))]
    c_c = [int(x) for x in re.findall(r"-?\d+", body.split("{", 1)[1])]
    assert c_c == [int(v) for v in q_int], "lp12_fir.c table differs from design!"
    print("C table OK: %d int16 coefs, max %d (Q20 -> %.5f)" % (len(c_c), max(abs(v) for v in c_c), max(abs(v) for v in c_c) / 2 ** 20))

    cf = (q_int / 2 ** 20).astype(np.float32).astype(np.float64)
    hq = full_taps(cf)
    w, H = freqz(hq, worN=65536, fs=FS / D)
    mag = 20 * np.log10(np.abs(H) + 1e-15)
    print("FIR |H| dB: " + "  ".join("%.1fHz:%+.2f" % (f, mag[np.argmin(abs(w - f))])
                                    for f in (0.2, 0.5, 0.8, 1.0, 1.2, 1.5, 2.0, 3.0, 5.3)))

    SC32 = np.float32(1.0 / 1048576.0)
    C32 = q_int.astype(np.float32) * SC32

    def fir_flat_2000(span):
        """float32 emulation of LP12_FirFlat2000() in Core/Src/lp12_fir.c."""
        yds = np.asarray(span[0:442 * D:D], dtype=np.float32)
        o = np.empty(201, dtype=np.float32)
        for q in range(201):
            ci = P0 + q
            acl = np.float32(0.0); acr = np.float32(0.0)
            for m in range(1, H_D + 1):
                hk = C32[m]
                acl = np.float32(acl + hk * yds[ci - m])
                acr = np.float32(acr + hk * yds[ci + m])
            o[q] = np.float32(C32[0] * yds[ci] + np.float32(acl + acr))
        out = np.empty(2000, dtype=np.float32)
        for q in range(200):
            a = o[q]; d = np.float32(o[q + 1] - a)
            po = out[q * D:(q + 1) * D]
            po[0] = a
            for r in range(1, D):
                po[r] = np.float32(a + d * np.float32(r * 0.1))
        return out.astype(np.float64)

    sos20 = butter(4, 20, btype="low", fs=FS, output="sos")

    def chain_continuous(raw):
        y20 = sosfiltfilt(sos20, raw, padtype="odd", padlen=15)
        o = np.convolve(y20[::D], hq, "same")
        j = np.arange(len(raw)); qq = j // D; r = j % D
        ok = qq + 1 < len(o)
        ref = np.empty(len(raw))
        ref[ok] = (1 - r[ok] / D) * o[qq[ok]] + (r[ok] / D) * o[qq[ok] + 1]
        ref[~ok] = o[qq[~ok]]
        return ref

    def chain_blockwise(raw):
        nb = len(raw) // N
        out = np.full(nb * N, np.nan)
        left = np.full(CTX, raw[0])
        for k in range(nb):
            a = k * N; blk = raw[a:a + N]
            if k + 1 < nb:
                right = raw[a + N:a + N + CTX]
                if len(right) < CTX:
                    right = np.r_[right, np.full(CTX - len(right), raw[-1])]
            else:
                right = blk[-CTX:][::-1]
            span = np.r_[left, blk, right]
            out[a:a + N] = fir_flat_2000(sosfiltfilt(sos20, span, padtype="odd", padlen=15))
            left = blk[-CTX:].copy()
        return out

    fr = os.path.join(args.data_dir, "静息.csv")
    fi = os.path.join(args.data_dir, "惯性力.csv")
    if not (os.path.exists(fr) and os.path.exists(fi)):
        print("data not found (%s / %s): skip blockwise/stats checks" % (fr, fi))
        return 0

    raw_r = pd.read_csv(fr)["I0"].values.astype(float)
    raw_i = pd.read_csv(fi)["I0"].values.astype(float)
    ref_r, ref_i = chain_continuous(raw_r), chain_continuous(raw_i)
    dev_r, dev_i = chain_blockwise(raw_r), chain_blockwise(raw_i)
    nb = len(raw_r) // N
    e = (dev_r - ref_r[:nb * N])[N:-N]
    e2 = (dev_i - ref_i[:nb * N])[N:-N]
    print("blockwise vs continuous (blocks 1..nb-2): rest max %.6f V rms %.7f V | iner max %.6f V rms %.7f V"
          % (np.abs(e).max(), e.std(), np.abs(e2).max(), e2.std()))
    tr = slice(CTX + 400, -(CTX + 400))
    sr, si = winrms(ref_r, 1.0), winrms(ref_i, 1.0)
    print("stats: rest std %.4f max %.3f | iner std %.4f max %.3f | ratio %.2f | AUC1 %.3f AUC2 %.3f | >thr %d/%d"
          % (ref_r[tr].std(), np.abs(ref_r[tr]).max(), ref_i[tr].std(), np.abs(ref_i[tr]).max(),
             ref_i[tr].std() / ref_r[tr].std(), auc(sr, si), auc(winrms(ref_r, 2.0), winrms(ref_i, 2.0)),
             (si > sr.max()).sum(), len(si)))
    print("1 s-window RMS: rest %.3f-%.3f V | iner %.3f-%.3f V" % (sr.min(), sr.max(), si.min(), si.max()))

    if not args.no_fig:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            out = os.path.join(HERE, "..", "docs", "figs", "fig7_mode13_flat.png")
            t = np.arange(len(ref_r)) / FS
            m = (t >= 0.9) & (t <= 24.5)
            fig, axs = plt.subplots(3, 1, figsize=(16, 9.5))
            axs[0].plot(t[m], ref_r[m], color="#1f5fbf", lw=0.8)
            axs[0].set_ylim(-0.16, 0.16); axs[0].set_xlim(0.9, 24.5); axs[0].grid(alpha=0.3); axs[0].set_ylabel("V")
            axs[0].set_title("mode 13 emulation on REST raw: 20 Hz zero-phase + 1.2 Hz zero-phase FIR, std %.3f V"
                             % ref_r[tr].std(), fontsize=10)
            axs[1].plot(t[m], ref_i[m], color="#2ca02c", lw=0.8)
            axs[1].set_ylim(-0.22, 0.22); axs[1].set_xlim(0.9, 24.5); axs[1].grid(alpha=0.3); axs[1].set_ylabel("V")
            axs[1].set_title("same chain on INERTIAL raw: std %.3f V (%.2fx rest)"
                             % (ref_i[tr].std(), ref_i[tr].std() / ref_r[tr].std()), fontsize=10)
            tw = (np.arange(len(sr)) * 0.5 * FS + 0.3 * FS + 0.5 * FS) / FS
            axs[2].plot(tw, sr, color="#1f5fbf", lw=1.2, label="rest")
            axs[2].plot(tw, si, color="#2ca02c", lw=1.2, label="inertial")
            axs[2].axhline(sr.max(), color="crimson", ls="--", lw=0.9)
            axs[2].set_xlim(0.9, 24.5); axs[2].set_ylim(0, 0.22); axs[2].grid(alpha=0.3); axs[2].legend(fontsize=8)
            axs[2].set_xlabel("t / s"); axs[2].set_ylabel("1 s-window RMS / V")
            axs[2].set_title("1 s-window RMS: AUC %.3f" % auc(sr, si), fontsize=10)
            plt.tight_layout(); plt.savefig(out, dpi=110); plt.close()
            print("saved", os.path.normpath(out))
        except Exception as ex:
            print("figure skipped:", ex)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
