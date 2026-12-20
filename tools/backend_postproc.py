"""后端后处理算法：压平 + 差分去基线 + 滑窗 RMS 包络 + 阈值判别（离线 Python）。

输入：VOFA+ 导出的 CSV（I0=raw 2 kHz、I1=mode 11 的 20 Hz 零相位列），或任意一列 2 kHz 数据。
输出：带 flat_V / diff_V / rms1s_V / active 的 CSV + 静息 vs 惯性力对比图（--eval）。

信号链（全部零相位，fs = 2000 Hz）：
  y[n]（I1，已是 20 Hz 零相位；若给 raw I0 先做同样的 20 Hz 零相位）
    → 去均值
    → 压平：低通 1.2 Hz（4 阶 butter，sosfiltfilt）                    → flat
    → 差分去基线：d[n] = flat[n] − LPF0.4(flat)[n]                     → diff（可选）
    → 包络：1 s 滑动窗 RMS（hop 0.25 s）                                → rms1s
    → 阈值：静息校准段 rms 最大值 × margin（默认 1.2） → active = rms1s > thr

用法：
  python backend_postproc.py --eval                      # 跑 静息/惯性力 对比 + 出图
  python backend_postproc.py --input data.csv --rest rest.csv --out out.csv
  python backend_postproc.py --input data.csv --out out.csv     # 不给 --rest 则只算不判别

仓库内（tools/backend_postproc.py，数据在 data/）：
  python tools/backend_postproc.py --eval --data-dir data
  python tools/backend_postproc.py --input data/测试1.csv --rest data/静息.csv --out out.csv
"""
import argparse
import os

import numpy as np
import pandas as pd
from scipy.signal import butter, sosfiltfilt

FS = 2000.0
_HERE = os.path.dirname(os.path.abspath(__file__))
_FIG_REL = os.path.normpath(os.path.join(_HERE, "..", "docs", "figs", "fig8_backend_postproc.png"))
OUT_FIG = _FIG_REL if os.path.isdir(os.path.dirname(_FIG_REL)) else os.path.join(_HERE, "fig8_backend_postproc.png")


def lp_zero_phase(x, fc, order=4, fs=FS):
    sos = butter(order, fc, btype="low", fs=fs, output="sos")
    return sosfiltfilt(sos, x, padtype="odd", padlen=15)


def flatten(y, fs=FS):
    """y（20 Hz 零相位后的信号）→ (flat, diff)。
    flat = 低通 1.2 Hz 零相位；diff = flat − 低通 0.4 Hz(flat)（差分去慢基线）。"""
    y = np.asarray(y, dtype=float)
    y = y - y.mean()
    flat = lp_zero_phase(y, 1.2, fs=fs)
    diff = flat - lp_zero_phase(flat, 0.4, fs=fs)
    return flat, diff


def sliding_rms(x, win_s=1.0, hop_s=0.25, fs=FS):
    """滑窗 RMS（因果包络）。返回 (窗中心时刻 s, rms)。"""
    n = int(round(win_s * fs))
    h = int(round(hop_s * fs))
    cs = np.r_[0.0, np.cumsum(np.asarray(x, dtype=float) ** 2)]
    idx = np.arange(0, len(x) - n + 1, h)
    rms = np.sqrt(np.maximum(cs[idx + n] - cs[idx], 0.0) / n)
    return (idx + n / 2.0) / fs, rms


def auc(a, b):
    """P(b > a)：0.5 = 无区分度，1 = 完全分开。"""
    a = np.sort(np.asarray(a))
    b = np.asarray(b)
    return float(np.searchsorted(a, b).sum() / (len(a) * len(b)))


def load_csv(path, column=None):
    df = pd.read_csv(path)
    if column is not None:
        return df[column].values.astype(float)
    for c in ("I1", "filt", "flat"):
        if c in df.columns:
            return df[c].values.astype(float)
    num = [c for c in df.columns if np.issubdtype(df[c].dtype, np.number)]
    return df[num[0]].values.astype(float)


def calib_threshold(rest_csv, win_s=1.0, hop_s=0.25, margin=1.2, fs=FS):
    y = load_csv(rest_csv)
    flat, _ = flatten(y, fs)
    _, rms = sliding_rms(flat, win_s, hop_s, fs)
    rms = rms[4:-4]                      # 去掉两端各 1 s（filtfilt 边界）
    return float(rms.max() * margin), float(rms.max())


def process_file(path, rest_csv=None, win_s=1.0, hop_s=0.25, margin=1.2, out_csv=None, fs=FS):
    y = load_csv(path)
    flat, diff = flatten(y, fs)
    t_rms, rms = sliding_rms(flat, win_s, hop_s, fs)
    thr = None
    if rest_csv is not None:
        thr, rest_max = calib_threshold(rest_csv, win_s, hop_s, margin, fs)
        print("calibration: rest 1 s-window RMS max = %.4f V -> threshold (x%.2f) = %.4f V"
              % (rest_max, margin, thr))
    t = np.arange(len(y)) / fs
    out = pd.DataFrame({"t_s": t, "flat_V": flat, "diff_V": diff,
                        "rms1s_V": np.interp(t, t_rms, rms)})
    out["active"] = (out["rms1s_V"] > thr).astype(int) if thr is not None else 0
    if out_csv:
        out.to_csv(out_csv, index=False, float_format="%.6f")
    return dict(flat=flat, diff=diff, t_rms=t_rms, rms=rms, thr=thr)


def evaluate(data_dir, margin=1.2, fig_path=None):
    fig_path = fig_path or OUT_FIG
    rest_path = os.path.join(data_dir, "静息.csv")
    iner_path = os.path.join(data_dir, "惯性力.csv")
    rest = load_csv(rest_path)
    iner = load_csv(iner_path)
    fr_flat, fr_diff = flatten(rest)
    fi_flat, fi_diff = flatten(iner)
    tr = slice(int(1.0 * FS), -int(1.0 * FS))

    def wr(x, ws, hop=None):
        hop = hop or ws / 2
        n = int(round(ws * FS)); h = int(round(hop * FS))
        k = np.arange(int(0.3 * FS), len(x) - n - int(0.3 * FS), h)
        return np.array([np.sqrt((x[i:i + n] ** 2).mean()) for i in k])

    print("后端信号对比（静息 vs 惯性力，I1 列）：")
    print("%-34s %9s %9s %6s %7s %7s %11s" % ("method", "rest std", "iner std", "ratio", "AUC1", "AUC2", "> rest max"))
    for nm, a, b in (("flat = LP1.2 零相位", fr_flat, fi_flat),
                     ("diff = flat − LP0.4(flat)", fr_diff, fi_diff)):
        sr, si = wr(a, 1.0), wr(b, 1.0)
        r2, i2 = wr(a, 2.0, 1.0), wr(b, 2.0, 1.0)
        print("%-34s %9.4f %9.4f %6.2f %7.3f %7.3f %5d/%-4d"
              % (nm, a[tr].std(), b[tr].std(), b[tr].std() / a[tr].std(),
                 auc(sr, si), auc(r2, i2), (si > sr.max()).sum(), len(si)))

    # 阈值：用静息 1 s 窗 RMS 最大值 × margin
    t_r, rms_r = sliding_rms(fr_flat, 1.0, 0.25)
    rest_max = rms_r[4:-4].max()
    thr = rest_max * margin
    t_i, rms_i = sliding_rms(fi_flat, 1.0, 0.25)
    t_rd, rms_rd = sliding_rms(fr_diff, 1.0, 0.25)
    t_id, rms_id = sliding_rms(fi_diff, 1.0, 0.25)
    print("threshold = rest max %.4f V x %.2f = %.4f V" % (rest_max, margin, thr))
    print("  flat 1 s-RMS above thr: rest %.0f%%, inertial %.1f%%"
          % (100 * np.mean(rms_r > thr), 100 * np.mean(rms_i > thr)))
    print("  diff 1 s-RMS above thr: rest %.0f%%, inertial %.1f%%"
          % (100 * np.mean(rms_rd > thr), 100 * np.mean(rms_id > thr)))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = np.arange(len(rest)) / FS
    fig, axs = plt.subplots(3, 2, figsize=(16, 9.5), sharex="col")
    cols = ("#1f5fbf", "#2ca02c")
    for j, (nm, fl, df_, trms, ti_) in enumerate((
            ("REST", fr_flat, fr_diff, rms_r, t_r),
            ("INERTIAL", fi_flat, fi_diff, rms_i, t_i))):
        axs[0, j].plot(t, fl, color=cols[j], lw=0.8)
        axs[0, j].set_ylim(-0.16, 0.16); axs[0, j].set_xlim(0, 24.8); axs[0, j].grid(alpha=0.3)
        axs[0, j].set_ylabel("V")
        axs[0, j].set_title("%s: flat = LP1.2 zero-phase (std %.4f V)" % (nm, fl[tr].std()), fontsize=10)
        axs[1, j].plot(t, df_, color="#8e44ad", lw=0.8)
        axs[1, j].set_ylim(-0.12, 0.12); axs[1, j].set_xlim(0, 24.8); axs[1, j].grid(alpha=0.3)
        axs[1, j].set_ylabel("V")
        axs[1, j].set_title("%s: diff = flat − LP0.4(flat) (std %.4f V)" % (nm, df_[tr].std()), fontsize=10)
        axs[2, j].plot(ti_, trms, color=cols[j], lw=1.2)
        axs[2, j].axhline(thr, color="crimson", ls="--", lw=0.9)
        axs[2, j].fill_between(ti_, 0, trms, where=(trms > thr), color="crimson", alpha=0.25)
        axs[2, j].set_ylim(0, 0.13); axs[2, j].set_xlim(0, 24.8); axs[2, j].grid(alpha=0.3)
        axs[2, j].set_xlabel("t / s"); axs[2, j].set_ylabel("1 s-window RMS / V")
        axs[2, j].set_title("%s: 1 s-window RMS of flat; thr %.4f V; above: %.0f%%"
                            % (nm, thr, 100 * np.mean(trms > thr)), fontsize=10)
    plt.tight_layout()
    plt.savefig(fig_path, dpi=110)
    plt.close()
    print("saved", fig_path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--input", help="待处理 CSV（VOFA+ 导出，含 I0/I1 列；取 I1）")
    ap.add_argument("--rest", help="静息校准 CSV（用其 1 s 窗 RMS 最大值 × margin 定阈值）")
    ap.add_argument("--out", help="输出 CSV")
    ap.add_argument("--margin", type=float, default=1.2, help="阈值余量（默认 1.2）")
    ap.add_argument("--eval", action="store_true", help="跑静息/惯性力对比并出图")
    ap.add_argument("--data-dir", default=r"C:\Users\Administrator\Downloads")
    ap.add_argument("--fig", help="--eval 输出图路径（默认 docs/figs/fig8_backend_postproc.png 或脚本旁）")
    args = ap.parse_args()

    if args.eval:
        evaluate(args.data_dir, args.margin, fig_path=args.fig)
        return 0
    if not args.input:
        ap.print_help()
        return 0
    res = process_file(args.input, args.rest, margin=args.margin, out_csv=args.out)
    if res["thr"] is not None:
        print("fraction active = %.1f%%" % (100 * np.mean(res["rms"] > res["thr"])))
    if args.out:
        print("wrote", args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
