# DAC-SF/CNT — SF/CNT 压电薄膜骨传感数据采集固件（20 Hz 零相位滤波 / mode 13 压平版）

面向 **SF/CNT（丝素蛋白 / 碳纳米管）压电薄膜传感器** 的骨传感信号采集系统。本仓库收录其中的数据采集固件子项目：在 **STM32F407VET6 + AD7606（8 通道 16-bit ±5 V）** 原厂 40 kHz 采集固件基础上，增加 **20 Hz 四阶巴特沃斯滤波**（零相位 `filtfilt` 模式 11 / 因果单程模式 12）、**mode 13「压平」**（20 Hz 零相位 + 1.2 Hz 零相位线性相位 FIR，用于把静息压成平线看惯性力）、2 kHz 抽取与 USB CDC 输出，并附带 PC 端验收脚本、测试记录与实测数据。

> 最近更新：**2026-12-20 18:10** — 新增**总交接文档** `docs/交接文档_20261220.md`（当前状态 / 待办 / 文件地图）；新增离线**后端后处理** `tools/backend_postproc.py`（flat / diff / 1 s RMS / 阈值，静息 vs 惯性力 AUC 0.892 / 0.955）；新增 12-20 三组数据与 `测试1` 分析（**「晃」= 5.4 Hz，会被 1.2 Hz 的 mode 13 滤掉；PVA103 增益仍过大导致按区削顶**）；补齐 `data/` 原始 CSV 与 v2 回退 hex。
>
> 前次更新：**2026-12-20 17:40** — 新增 **mode 13「压平」模式（固件 v3）**：`AT+MODE=13` 输出 `<v>:raw,flat`（20 Hz 零相位 → 1.2 Hz 零相位 FIR，延迟 1.605 s，静息 std 0.030 V / 惯性力 0.064 V）。离线仿真通过、已编译 hex（sha256 `71145b71…`），**尚未上板烧录验证**。详见 `docs/mode13_压平模式_设计与验证_20261220.md`。
>
> 前次更新：**2026-12-15** — mode 11 段缝尖刺修正（v2，上下文重叠 filtfilt），首次完成 mode 12 硬件验证，新增验收脚本与第二轮实测；新增 `hardware/` 硬件资料与原厂固件基线。

---

> ## ⚠️ 采集前必看：VOFA+ 默认缓冲区只有 50000 点 = **25 秒**
>
> VOFA+ 的「缓冲区上限」默认 **50000 点**，在 2 kHz（Δt = 0.5 ms）下**只能装 25.0 s 数据**，是环形缓冲、新数据会覆盖最旧的数据。
> 一次「静止 5 s → 掰 5 s → 静止 5 s → 掰 5 s → 静止 5 s → 每 ~1.2 s 拨动一次（约 12 s）」的完整 protocol 约 **37 s**，
> 直接导出会**丢掉最早的约 12 s**（静止 5 s + 第一次掰 5 s 全没了）——2026-12-15 第二轮数据就是这样只拿到了后 25 s（从 protocol 约 12.5 s 处开始）。
>
> **做法**：把「缓冲区上限」从 `50000` 改成 **`100000`**（= 50 s）；或在每段 protocol 结束时立刻点导出；
> 或改用 `tools/` 里的 Python 脚本抓数（不受 VOFA+ 缓冲限制，但注意 CSV 解析由你自己负责）。
>
> 同一批容易踩的 VOFA+ 设置（都在波形区底部工具条）：**Δt 必须 0.5 ms**（填 1 ms 所有频率读数减半）、**Y 轴手动 −0.2 ~ 0.2 V**（别留给自动/旧量程，否则曲线被压成直线）、**先隐藏 I0 只看 I1**。VOFA+ 配置只在**正常退出时写盘**。

---

## 1. 系统链路

```
SF/CNT 压电薄膜传感器
        │  电荷信号（掰 / 拨动 → 数十~百余 mV 瞬态脉冲）
        ▼
PVA103 前置放大模块 (0.3 Hz – 30 kHz)
        ▼
AD7606   8 ch · 16-bit · ±5 V · 无过采样
        │  TIM4 40 kHz → CONVST；BUSY → EXTI → SPI1 DMA 读 8 字
        ▼
STM32F407VET6   HSE 25 MHz → SYSCLK 168 MHz
        │  ad7606_mv[0..7]  @ 40 kHz
        ├─→ 原始模式 mode 1..10（8 通道原样输出，兼容旧用法）
        │
        └─→ FILT20 滤波链
              20 点滑动平均抽取 → 2 kHz
              ├─ mode 11  2000 点成段 → 20 Hz sosfiltfilt（零相位，ctx 256）→ 延迟 1.128 s → <v>:raw,filt
              ├─ mode 12  逐点因果 IIR（DF2T，20 Hz）→ 延迟 ≈ 21 ms              → <v>:filt
              └─ mode 13  20 Hz 零相位 → 200 Hz 抽取域 241 抽头对称 FIR（1.2 Hz，±600 ms，零相位）
                          → 线性插值回 2 kHz，ctx 1210 → 延迟 1.605 s              → <v>:raw,flat
        ▼
USB1 (PA11/PA12) 虚拟串口  CDC · FireWater ASCII  →  VOFA+ / LabVIEW / 任意串口助手
```

**两个 Type-C 口别插错**

| 口 | 作用 | 枚举 |
|---|---|---|
| **USB1** | STM32 虚拟串口，数据流 / AT 命令 | `0483:5740`（如 COM3） |
| **USB2** | CMSIS-DAP 调试器（XV-Link），**烧录必须插这个** | `1A86:7021`（如 COM4） |

数据采集时只插 USB1 即可；烧录时把线换到 USB2（或两个口同时插）。

---

## 2. 固件功能与模式

通过 USB 虚拟串口发送 **AT 命令**（带回车 `\r\n`）切换模式，设置保存在 Flash（`0x080C0000`，Sector 10），重新上电保持。

| 模式 | 命令 | 输出格式 | 说明 |
|---|---|---|---|
| 1 | `AT+MODE=1` | `<v>:ch0,…,ch7` （3 位小数） | 原厂 8 通道原始输出（默认模式） |
| 2–8 | `AT+MODE=n` | 见源码 `logic.c` | 原厂其它格式 |
| 9 | `AT+M1CH=n` | `<ch>:%.3f` | 单通道直通（会覆盖 mode） |
| **11** | `AT+MODE=11` | `<v>:raw,filt`（5 位小数，两列） | **20 Hz 零相位滤波**：每 1 s 一段（2000 点），延迟 1.128 s；I0=2 kHz 抽取后原始、I1=零相位 20 Hz 滤波 |
| **12** | `AT+MODE=12` | `<v>:filt`（单列） | **20 Hz 因果单程滤波**：逐点输出，群延迟 ≈ 21 ms（单列以省 USB 带宽，保证 2 kHz 不丢点） |
| **13** | `AT+MODE=13` | `<v>:raw,flat`（两列） | **压平模式（v3 新增）**：20 Hz 零相位 + 1.2 Hz 零相位线性相位 FIR（200 Hz 抽取域 241 抽头，±600 ms），每 1 s 一段，延迟 **1.605 s**；I0=原始、I1=压平曲线（静息 std 0.030 V，惯性力 0.064 V）；切换后前 2 s 为启动瞬态，请丢弃 |
| 其它 | `AT` / `AT+BAUD=n` / `AT+RATE=n` / `AT+VREF=n` | 回 `OK` / `ERROR` | 探活与配置 |

### 2.1 数据链参数（实测核对）

| 项 | 值 | 依据 |
|---|---|---|
| HSE / SYSCLK | 25 MHz / 168 MHz | `systemclock.c`（PLLM=25, PLLN=336, PLLP=2） |
| APB1 / TIM4 | 42 MHz / 84 MHz | APB1 分频 4 |
| AD7606 触发率 | **40 kHz** | TIM4 PSC=83, ARR=24 → 84e6/(84×25) |
| 抽取 | 20 点滑动平均 → **2 kHz** | `FILT20_DECIM=20`；零点落在 2 kHz 整数倍，压混叠 |
| 滤波设计 | butter(4, 20 Hz, fs=2000) SOS ×2 级 | 每级直流增益 1 |
| 单位 | **V**（变量名 `ad7606_mv` 是历史遗留，实际 = code×5/32768） | `ad7606.c` |

### 2.2 三种滤波模式（11 / 12 / 13）

**mode 11 零相位（反因果，延迟 1.128 s）** — `filt20_stream.c` v2（2026-12-15）

- 每段 2000 点（1 s @ 2 kHz）做 `sosfiltfilt`（奇对称端点外推 padlen=15，与 `scipy.signal.sosfiltfilt` 逐点一致）。
- **v2 修正（重要）**：v1 每段单独外推，段首强烈 50 Hz 被镜像后产生 0.1–0.43 V、约 50 ms 的段缝尖刺；v2 改为**拼接上下文再滤波**，只取本段输出：

  ```
  s_in = [ 上一段末尾 256 点 | 本段 2000 点 | 下一段头部 256 点 ]
  ```

  256 点 = 128 ms ≈ 15 个滤波器时间常数。代价是等下一段凑够 256 点（128 ms），**总延迟 1.000 s → 1.128 s**。
- 进入模式后的第一段没有上文，用首样本填平（仅开头 ~0.1 s 有瞬态）。
- 每 10 段打印一行 `# rec=… period=1000 ms drop=…`；`drop` 是累计丢点数，**只在串口没被读取时暴涨**，正常读取时不变。

**mode 12 因果单程（延迟 ≈ 21 ms）**

- 同一组 biquad 只跑正向（DF2T，首样本用 `sosfilt_zi` 预置消除启动瞬态），逐点输出、无分段、无段缝。
- 0.5–5 Hz 群延迟 20.8 ms，20 Hz 处 −3.01 dB。
- 曾长期只做过 PC 端系数验证，**2026-12-15 首次上板通过**（见 §4）。

### 2.3 滤波性能（实测）

| 频段 | mode 11 原始 → 滤波后 衰减 | 备注 |
|---|---|---|
| 0.2–5 Hz | **0.0 dB** | 通带无衰减 |
| 5–20 Hz | −0.3 dB | |
| 20–45 Hz | −11.6 dB | |
| 50 Hz 工频 | **−63.8 dB**（另一轮 −64 dB） | 4 阶 × 前后向 ≈ 8 阶 |
| 100 Hz | −71 dB | |

### 2.4 mode 13 压平模式（v3，2026-12-20）

**用途**：静息时 5.3 Hz 背景振荡落在 20 Hz 通带内，mode 11 压不掉（静息 std 0.32 V）；mode 13 再做一级 **1.2 Hz 零相位低通**，把静息压成 ─ 线、惯性力摆动保留 2.17×（std 0.064 V vs 0.030 V），方便直观看「静息 vs 惯性力」（1 s 窗 RMS AUC 0.873、2 s 窗 0.941）。详见 `docs/mode13_压平模式_设计与验证_20261220.md`。

**处理链**（`filt20_stream.c` 的 `0x0D` 分支 + `lp12_fir.c`）：

```
raw 2 kHz → 分块 span 4420 点 = [上一段尾 1210 | 本段 2000 | 下一段头 1210]
          → LP20 零相位（butter4 20 Hz sosfiltfilt，作用于整个 span）
          → 10 倍抽取到 200 Hz（442 点）
          → 241 抽头对称线性相位 FIR（firwin(241, 1.2, kaiser 8, fs=200)，±600 ms，
            真零相位，系数 int16 Q20，只存中心+右半 121 个 = 242 B）
          → 201 个抽取域输出（t = 0,10,…,2000 ms）→ 线性插值回 2 kHz → 2000 点
输出 <v>:raw,flat（5 位小数，延迟 1.605 s）
```

- **为什么第二级不是 4 阶 IIR filtfilt**：1.2 Hz 极点时间常数 τ≈143 ms，分块零相位 IIR 的段缝瞬态需要 ≥1 s 上下文才能衰减到 mV 级（256 点上下文段缝 0.10 V，整链 0.74 V；1536 点仍 13–19 mV 且延迟 1.96 s）；对称线性相位 FIR 本身的记忆有限（±600 ms），ctx 1210 点即与连续处理逐点一致（离线 7–8 µV，**无段缝**）。
- **为什么抽取到 200 Hz**：MDK-Lite 链接上限 32 768 B（Code+RO）。直接做 2 kHz / 2401 抽头 float 表（4.8 KB）镜像 35 340 B 链接失败；抽取域 241 抽头 int16（242 B）后镜像 **30 584 B** 通过，CPU 从 4.8M 降到约 24k MAC/s。
- 幅频（dB）：0.5 Hz −0.84，0.8 Hz −2.18，1.2 Hz −5.10，2 Hz −16.0，3 Hz −48.1，5.3 Hz −84.8。
- 资源：Code 29 352 / RO 1 232 / RW 300 / ZI 91 332（RAM 91.6 KB < 128 KB）；`LP20` 核心未改，mode 11/12 代码路径未改（共享缓冲按最大 span 4420 开大）。
- 离线验证（`tools/mode13_offline_check.py`）：静息 std 0.0295 V / max 0.100 V；惯性力 0.0638 V / max 0.195 V；1 s 窗 RMS 0.010–0.064 vs 0.020–0.118 V。
- ⚠️ 切换模式后第一块（前 ~0.4 s）是启动瞬态（最大 0.12–0.39 V），**采数据请丢弃前 2 s**。
- ⚠️ **按 1.2 Hz 低通只保留慢波（0–1.2 Hz）**：`测试1` 里「晃出来的信号」主频 5.37 Hz，mode 13 会把晃**整体滤掉**（晃段 flat std 0.016 V，比静息 0.027 V 还低）。要看「晃」请用 mode 11 的 I1 或 2–8 Hz 带通（见 `docs/测试1_分析与mode13验证_20261220.md`）。
- ⚠️ **v3 尚未上板烧录/验证**（2026-12-20 构建时无 USB 设备）；上板后用 `tools/verify_after_flash.py`（已加第 [4] 步 mode 13 检查）验收。

---

## 3. 目录结构

```
.
├── README.md
├── .gitignore
├── firmware/
│   └── GrainLossMonitor_filt20/          # Keil MDK 工程（可直接打开/编译/烧录）
│       ├── Core/                          #   Inc + Src：应用源码（含本次新增/修改）
│       │   ├── Src/filt20_stream.c        #     ★ 抽取 + 双缓冲 + 模式 11/12/13 + USB 输出（共享缓冲按 span 4420 开）
│       │   ├── Src/lp20_filtfilt.c        #     ★ 20 Hz 滤波核心（用户提供的原始算法，未改一字）
│       │   ├── Src/lp12_fir.c             #     ★ 新增（v3）：1.2 Hz 零相位 FIR（200 Hz 抽取域 241 抽头，int16 Q20）
│       │   ├── Inc/lp12_fir.h
│       │   ├── Src/ad7606.c               #     ADC 采集回调（末尾加 FILT20_Push）
│       │   ├── Src/main.c                 #     主循环（新增 case 0x0B / 0x0C / 0x0D）
│       │   └── Src/save_info.c            #     AT 命令解析（mode 上限放到 0x0D）
│       ├── Drivers/  Middlewares/  USB_DEVICE/   # STM32F4 HAL / CMSIS / USB Device（CubeMX 原样）
│       ├── MDK-ARM/
│       │   ├── GrainLossMonitor.uvprojx   #   Keil 工程（AC6.24, -Os）
│       │   └── GrainLossMonitor/
│       │       ├── GrainLossMonitor.hex   #   ★ 预编译固件 v3 (2026-12-20，含 mode 13)，86 586 B，sha256 71145b71…
│       │       ├── GrainLossMonitor_v2_20261215.hex  # v2 回退 hex（12-15 烧录的版本），84 021 B，sha256 40698ce8…
│       │       └── GrainLossMonitor.axf
│       ├── LabVIEW/                       # 原厂配套 LabVIEW VI（显示用）
│       ├── Tools/usb_cdc_test.py          # 原厂二进制协议测试脚本（历史，已过期）
│       └── GrainLossMonitor.ioc           # CubeMX 工程
├── tools/                                 # PC 端验收 / 对比脚本（Python 3 + numpy + scipy + pyserial + pandas）
│   ├── verify_after_flash.py              #   ★ 烧录后一键验收（mode 11 无段缝 + mode 12 + mode 13 压平）
│   ├── backend_postproc.py                #   ★ 后端后处理（flat = LP1.2 / diff / 1 s RMS / 阈值；--eval 复现 fig8）
│   ├── mode13_offline_check.py            #   ★ mode 13 离线自检（重算 FIR 表 / 分块 vs 连续 / 静息-惯性力统计）
│   ├── verify_filt20.py                   #   抓数 + 分频段 RMS 表
│   └── compare_filt20.py                  #   抓数与 SciPy 逐段比对
├── docs/
│   ├── 交接文档_20261220.md                # ★★ 当前状态总览 / 待办 / 文件地图（接手先读）
│   ├── 交接文档_20Hz滤波固件.md            # 详细交付/设计/验证流水（§11 v2、§12 v3 mode 13、§13 后端+测试1）
│   ├── mode13_压平模式_设计与验证_20261220.md  # v3 mode 13：IIR→FIR 取舍、资源、离线验证、上板步骤
│   ├── 后端差分后处理_20261220.md          # ★ 后端「差分」实验：差分不除同带噪声；flat/diff 对比与脚本
│   ├── 测试1_分析与mode13验证_20261220.md  # ★ 测试1：晃=5.4 Hz、按区削顶、mode 13 逐段结果、建议
│   ├── 诊断_20261215_滤波看不到数据.md      # 段缝尖刺排查全过程（v1→v2）
│   ├── 分析_20261215_1428_第二轮数据.md    # 新固件上板后第二轮 protocol 数据分析
│   ├── 压平与判别_20261220.md              # 离线压平（带阻+1.5 → 仅 1.2 Hz 低通）与静息/惯性力判别
│   ├── 增益20x与mode13_离线试验_20261220.md # ×20 放大无增益的证明 / 窗口长度 / mode 13 提议
│   └── figs/
│       ├── figure_20261215_diagnosis.png  # v1 段缝尖刺 / 放大 / v2 模拟对比
│       ├── new_capture_annotated.png      # 第二轮数据：raw + 滤波 + 动作标注
│       ├── new_capture_zoom4.png          # 第二轮数据 4 段放大
│       ├── fig1_overview.png              # 12-20 三组数据总览（静息 / 按压 / 惯性力）
│       ├── fig2_compare.png               # 三组数据频谱 / 频段 / 活动度对比
│       ├── fig3_processing_chain.png      # 压平三步处理链（I1 → 带阻 → 1.5 Hz 低通）
│       ├── fig4_discrimination.png        # 1 s 窗 RMS 判别 / 50 Hz 幅度包络
│       ├── fig5_mode13_gain20.png         # ×20 放大后仍非直线 / AUC 与增益无关
│       ├── fig6_lp12_chain.png            # 20 Hz → 1.2 Hz 低通：静息平线 vs 惯性力摆动
│       ├── fig7_mode13_flat.png           # v3 mode 13 离线仿真输出（静息 / 惯性力 / 1 s 窗 RMS）
│       ├── fig8_backend_postproc.png      # ★ 后端脚本输出：静息 vs 惯性力 flat / diff / 1 s RMS + 阈值
│       └── fig_test1_*.png                # 测试1 5 张图（总览 / 晃放大 / 按+静息 / 三滤波对比 / BP 晃 vs 静息）
├── hardware/                              # 硬件资料（详见 hardware/README.md）
│   ├── PVA103放大模块说明书(4).pdf          # 前置放大模块说明书
│   ├── SCH_CMSIS-DAP+485+8路16位ADC+STM32F407VET6_2026-10-16.pdf   # 采集板原理图
│   ├── 上位机软件使用教程.docx             # 原厂上位机/VOFA+ 使用教程
│   └── original_firmware_8ch_AD7606/      # 原厂 8 通道采集固件基线（未加 20 Hz 滤波，mode 1..8）
└── data/
    ├── 261215 1428-自制.csv               # 12-15 第二轮实测（50 000 行 × 2 列 @ 2 kHz = 25 s，I0=raw, I1=filt）
    ├── 静息.csv / 按压.csv / 惯性力.csv    # 12-20 三组数据（各 49 776 行 = 24.89 s；mode 11）
    ├── 测试1.csv                           # 12-20 测试1（49 776 行 = 24.89 s；晃 0–13 s / 按 13.7–20.5 s / 静息 21.5–24.9 s）
    └── 测试1_postproc.csv                  # 测试1 经后端脚本处理的输出示例（t_s, flat_V, diff_V, rms1s_V, active）
```

---

## 4. 上板验证结果（2026-12-15，实测）

**烧录**（CMSIS-DAP / Keil 命令行）：`Erase Done. Programming Done. Verify OK. Application running`，hex = 84 021 B，sha256 前缀 `40698ce84c8c6997`。

**`python tools/verify_after_flash.py`**（COM3，自动找 `0483:5740`）：

| 检查 | 结果 |
|---|---|
| `AT` 探活 | OK |
| `AT+MODE=11` | OK；两列 ~1954 行/s；与连续整段 filtfilt 逐点比 **max 0.0012 V / rms 0.00004 V** → 无段缝尖刺 **PASS** |
| `AT+MODE=12` | OK（**首次硬件验证**）；单列 ~2000 行/s；相邻点最大跳变 0.0003 V → **PASS** |
| 收尾 | 自动 `AT+MODE=11` 恢复 |

**实测数据（`data/261215 1428-自制.csv`，新固件 mode 11）**

- 滤波列相邻跳变 >0.02 V 的数量：**0 个**（v1 同条件 24 个）；与连续 filtfilt 比 max 0.0013 V / rms 4e-5 V。
- raw 50 Hz rms 0.159 V（长引线拾取）→ 滤波后 0.0001 V（约 −64 dB）。
- 静止段本底 std **3.3–5.8 mV**。
- 动作 protocol（静止 → 掰住 5 s → 静止 → 每 ~1.2 s 拨动）响应：掰按下 −45/+48 mV、松开 **+82 mV**；拨动 ×10 每次「先尖谷后正回弹」，dip −20 ~ **−148 mV**，间隔 1.09–1.46 s（均值 1.25 s）。

![第二轮实测](docs/figs/new_capture_annotated.png)

### 4.1 v3（2026-12-20，mode 13）状态

- **已编译**：Keil AC6.24，0 error / 0 warning；Code 29 352 + RO 1 232 = 镜像 **30 584 B**（MDK-Lite 上限 32 768，余 2 184 B）；RAM RW+ZI **91.6 KB**（< 128 KB）；hex 86 586 B，sha256 `71145b71ccc81b9e…`。
- **离线验证通过**（`tools/mode13_offline_check.py`，float32 固件仿真 vs float64 连续参考）：分块无段缝（内部块 max 7–8 µV）；静息 std 0.0295 V / max 0.100 V；惯性力 std 0.0638 V / max 0.195 V（2.17×）；1 s 窗 RMS AUC 0.873，2 s 窗 0.941；首块启动瞬态 ~0.4 s（丢弃前 2 s）。
- **尚未上板**：构建时（2026-12-20 17:40）本机无 USB 设备（`0483:5740` / `1A86:7021` 均不在线，无 COM 口）。烧录后运行更新后的 `tools/verify_after_flash.py`，其第 [4] 步会验证 mode 13。

### 4.2 2026-12-20 两批新数据（离线分析，mode 11 v2）

- **静息 / 按压 / 惯性力**（各 24.89 s）：固件正常（I1 vs 连续 20 Hz filtfilt max 2.5–5.2 mV）；但 raw 50 Hz 幅度涨到 **1.8–2.0 V**（12-15 为 0.22 V），按压 raw 撞 ±5 V 轨 **587 点 = 1.18%**；「静息」含 **5.1–5.5 Hz、±0.45 V** 持续振荡（3–8 Hz rms 0.353 V）。按压 = 0–3 Hz 大慢波（0–1 Hz rms 0.959 V），与静息/惯性力可分；惯性力与静息需靠压平/带通才能分。详见 `docs/压平与判别_20261220.md`、`docs/后端差分后处理_20261220.md`。
- **测试1**（24.89 s，晃 0–13 s / 按 13.7–20.5 s / 静息 21.5–24.9 s）：晃 = **5.37 Hz ±0.4 V**，1.2 Hz 低通（mode 13 / flat）把它整体滤掉（晃段 flat std 0.016 V < 静息 0.027 V）；按区 raw 削顶 **3 490 点 = 7.01%**（按区 24.9%，单秒最高 63%）。**PVA103 增益仍需降约 3× 重采**；要看「晃」用 mode 11 I1 或 2–8 Hz 带通（晃 vs 静息 2.45×）。详见 `docs/测试1_分析与mode13验证_20261220.md`。
- **后端算法** `tools/backend_postproc.py`：flat（LP1.2 零相位）+ diff（去 0.4 Hz 基线）+ 1 s RMS + 静息标定阈值（×1.2 = 0.0814 V）；静息 vs 惯性力 AUC **0.892 / 0.955**，静息 0% 超阈、惯性力 26% 超阈。

---

## 5. 快速开始

### 5.1 直接烧录（推荐）

1. 把 USB 线插到采集板的 **USB2（CMSIS-DAP）** 口。
2. Keil 打开 `firmware/GrainLossMonitor_filt20/MDK-ARM/GrainLossMonitor.uvprojx`，按 **F8**（Download）；或命令行：
   ```bash
   "D:/Keil_v5/UV4/UV4.exe" -f GrainLossMonitor.uvprojx -j0 -o flash.log
   ```
   日志出现 `Erase Done. Programming Done. Verify OK.` 即成功。
3. 把线换回 **USB1** 口，设备枚举为 `0483:5740` 虚拟串口（例：COM3）。

> 工具链：Keil MDK 5.43a + Arm Compiler 6.24 + `Keil::STM32F4xx_DFP 3.1.1`；优化 `-Os`；MDK-Lite 链接上限 **32 768 B**（Code+RO）。当前 v3 镜像 **30 584 B**（v2 为 29 660 B）；直接放 2 kHz 2401 抽头 float FIR 表会到 35 340 B 而链接失败，故 mode 13 的第二级用 200 Hz 抽取域 241 抽头 int16（详见 `docs/mode13_压平模式_设计与验证_20261220.md`）。

### 5.2 采集（VOFA+）

| 设置 | 值 |
|---|---|
| 数据引擎 | **FireWater** |
| 端口 / 波特率 | STM32 虚拟串口（如 COM3）/ 任意（CDC 忽略，填 460800） |
| **Δt** | **0.5 ms**（2 kHz；填 1 ms 会让频率读数减半） |
| 缓冲区上限 | **必须改 100000**（50 s）；默认 50000 只有 25 s，长 protocol 会被环形缓冲覆盖前半段（见顶部 ⚠️） |
| Y 轴 | 手动 **−0.2 ~ 0.2 V**（或点 Auto）；避免被其它量程压成直线。mode 13 的 flat 范围：静息 ±0.1 V、惯性力 ±0.2 V，同一量程即可 |
| 通道 | 发 `AT+MODE=11` 后得到 I0=原始、I1=滤波；发 `AT+MODE=13` 后得到 I0=原始、I1=**压平**（同样隐藏 I0 只看 I1）；建议先隐藏 I0 只看 I1 |
| mode 13 注意 | 切换后延迟 1.605 s 出第一块；第一块前 ~0.4 s 是启动瞬态，**采数据请丢弃前 2 s**；要回到 20 Hz 滤波发 `AT+MODE=11` |

串口助手/脚本里的最常用命令：

```
AT                 → OK
AT+MODE=11         → OK      # 20 Hz 零相位，两列 raw,filt，延迟 1.128 s
AT+MODE=12         → OK      # 20 Hz 因果，单列 filt，延迟 ~21 ms
AT+MODE=13         → OK      # 压平（v3）：20 Hz 零相位 + 1.2 Hz 零相位 FIR，两列 raw,flat，延迟 1.605 s
AT+MODE=1          → OK      # 回到原厂 8 通道原始输出
```

### 5.3 验收 / 复现分析

```bash
pip install pyserial numpy scipy pandas matplotlib
python tools/verify_after_flash.py --port COM3      # 烧录后验收（mode 11/12/13，约 33 s；v3 才能过第 [4] 步）
python tools/mode13_offline_check.py --data-dir data  # 离线自检 mode 13（无需硬件；读 data/{静息,惯性力}.csv）
python tools/backend_postproc.py --eval --data-dir data   # 后端后处理：静息 vs 惯性力 + 出 fig8
python tools/backend_postproc.py --input data/测试1.csv --rest data/静息.csv --out out.csv
python tools/verify_filt20.py --secs 6              # 抓数 + 分频段 RMS
python tools/compare_filt20.py                      # 与 SciPy 逐点比对
```

---

## 6. 已知事项 / 踩坑记录

- **mode 11 的 1 s 分段延迟不能归零**，要低延迟只能用 mode 12。v1 的段缝尖刺在 50 Hz 大时出现 0.1–0.43 V 尖刺，v2 已修（见 `docs/诊断_20261215_滤波看不到数据.md`）。
- **mode 13（v3）**：第二级是 1.2 Hz 零相位**线性相位 FIR**（不是 4 阶 Butterworth IIR 的逐位复刻；1.2 Hz IIR 的 τ≈143 ms，256 点上下文段缝 0.1 V 级，见 §2.4）；延迟 1.605 s；**切模式后前 2 s 不要用**（首块前 ~0.4 s 启动瞬态）；**v3 hex 尚未上板验证**（只有离线 float32 仿真：无段缝、统计与理想 IIR 链一致）。
- **MDK-Lite 32 KB 链接上限**：镜像 = Code + RO-data。加 float 系数表前先估算；本次 2401 抽头 float 表（4.8 KB）直接把镜像顶到 35 340 B，改抽取域 int16（242 B）才过。后续加功能注意余量只有 ~2 KB。
- **PVA103 增益过大（2026-12-20 两次采集）**：raw 50 Hz 幅度 1.8–2.3 V、按压 raw 撞 ±5 V 轨 1.2%（`按压.csv`）到 7.0%（`测试1.csv`，按区 24.9%）→ 滤波后 ±5.5 V 过冲，**幅度不可定量**。先把增益降约 **3×**（验收 raw 峰值 ≤4 V、clip=0）再重采。
- **「晃」≠ 慢波**：`测试1` 的晃是 **5.37 Hz**，1.2 Hz 低通（mode 13 / 后端 flat）会把它整体滤掉；要看晃用 mode 11 的 I1 或 **2–8 Hz 带通**（晃 std 0.298 V vs 静息 0.122 V）。mode 13 只适合看按/松等 0–1.2 Hz 慢波。
- **5–6.5 Hz 机械背景未定位**：12-20 静息 5.3 Hz ±0.45 V、测试1 静息残余 ±0.15 V（12-15 安静本底仅 3–6 mV）。排查：放稳关风扇 / PVA103 输入短接 / 改固定方式。
- **差分不是去噪**：逐点/延迟差分/减滑动平均都不能去掉 0.2–1.5 Hz 同带本底（延迟差分 AUC 0.679/0.807）；`diff = flat − LP0.4(flat)` 只是去慢基线，AUC 与 flat 相当（0.884/0.949 vs 0.892/0.955）。
- **VOFA+ 配置只在正常关闭时写盘**；改完设置请正常退出一次。2026-12-20 用户截图显示 Δt=1 ms、Y≈±11 V（本机存档仍是 0.5 ms / 100000 / ±0.2 / 隐藏 I0）——打开后先核对。
- `AT+MODE=12` 在 2026-12-11 交付的版本里**没有烧进过芯片**（板子里是 17:24 的中间版，上限 0x0B，会回 `ERROR`）；2026-12-15 的 v2 hex 已包含并验证。
- `drop` 计数是自进入模式以来的累计值，串口没人读时疯狂增长属正常；`period` 应稳定 1000 ms。
- AD7606 通道映射：SPI 字序 `(stream_index+4)%8` → ch0 对应 AIN1。
- 原 `USB_CDC_PROTOCOL.md`（274 字节二进制帧）已过期，本仓库以源码 ASCII 输出为准，未收录。

---

## 7. 文档与参考

- `docs/交接文档_20261220.md` — **★ 当前状态总览**：板内版本/v3 未烧录、阻塞问题（增益/5–6 Hz）、待办 P0–P2、文件地图、复跑命令、交接清单
- `docs/交接文档_20Hz滤波固件.md` — 硬件/时序/改动清单/三种模式/验证/编译烧录/排错/2026-12-15 v2 + 2026-12-20 v3（§12）+ 后端与测试1（§13）
- `docs/mode13_压平模式_设计与验证_20261220.md` — v3 mode 13：设计链、IIR→FIR 的定量取舍、Flash 约束、资源、离线验证、上板步骤
- `docs/后端差分后处理_20261220.md` — 后端「差分」实验结论：差分只换频响不除同带噪声；flat/diff 对比、滑窗 RMS、阈值标定
- `docs/测试1_分析与mode13验证_20261220.md` — 测试1 逐段分析：晃=5.37 Hz 被 1.2 Hz 滤掉、按区削顶 7.01%、50 Hz 2.2 V、建议
- `docs/诊断_20261215_滤波看不到数据.md` — 段缝尖刺根因定位与修正（含 CSV 与在线抓包证据）
- `docs/分析_20261215_1428_第二轮数据.md` — 第二轮数据逐段分析
- `docs/压平与判别_20261220.md` — 为什么压平用 1.2 Hz 低通；静息 vs 惯性力判别（1 s / 2 s 窗 AUC）
- `docs/增益20x与mode13_离线试验_20261220.md` — ×20 放大不改变 SNR 的离线证明、窗口长度影响
- `hardware/README.md` — PVA103 说明书、采集板原理图、上位机教程、原厂固件基线说明
- 滤波核心 `lp20_filtfilt.c` 为原始提供版本，**未改动**；系数表与 SciPy `butter(4, 20, fs=2000, output='sos')` 一致
- mode 13 的 1.2 Hz FIR：`firwin(241, 1.2, window=('kaiser', 8.0), fs=200)`（200 Hz 抽取域），系数 int16 Q20 存在 `lp12_fir.c`，与 `tools/mode13_offline_check.py` 的设计值逐项比对一致

## 8. 说明

- 本仓库为科研项目工作仓库：包含 20 Hz 滤波固件子项目 + 采集板/PVA103 硬件资料与原厂固件基线；传感器工艺、自研 PCB（ChrisBox / Multi-Ferro-DAQ）等其它资料不在此仓库。
- 数据与代码仅供研究、学习交流使用。
