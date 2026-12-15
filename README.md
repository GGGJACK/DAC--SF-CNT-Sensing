# DAC-SF/CNT — SF/CNT 压电薄膜骨传感数据采集固件（20 Hz 零相位滤波版）

面向 **SF/CNT（丝素蛋白 / 碳纳米管）压电薄膜传感器** 的骨传感信号采集系统。本仓库收录其中的数据采集固件子项目：在 **STM32F407VET6 + AD7606（8 通道 16-bit ±5 V）** 原厂 40 kHz 采集固件基础上，增加 **20 Hz 四阶巴特沃斯滤波**（零相位 `filtfilt` 模式 11 / 因果单程模式 12）、2 kHz 抽取与 USB CDC 输出，并附带 PC 端验收脚本、测试记录与实测数据。

> 最近更新：**2026-12-15** — mode 11 段缝尖刺修正（v2，上下文重叠 filtfilt），首次完成 mode 12 硬件验证，新增验收脚本与第二轮实测；新增 `hardware/` 硬件资料与原厂固件基线。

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
        └─→ FILT20 滤波链（本次新增）
              20 点滑动平均抽取 → 2 kHz
              ├─ mode 11  2000 点成段 → sosfiltfilt（零相位）→ 延迟 1.128 s
              └─ mode 12  逐点因果 IIR（DF2T）→ 延迟 ≈ 21 ms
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

### 2.2 两种 20 Hz 滤波模式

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

---

## 3. 目录结构

```
.
├── README.md
├── .gitignore
├── firmware/
│   └── GrainLossMonitor_filt20/          # Keil MDK 工程（可直接打开/编译/烧录）
│       ├── Core/                          #   Inc + Src：应用源码（含本次新增/修改）
│       │   ├── Src/filt20_stream.c        #     ★ 抽取 + 双缓冲 + 模式 11/12 + USB 输出
│       │   ├── Src/lp20_filtfilt.c        #     ★ 滤波核心（用户提供的原始算法，未改一字）
│       │   ├── Src/ad7606.c               #     ADC 采集回调（末尾加 FILT20_Push）
│       │   ├── Src/main.c                 #     主循环（新增 case 0x0B / 0x0C）
│       │   └── Src/save_info.c            #     AT 命令解析（mode 上限放到 0x0C）
│       ├── Drivers/  Middlewares/  USB_DEVICE/   # STM32F4 HAL / CMSIS / USB Device（CubeMX 原样）
│       ├── MDK-ARM/
│       │   ├── GrainLossMonitor.uvprojx   #   Keil 工程（AC6.24, -Os）
│       │   └── GrainLossMonitor/
│       │       ├── GrainLossMonitor.hex   #   ★ 预编译固件 v2 (2026-12-15)，可直接烧录
│       │       └── GrainLossMonitor.axf
│       ├── LabVIEW/                       # 原厂配套 LabVIEW VI（显示用）
│       ├── Tools/usb_cdc_test.py          # 原厂二进制协议测试脚本（历史，已过期）
│       └── GrainLossMonitor.ioc           # CubeMX 工程
├── tools/                                 # PC 端验收 / 对比脚本（Python 3 + numpy + scipy + pyserial）
│   ├── verify_after_flash.py              #   ★ 烧录后一键验收（mode 11 无段缝 + mode 12 可用）
│   ├── verify_filt20.py                   #   抓数 + 分频段 RMS 表
│   └── compare_filt20.py                  #   抓数与 SciPy 逐段比对
├── docs/
│   ├── 交接文档_20Hz滤波固件.md            # 完整交付/设计/验证记录（含 §11 v2 与上板结果）
│   ├── 诊断_20261215_滤波看不到数据.md      # 段缝尖刺排查全过程（v1→v2）
│   ├── 分析_20261215_1428_第二轮数据.md    # 新固件上板后第二轮 protocol 数据分析
│   └── figs/
│       ├── figure_20261215_diagnosis.png  # v1 段缝尖刺 / 放大 / v2 模拟对比
│       ├── new_capture_annotated.png      # 第二轮数据：raw + 滤波 + 动作标注
│       └── new_capture_zoom4.png          # 第二轮数据 4 段放大
├── hardware/                              # 硬件资料（详见 hardware/README.md）
│   ├── PVA103放大模块说明书(4).pdf          # 前置放大模块说明书
│   ├── SCH_CMSIS-DAP+485+8路16位ADC+STM32F407VET6_2026-10-16.pdf   # 采集板原理图
│   ├── 上位机软件使用教程.docx             # 原厂上位机/VOFA+ 使用教程
│   └── original_firmware_8ch_AD7606/      # 原厂 8 通道采集固件基线（未加 20 Hz 滤波，mode 1..8）
└── data/
    └── 261215 1428-自制.csv               # 第二轮实测（50000 行 × 2 列 @ 2 kHz = 25 s，I0=raw, I1=filt）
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

> 工具链：Keil MDK 5.43a + Arm Compiler 6.24 + `Keil::STM32F4xx_DFP 3.1.1`；优化 `-Os`（O3 下 35 KB 会撞 MDK-Lite 的 32 KB 链接上限，当前 Code+RO = 29 660 B）。

### 5.2 采集（VOFA+）

| 设置 | 值 |
|---|---|
| 数据引擎 | **FireWater** |
| 端口 / 波特率 | STM32 虚拟串口（如 COM3）/ 任意（CDC 忽略，填 460800） |
| **Δt** | **0.5 ms**（2 kHz；填 1 ms 会让频率读数减半） |
| 缓冲区上限 | **必须改 100000**（50 s）；默认 50000 只有 25 s，长 protocol 会被环形缓冲覆盖前半段（见顶部 ⚠️） |
| Y 轴 | 手动 **−0.2 ~ 0.2 V**（或点 Auto）；避免被其它量程压成直线 |
| 通道 | 发 `AT+MODE=11` 后得到 I0=原始、I1=滤波；建议先隐藏 I0 只看 I1 |

串口助手/脚本里的最常用命令：

```
AT                 → OK
AT+MODE=11         → OK      # 20 Hz 零相位，两列 raw,filt，延迟 1.128 s
AT+MODE=12         → OK      # 20 Hz 因果，单列 filt，延迟 ~21 ms
AT+MODE=1          → OK      # 回到原厂 8 通道原始输出
```

### 5.3 验收 / 复现分析

```bash
pip install pyserial numpy scipy
python tools/verify_after_flash.py --port COM3      # 烧录后验收（约 17 s）
python tools/verify_filt20.py --secs 6              # 抓数 + 分频段 RMS
python tools/compare_filt20.py                      # 与 SciPy 逐点比对
```

---

## 6. 已知事项 / 踩坑记录

- **mode 11 的 1 s 分段延迟不能归零**，要低延迟只能用 mode 12。v1 的段缝尖刺在 50 Hz 大时出现 0.1–0.43 V 尖刺，v2 已修（见 `docs/诊断_20261215_滤波看不到数据.md`）。
- **VOFA+ 配置只在正常关闭时写盘**；改完设置请正常退出一次。
- `AT+MODE=12` 在 2026-12-11 交付的版本里**没有烧进过芯片**（板子里是 17:24 的中间版，上限 0x0B，会回 `ERROR`）；2026-12-15 的 v2 hex 已包含并验证。
- `drop` 计数是自进入模式以来的累计值，串口没人读时疯狂增长属正常；`period` 应稳定 1000 ms。
- AD7606 通道映射：SPI 字序 `(stream_index+4)%8` → ch0 对应 AIN1。
- 原 `USB_CDC_PROTOCOL.md`（274 字节二进制帧）已过期，本仓库以源码 ASCII 输出为准，未收录。

---

## 7. 文档与参考

- `docs/交接文档_20Hz滤波固件.md` — 硬件/时序/改动清单/两种模式/验证/编译烧录/排错/2026-12-15 v2 更新
- `docs/诊断_20261215_滤波看不到数据.md` — 段缝尖刺根因定位与修正（含 CSV 与在线抓包证据）
- `docs/分析_20261215_1428_第二轮数据.md` — 第二轮数据逐段分析
- `hardware/README.md` — PVA103 说明书、采集板原理图、上位机教程、原厂固件基线说明
- 滤波核心 `lp20_filtfilt.c` 为原始提供版本，**未改动**；系数表与 SciPy `butter(4, 20, fs=2000, output='sos')` 一致

## 8. 说明

- 本仓库为科研项目工作仓库：包含 20 Hz 滤波固件子项目 + 采集板/PVA103 硬件资料与原厂固件基线；传感器工艺、自研 PCB（ChrisBox / Multi-Ferro-DAQ）等其它资料不在此仓库。
- 数据与代码仅供研究、学习交流使用。
