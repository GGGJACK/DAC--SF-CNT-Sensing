# hardware/ — 硬件资料与原厂固件基线

本目录收录 SF/CNT 骨传感采集链路用到的硬件资料，以及 **20 Hz 滤波改动之前的原厂固件**
（`firmware/GrainLossMonitor_filt20` 就是在这个基线上改的）。

## 文件清单

| 文件 | 说明 |
|---|---|
| `PVA103放大模块说明书(4).pdf` | PVA103 前置放大模块说明书（传感器 → 放大模块 → ADC 的模拟前端）。此前实测记录：增益由板上电位器调节（约 20×）、带宽约 0.3 Hz–30 kHz、输出饱和约 VCC−0.7 V、供电 5 V 左右；以说明书为准。 |
| `SCH_CMSIS-DAP+485+8路16位ADC+STM32F407VET6_2026-10-16.pdf` | **采集板原理图**（8 路 16-bit ADC + CMSIS-DAP 调试器 + RS485 + STM32F407VET6），2026-10-16 版。板丝印名称「8路通用±5V」，模块名 AD7606。 |
| `上位机软件使用教程.docx` | 原厂随板附带的 VOFA+ 上位机使用教程（安装、连接、FireWater 查看波形）。 |
| `original_firmware_8ch_AD7606/` | **原厂 8 通道采集固件基线**（未加 20 Hz 滤波），见下。 |

## original_firmware_8ch_AD7606/（原厂基线固件）

来源：原厂资料包 `8路ADC采样模块CMSIS-DAP（±5V版本）AD1606+STM32F407`，
目录层级 `STM32F407VET6+AD7606/STM32F407VET6+AD7606/` 已拍平。

```
original_firmware_8ch_AD7606/
├── Core/          Inc + Src：原厂应用源码（无 20 Hz 滤波，无 filt20_stream / lp20_filtfilt）
├── MDK-ARM/       GrainLossMonitor.uvprojx / .uvoptx / startup / RTE / DebugConfig
│   └── GrainLossMonitor/GrainLossMonitor.hex   原厂预编译固件（2026-09-08），用于对比/回退
├── LabVIEW/       原厂配套 VI（与 firmware 目录里的相同）
├── Tools/         usb_cdc_test.py（原厂 40 kHz 二进制帧测试脚本，已过期，仅存档）
├── GrainLossMonitor.ioc / .mxproject            CubeMX 工程文件
└── USB_CDC_PROTOCOL.md                          原厂旧二进制协议说明（已过期，仅存档）
```

**与原厂资料包相比只删了冗余/中间文件，没有改任何源码**：

- `Drivers/`（40 MB：STM32F4xx HAL + CMSIS + CMSIS-DSP 1.16.2）—— 与原厂包逐文件一致，
  且与 `firmware/GrainLossMonitor_filt20/Drivers/` **完全相同**（同一套 CubeMX 输出），
  因此不再重复入库。要让本目录工程独立编译：把 `firmware/GrainLossMonitor_filt20/Drivers/` 拷进本目录即可。
- `STM32F407VET6+AD7606.rar`（原厂压缩包，与本目录内容重复）。
- `vofa+_1.3.10_x64_installer.exe`（29 MB 第三方安装包，请到 https://www.vofa.plus 官网下载）。
- Keil 编译中间产物（`.o .d .map .htm .lnp ...`）与 `*.uvguix.* / *.log / *.cubemx-backup-*`。

**原厂固件 vs 本仓库滤波固件**

| | 原厂基线（本目录） | `firmware/GrainLossMonitor_filt20`（v2, 2026-12-15） |
|---|---|---|
| mode 1–10 | 有 | 保留不变 |
| mode 11 / 12（20 Hz 零相位 / 因果） | 无 | 有，且上板验证通过 |
| `AT+MODE` 上限 | 0–7（`mode < 8`） | 0x0C（12） |
| 优化 | O3 | -Os（MDK-Lite 32 KB 限制） |

> 原厂固件不要拿来采正式数据（没有 20 Hz 滤波、50 Hz 工频没压掉）；
> 只用于对比行为、或作为回退备用。
