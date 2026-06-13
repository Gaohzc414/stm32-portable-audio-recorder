# STM32 Portable Audio Recorder

基于 STM32F103ZET6 的便携式录音设备。项目使用 MAX9814 麦克风模块采集模拟音频，通过 TIM3 触发 ADC1 定时采样，DMA 循环搬运采样数据，并使用 SDIO + FatFs 将音频流式写入 SD 卡，最终生成可在电脑直接播放的 WAV 文件。

## Features

- UART 命令行交互，支持录音模式、录音时长、文件名前缀配置
- 语音模式：8 kHz / 16-bit / mono
- 音乐模式：48 kHz / 16-bit / mono
- TIM3 TRGO 触发 ADC1，实现稳定采样节拍
- ADC + DMA circular buffer，使用 half/full callback 处理连续采样
- FatFs 文件系统，支持 SD 卡挂载、文件创建、分段写入、文件关闭
- 自动生成 WAV 文件头，录音完成后回写真实数据长度
- 自动递增文件名，避免同名前缀覆盖已有录音
- 轻量级实时音频预处理，支持 DC 去偏、软噪声门、PCM 限幅和串口可调参数
- 串口输出 SD 卡状态、录音进度、DMA half/full 计数和 overrun 统计

## Hardware

| Module | Connection |
| --- | --- |
| MCU | STM32F103ZET6 development board |
| Microphone | MAX9814 analog microphone module |
| Audio ADC input | PA2 / ADC1_IN2 |
| SD card | On-board SDIO slot |
| Debug UART | USART1, 115200 8N1 |

MAX9814 basic wiring:

| MAX9814 pin | STM32 side |
| --- | --- |
| VDD | 3.3V |
| GND | GND |
| OUT | PA2 / ADC1_IN2 |
| GAIN | Optional, according to module default or gain selection |
| A/R | Optional, according to module default attack/release setting |

## Software Architecture

```mermaid
flowchart LR
    UART["UART command line"] --> CFG["Audio config"]
    TIM3["TIM3 TRGO"] --> ADC["ADC1 sampling"]
    ADC --> DMA["DMA circular buffer"]
    DMA --> BUF["Half/full buffer callback"]
    BUF --> DSP["DC removal + soft noise gate"]
    DSP --> WAV["PCM conversion + WAV block writer"]
    WAV --> FATFS["FatFs"]
    FATFS --> SD["SD card WAV file"]
```

## UART Commands

Enable newline when sending commands from the serial tool.

| Command | Description |
| --- | --- |
| `help` | Show command menu |
| `cfg` | Print current audio config |
| `voice` | Set voice mode, 8 kHz |
| `music` | Set music mode, 48 kHz |
| `dur 10` | Set recording duration to 10 seconds |
| `name SONG` | Set filename prefix, max 5 chars |
| `dsp on` | Enable real-time soft noise gate processing |
| `dsp off` | Bypass noise gate for baseline comparison |
| `gate 18` | Set current mode noise gate threshold, 0..255 ADC counts |
| `adc` | Monitor ADC DMA statistics |
| `test` | Test SD card append write |
| `r` | Start recording with current config |

Example:

```text
music
dur 10
name SONG
dsp on
gate 4
r
```

The generated file will use an auto-incrementing name such as `SONG000.WAV`, `SONG001.WAV`, etc.

## Build And Run

1. Open `portable_audio_recorder.ioc` with STM32CubeMX to check pin/peripheral configuration.
2. Open `MDK-ARM/portable_audio_recorder.uvprojx` with Keil MDK.
3. Enable `Use MicroLIB` if `printf` retargeting is used.
4. Build and download the firmware.
5. Open USART1 at `115200 8N1`.
6. Insert SD card, send `test` first, then use `voice` or `music` and `r` to record.

## Notes

- The project is designed for educational and resume demonstration use.
- MAX9814 is an analog microphone module. Background noise depends on gain, wiring, power supply quality, and physical environment.
- Current implementation records mono PCM WAV files and includes a lightweight integer audio preprocessing chain. Advanced features such as AGC tuning, high-pass/notch filtering, spectral analysis, and playback are left as future work.
