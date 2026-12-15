# HTKB RMK Firmware (`htkb-rmk`)

基于 [RMK](https://github.com/HaoboGu/rmk) 的 **HTKB HHKB-BLE (`rev_g`)** 客制化键盘固件，支持 BLE 3 通道、CH554 有线模式、5ms 去抖、4 层动态改键（rynk 协议）以及右下角 Tap-Hold 方向键。

> **硬件适用范围**：仅适配 **HTKB HHKB-BLE `rev_g`（nRF52832 QFAA 512KB/64KB + CH554 桥接芯片）**。请勿刷入其他主控或未知批次硬件。

## 主要特性

- **蓝牙 3 通道 + 有线双模**：蓝牙广播名 `HTKB-RMK_1` / `HTKB-RMK_2` / `HTKB-RMK_3`，支持通过板载 CH554 串口桥接切换有线 HID。
- **4 层键位 + 在线改键**：Layer 0（基础）与 Layer 1（Fn）内置默认布局，Layer 2 / 3 留空，配合 **HTKB Studio** 可通过蓝牙实时修改键位与 Tap-Hold 时序。
- **HTKB 默认右下角 Tap-Hold 方向键（`hold_timeout = 100ms`）**：
  - `R⇧` (`3,13`)：轻点 `↑` / 长按 `RShift`
  - `Fn` (`3,12`)：轻点 `→` / 长按切 `Layer 1`
  - `R⌘` (`4,10`)：轻点 `←` / 长按 `RGui`
  - `R⌥` (`4,11`)：轻点 `↓` / 长按 `RAlt`
- **硬件适配细节**：低电平有效 5×14 矩阵、5ms 去抖、锂电三段式电压电量曲线（`P0.02` 22k/122k 分压）、RGB 状态灯（`P0.24/23/22`）。

## 常用快捷键

| 组合键 | 功能 |
| --- | --- |
| `LShift + RShift + 1 / 2 / 3` | 切换到蓝牙通道 1 / 2 / 3 |
| 长按 `LShift + RShift + 1 / 2 / 3`（5 秒） | 清除当前蓝牙通道配对并重新广播 |
| `LShift + RShift + 4` | 切换首选传输（蓝牙 ↔ 有线 USB） |

## 刷入与注意事项

- 推荐使用 **HTKB Studio** 的内置 SWD 刷写功能直接刷入 Release 页面下载的 `htkb-rmk-v*.hex`。
- **存储区保护**：RMK 持久化配置与蓝牙配对信息位于 `0x60000–0x67FFF`，同版本/后续 RMK 升级保留该区域即可免重配。
- **首次从原厂固件切换**：刷入 RMK 会替换原厂 Bootloader（此后不再支持原厂 BLE DFU，恢复原厂需通过板载 CH554 SWD）。建议首次刷机前务必备份原厂全片 Flash 与 UICR；刷入后若之前配对过原厂蓝牙，请在系统蓝牙设置中先忽略旧设备再重新配对。

## 本地编译

### Linux（推荐，与 CI 一致）

```bash
sudo apt-get install -y gcc-arm-none-eabi binutils-arm-none-eabi
rustup target add thumbv7em-none-eabihf
cargo install flip-link

CC_thumbv7em_none_eabihf=arm-none-eabi-gcc \
AR_thumbv7em_none_eabihf=arm-none-eabi-ar \
cargo build --release --locked

arm-none-eabi-objcopy -O ihex \
  target/thumbv7em-none-eabihf/release/htkb-hhkb-ble \
  htkb-rmk.hex
```

### CI 自动发布

- 推送 `v*` 标签（例如 `git tag v0.3.0 && git push origin v0.3.0`）时，GitHub Actions 自动编译并创建 GitHub Release，附带 `.hex` / `.bin` / `SHA256SUMS.txt`。
- 也可在 Actions 页面通过 `workflow_dispatch` 手动触发构建并下载 Workflow Artifact。

## 开源协议

MIT OR Apache-2.0（与上游 RMK 保持一致）。
