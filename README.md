# htkb-rmk

HTKB HHKB-BLE (`rev_g`) 的 [RMK](https://github.com/HaoboGu/rmk) 固件，仅适用于 nRF52832 + CH554 硬件。

## 特性

- 蓝牙 3 通道 + CH554 有线双模
- 4 层键位，支持 HTKB Studio 在线改键
- 右下角默认 Tap-Hold 方向键（短按方向，长按原修饰键 / Fn）
- 电量上报与 RGB 状态灯

## 快捷键

| 组合键 | 说明 |
| --- | --- |
| `LShift + RShift + 1 / 2 / 3` | 切换蓝牙通道 1–3 |
| 长按 `LShift + RShift + 1 / 2 / 3`（5s） | 清除当前通道配对并重新广播 |
| `LShift + RShift + 4` | 切换蓝牙 / 有线输出 |

## 刷写

- 从 [Releases](../../releases) 下载 `.hex`，通过 HTKB Studio 经 USB（SWD）刷入。
- 键位配置与配对信息位于 `0x60000–0x67FFF`，后续升级保留该区间即可免重配。
- 首次从原厂固件切换前建议先备份全片 Flash 与 UICR；刷完后若系统蓝牙里还有旧记录，先忽略再重新配对。

## 编译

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

## License

MIT OR Apache-2.0
