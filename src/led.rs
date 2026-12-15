//! 状态指示灯（那颗 RGB）。
//!
//! 对齐原厂 hhkb-ble-v4 的配色与开关机效果（`common/user_evt.c` + `driver/simple_rgb/led_rgb.c`）：
//!
//! - 空闲白色 / 蓝牙已连青色 / 有线已连蓝色，优先级「有线 > 蓝牙」
//!   （原厂是「有线 > 充电 > 蓝牙」，但本板拿不到充电信号，那个分支在原厂固件里也是死代码）
//! - 开机显示当前状态色；蓝牙广播超时（等价于关机）时先全亮一下再灭
//! - **只在状态变化时点亮**，亮 `AUTOOFF_SECS` 秒后自己熄灭
//!
//! 最后一条是刻意与原厂不同的一处：原厂是「5 秒无操作熄灭、一有按键就恢复」
//! （`LED_AUTOOFF_TIME = 5` + `power_save_reset()`），用起来灯会跟着打字一起闪，
//! 更像活动指示而不是状态指示。这里按要求改成只认状态变化 —— 所以**不订阅按键活动**。
//!
//! ⚠️ 两块灯的极性**相反**：RGB（P0.22/23/24）**低电平点亮** —— v4 没定义 `LED_RGB_CC`，
//! 所以 `led_rgb.c:133` 走 `active_high = false`；而 Caps 灯（P0.19）**高电平点亮**
//! （v4 定义了 `LED_POSITIVE`，`keyboard_config.h:9`）。Caps 灯交给 RMK 的 `[light]` 配置，
//! 这里只管 RGB。
//!
//! 充电状态做不了：本板既没有 nRF52 侧的充电 GPIO，CH554 侧也没定义 `PIN_CHARGING`
//! （`usb/uart.c:133`），所以原厂的橙色（充电中）与绿色（充满）在本板上永远不会出现。

use defmt::info;
use embassy_nrf::Peri;
use embassy_nrf::gpio::Level;
use embassy_nrf::peripherals::{P0_22, P0_23, P0_24, PWM0};
use embassy_nrf::pwm::{DutyCycle, SimpleConfig, SimplePwm};
use embassy_time::Timer;
use rmk::core_traits::Runnable;
use rmk::embassy_futures::select::{Either, select};
use rmk::event::{ConnectionStatusChangeEvent, EventSubscriber, SubscribableEvent};
use rmk::state::current_connection_status;
use rmk::types::ble::BleState;
use rmk::types::connection::{ConnectionStatus, UsbState};

/// PWM 周期。原厂是 7 位（`PWM_BITS = 7`），这里取整到 1000 便于按百分比换算。
const PWM_MAX: u16 = 1000;

/// 原厂配色（`user_evt.c:29-36`），0xRRGGBB。
const COLOR_IDLE: u32 = 0xFFFFFF;
const COLOR_BLE: u32 = 0x66FFFF;
const COLOR_USB: u32 = 0x0099FF;
/// 原厂写的是 0xFF00FF，但睡眠指示走的是 `keyboard_led_rgb_direct`，而那个函数只看每个字节的
/// 最高位（`led_rgb.c:190-192`），所以「紫红」实际就是三元全亮。
const COLOR_SLEEP: u32 = 0xFFFFFF;

/// 状态变化后保持点亮的时长（秒）。取值照原厂的 `LED_AUTOOFF_TIME`（`config.h:70`），
/// 但重置条件不同：这里只有状态变化会重新计时，按键不会。
const AUTOOFF_SECS: u8 = 5;

/// 关机指示（全亮）的时长，原厂是 `nrf_delay_ms(20)`（`user_evt.c:79`）。
const SLEEP_FLASH_MS: u64 = 20;

pub(crate) struct StatusLed {
    pwm: SimplePwm<'static>,
    color: u32,
    /// 自动熄灭倒计时（秒）；0 表示已经灭了。
    idle: u8,
    /// 最近一次的连接状态快照。
    status: ConnectionStatus,
    /// 是否见过「广播中 / 已连接 / 有线已就绪」。开机时 `BleState` 一开始就是 `Inactive`，
    /// 不区分的话会把开机误判成关机。
    seen_active: bool,
    /// 关机指示已经做完，灯处于熄灭状态，等按键唤醒。
    dark: bool,
}

impl StatusLed {
    pub(crate) fn new(
        pwm: Peri<'static, PWM0>,
        r: Peri<'static, P0_24>,
        g: Peri<'static, P0_23>,
        b: Peri<'static, P0_22>,
    ) -> Self {
        let mut config = SimpleConfig::default();
        config.max_duty = PWM_MAX;
        // RGB 是低电平点亮，所以「空闲电平」必须是高，否则 PWM 一停灯就全亮了。
        config.ch0_idle_level = Level::High;
        config.ch1_idle_level = Level::High;
        config.ch2_idle_level = Level::High;

        let mut led = Self {
            pwm: SimplePwm::new_3ch(pwm, r, g, b, config),
            color: COLOR_IDLE,
            idle: AUTOOFF_SECS,
            status: current_connection_status(),
            seen_active: false,
            dark: false,
        };
        led.pwm.enable();
        led
    }

    /// 按连接状态选颜色（对应原厂 `led_status_change`）。有线优先于蓝牙，是因为
    /// 插着线时原厂也这么判定，而充电那一档在本板不可达。
    fn color_for(status: &ConnectionStatus) -> u32 {
        if Self::usb_ready(status) {
            COLOR_USB
        } else if status.selected_profile().state == BleState::Connected {
            COLOR_BLE
        } else {
            COLOR_IDLE
        }
    }

    /// RMK 把「已配置」和「已挂起」都算有线可用：挂起时 CH554 一收到报文就会去唤醒主机。
    fn usb_ready(status: &ConnectionStatus) -> bool {
        matches!(status.usb, UsbState::Configured | UsbState::Suspended)
    }

    /// 写一帧 PWM。`DutyCycle::normal(d)` 在 `idle_level = High` 下是「低电平占 d/1000」，
    /// 而低电平点亮，所以 d 就是亮度。
    fn set_color(&mut self, color: u32) {
        self.color = color;
        let duty = |shift: u32| {
            let value = (color >> shift) & 0xFF;
            DutyCycle::normal((value * u32::from(PWM_MAX) / 255) as u16)
        };
        self.pwm
            .set_all_duties([duty(16), duty(8), duty(0), DutyCycle::normal(0)]);
    }

    /// 蓝牙既没在广播也没连上，有线也不在 ⇒ 就是原厂那个「准备休眠」。
    fn sleeping(status: &ConnectionStatus) -> bool {
        !Self::usb_ready(status)
            && !matches!(
                status.selected_profile().state,
                BleState::Advertising | BleState::Connected
            )
    }

    async fn on_status(&mut self, status: ConnectionStatus) {
        if !Self::sleeping(&status) {
            self.seen_active = true;
        }
        self.status = status;

        if Self::sleeping(&self.status) {
            // `self.dark` 是去重闸门：同一次睡眠会收到**很多个**状态事件（实测那段时间
            // 这条日志被重复打了 5 万多行），没有它就会把「关机指示」反复播一遍，把 RTT 刷满。
            if self.seen_active && !self.dark {
                // 关机指示：全亮 SLEEP_FLASH_MS 后熄灭（原厂先全亮再 deinit）。
                info!("LED: sleep indication");
                self.dark = true;
                self.set_color(COLOR_SLEEP);
                Timer::after_millis(SLEEP_FLASH_MS).await;
                self.pwm.disable();
            }
            return;
        }

        // 醒着：只有渲染出来的颜色真的变了才重新点亮并重置 5 秒计时。否则那些不影响
        // 配色的状态变化（`preferred`、`bonded`）会把自动熄灭无限延长，灯就一直亮着。
        let color = Self::color_for(&self.status);
        if self.dark || color != self.color {
            self.dark = false;
            self.pwm.enable();
            self.set_color(color);
            self.idle = AUTOOFF_SECS;
        }
    }
}

impl Runnable for StatusLed {
    async fn run(&mut self) -> ! {
        // 开机就把当前状态色显示出来（原厂在 `KBD_STATE_INITED` 做同一件事）。
        let boot_color = Self::color_for(&self.status);
        self.set_color(boot_color);
        info!("LED: on, color=0x{:06X}", boot_color);

        let mut status_sub = ConnectionStatusChangeEvent::subscriber();

        loop {
            match select(status_sub.next_event(), Timer::after_secs(1)).await {
                // 事件是 `ConnectionStatusChangeEvent(pub ConnectionStatus)` 的 newtype。
                Either::First(event) => self.on_status(event.0).await,
                Either::Second(()) => {
                    if !self.dark && self.idle > 0 {
                        self.idle -= 1;
                        if self.idle == 0 {
                            self.pwm.disable();
                        }
                    }
                }
            }
        }
    }
}
