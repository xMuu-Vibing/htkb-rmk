//! CH554 有线 USB 通道。
//!
//! nRF52832 没有 USB 外设，板上有一颗 CH554 用 115200 8N1 的 UART 把两者桥起来。
//! RMK 会把 `ConnectionType::Usb` 的报文投进 `USB_REPORT_CHANNEL`：[`Ch554WriterTask`]
//! 把它抽干、编成 CH554 要的帧后推进 [`TXQ`]，[`Ch554Link`] 再按 CH554 的节奏发出去。
//!
//! 链路由 CH554 主导：它大约每 1ms ping 一次，nRF52 **只能在收到 ping 时发一帧**，
//! 并且用停等 ARQ 重发到它的 ack 位确认收下为止。ping 的 bit2 还顺带告诉我们主机是否
//! 枚举过，[`LinkMonitor`] 据此决定要不要把有线这条路标成可用。
//!
//! 帧格式与状态机都在 `ch554-proto` 里（那边能在 host 上跑测试），这里只做硬件部分。

use ch554_proto::{
    BYTE_GAP_MS, LinkMonitor, LinkState, Notification, PING_TIMEOUT_MS, classify, consumer_payload,
    hid_frame, mouse_payload, report_id, system_payload,
};
use core::sync::atomic::{AtomicU32, Ordering};
use defmt::{Debug2Format, info, warn};
use embassy_nrf::uarte::Uarte;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use rmk::channel::USB_REPORT_CHANNEL;
use rmk::channel::channel::{Channel, TrySendError};
use rmk::core_traits::Runnable;
use rmk::hid::{HidError, HidWriterTrait, Report};
use rmk::state::set_usb_state;
use rmk::types::connection::UsbState;

/// 链路判定断开后，读超时用这么长（毫秒），避免每秒上千次空转。
const IDLE_GAP_MS: u64 = 50;

/// 帧缓冲大小。CH554 的接收缓冲是 64 字节，而它从帧头字节算出的长度**不做越界检查**，
/// 所以这个数必须和它一致（`ch554-proto` 里的两个上限也是照此定的）。
const FRAME_BUF: usize = 64;

/// 待发队列。
///
/// 深度给 16：一次成对事件（按下+松开）只占 2 格，16 格足够吸收快速打字的突发；
/// 超过 16 格说明链路已经卡了 20ms 以上，那属于异常路径。
static TXQ: Channel<rmk::RawMutex, Ch554Frame, 16> = Channel::new();

// ★临时诊断★：每秒打一次统计，用来定位「重复/卡键」到底出在哪一段。查清后删掉。
static STATS_FROM_RMK: AtomicU32 = AtomicU32::new(0);
static STATS_WRITTEN: AtomicU32 = AtomicU32::new(0);
static STATS_DROPPED: AtomicU32 = AtomicU32::new(0);

/// 一帧已经编好、等着按 ping 的节奏发出去的字节。
struct Ch554Frame {
    buf: [u8; FRAME_BUF],
    len: usize,
}

/// 把 RMK 的报文编成 CH554 的帧。
pub(crate) struct Ch554Writer;

impl Ch554Writer {
    pub(crate) fn new() -> Self {
        Self
    }

    /// 编码一帧。该通道没有对应集合时返回 `None`。
    fn frame(report: &Report) -> Option<Ch554Frame> {
        let mut out = Ch554Frame {
            buf: [0; FRAME_BUF],
            len: 0,
        };

        out.len = match report {
            // CH554 的接口 0 是不带 report id 的 boot 键盘，它的上传口对长度卡死 8 字节，
            // 所以只取 modifier + reserved + 6 个 keycode —— `leds` 是 output 字段，不属于
            // 输入报文（RMK 的 usb/mod.rs 同样是这 8 个字节）。
            Report::KeyboardReport(r) => {
                let mut payload = [0u8; 8];
                payload[0] = r.modifier;
                payload[1] = r.reserved;
                payload[2..].copy_from_slice(&r.keycodes);
                hid_frame(report_id::KEYBOARD, &payload, &mut out.buf)?
            }
            // CH554 的鼠标集合是 4 个 8 位相对轴（含横向滚轮），16 位增量会被夹到 ±127。
            Report::MouseReport(r) => {
                let payload = mouse_payload(r.buttons, r.x, r.y, r.wheel, r.pan);
                hid_frame(report_id::MOUSE, &payload, &mut out.buf)?
            }
            // CH554 的 system / consumer 都是 16 位数组，所以两个 id 都要展宽。
            Report::SystemControlReport(r) => {
                hid_frame(report_id::SYSTEM, &system_payload(r.usage_id), &mut out.buf)?
            }
            Report::MediaKeyboardReport(r) => hid_frame(
                report_id::CONSUMER,
                &consumer_payload(r.usage_id),
                &mut out.buf,
            )?,
        };

        Some(out)
    }
}

impl HidWriterTrait for Ch554Writer {
    type ReportType = Report;

    async fn write_report(&mut self, report: &Self::ReportType) -> Result<usize, HidError> {
        let Some(frame) = Self::frame(report) else {
            return Err(HidError::ReportSerializeError);
        };
        let len = frame.len;
        STATS_FROM_RMK.fetch_add(1, Ordering::Relaxed);
        // 不能阻塞上游：上游是键盘任务，它一停就是整把键盘不出字，比丢一帧严重得多。
        // 但也不能丢**最新**的一帧 —— 键盘报文是状态快照，丢掉「松开」会让主机永远停在
        // 按下状态（卡键 + 自动重复），这正是之前打字快就重复输入的原因。
        // 所以满了丢最旧的一帧，让最新状态一定进得去。
        if let Err(TrySendError::Full(returned)) = TXQ.try_send(frame) {
            let _ = TXQ.try_receive();
            STATS_DROPPED.fetch_add(1, Ordering::Relaxed);
            let _ = TXQ.try_send(returned);
        }
        Ok(len)
    }
}

/// 抽干 `USB_REPORT_CHANNEL` 的后台任务。
pub(crate) struct Ch554WriterTask {
    writer: Ch554Writer,
}

impl Ch554WriterTask {
    pub(crate) fn new() -> Self {
        Self {
            writer: Ch554Writer::new(),
        }
    }
}

impl Runnable for Ch554WriterTask {
    async fn run(&mut self) -> ! {
        loop {
            let report = USB_REPORT_CHANNEL.receive().await;
            let _ = self.writer.write_report(&report).await;
        }
    }
}

/// 持有到 CH554 的 UART，并把 ping 驱动的收发状态机跑起来。
pub(crate) struct Ch554Link {
    uart: Uarte<'static, embassy_nrf::mode::Async>,
    /// 逐字节读：`read()` 自带 DMA 重置，被超时取消时有 drop guard 收尾，可以反复调用。
    rx_byte: [u8; 1],
    monitor: LinkMonitor,
    /// 已发给 CH554、等着它 ack 的那一帧。没被 ack 就在下一个 ping 上重发。
    in_flight: Option<Ch554Frame>,
    /// 正在收的配置帧正文（不含帧头 0x80，含末尾校验和）与已收长度。
    config: [u8; CFG_FRAME_BUF],
    config_total: usize,
    config_len: usize,
    /// 正文比缓冲还长的帧（协议允许）只丢不存。
    config_skip: usize,
    /// 上一次收到 ping 的时刻，看门狗用。
    last_ping: Instant,
    /// 已经上报给 RMK 的链路状态，只在变化时写一次。
    announced: LinkState,
    /// ★临时诊断★ 上次打统计的时刻。
    last_stats: Instant,
}

impl Ch554Link {
    pub(crate) fn new(uart: Uarte<'static, embassy_nrf::mode::Async>) -> Self {
        Self {
            uart,
            rx_byte: [0],
            monitor: LinkMonitor::new(),
            in_flight: None,
            config: [0; CFG_FRAME_BUF],
            config_total: 0,
            config_len: 0,
            config_skip: 0,
            last_ping: Instant::now(),
            announced: LinkState::Disabled,
            last_stats: Instant::now(),
        }
    }

    /// 把链路状态翻给 RMK。`UsbState` 决定 `decide_active()` 选哪条通道，
    /// 而 RMK 的默认偏好是蓝牙，所以这里报 Configured 也只是「有线可用」而已。
    fn report_state(&mut self, state: LinkState) {
        if state == self.announced {
            return;
        }
        self.announced = state;
        info!("CH554 link: {:?}", Debug2Format(&state));
        set_usb_state(match state {
            LinkState::Configured => UsbState::Configured,
            LinkState::Suspended => UsbState::Suspended,
            LinkState::Disabled => UsbState::Disabled,
        });
    }

    /// ★临时诊断★ 每秒把统计打出来。
    fn log_stats(&mut self) {
        if self.last_stats.elapsed() < Duration::from_secs(1) {
            return;
        }
        self.last_stats = Instant::now();
        let from_rmk = STATS_FROM_RMK.swap(0, Ordering::Relaxed);
        let written = STATS_WRITTEN.swap(0, Ordering::Relaxed);
        let dropped = STATS_DROPPED.swap(0, Ordering::Relaxed);
        if from_rmk | written | dropped != 0 {
            info!(
                "CH554 1s: from_rmk={} uart_writes={} dropped={}",
                from_rmk, written, dropped
            );
        }
    }

    /// 静默超过 `PING_TIMEOUT_MS` 就判定链路没了：线拔了，CH554 跟着掉电。
    fn check_watchdog(&mut self) {
        if self.last_ping.elapsed() >= Duration::from_millis(PING_TIMEOUT_MS) {
            self.in_flight = None;
            self.config_total = 0;
            self.config_len = 0;
            self.config_skip = 0;
            let state = self.monitor.on_timeout();
            self.report_state(state);
        }
    }

    /// 一帧配置正文收完：校验、去掉 CH554 通道自己的两字节头，投给 host 服务。
    ///
    /// 正文 = 主机报文 + 校验和；校验和按 CH554 的算法覆盖「帧头 + 数据」
    /// （`usb/uart.c:234-241` 的 `checksum(send_buff, len + 1)`，其中 `send_buff[0] = 0x80 + len`）。
    /// 正文前两字节是 CH554 通道的头（cmd、payload 长度，来自 `usb/main.c:157` 的
    /// `Ep3Buffer[1..2]`），协议字节流从第三个字节开始。
    fn finish_config_frame(&mut self) {
        let total = self.config_len;
        if total < 3 {
            return;
        }
        let data_len = total - 1;
        let expected = self.config[..data_len]
            .iter()
            .fold(0x80u8.wrapping_add(data_len as u8), |sum, byte| sum.wrapping_add(*byte));
        if self.config[data_len] != expected {
            warn!("CH554 config frame checksum mismatch");
            return;
        }
        let payload = &self.config[2..data_len];
        let mut frame = CfgFrame {
            buf: [0; CFG_FRAME_BUF],
            len: payload.len(),
        };
        frame.buf[..payload.len()].copy_from_slice(payload);
        if CFG_RX.try_send(frame).is_err() {
            warn!("CH554 config rx queue full, dropped");
        }
    }

    /// 收到一个 ping：翻状态，然后按停等 ARQ 发一帧。
    async fn on_ping(&mut self, ping: ch554_proto::Ping) {
        self.last_ping = Instant::now();
        let state = self.monitor.on_ping(ping);
        self.report_state(state);

        if ping.ack {
            self.in_flight = None;
        }
        if self.in_flight.is_none() {
            self.in_flight = TXQ.try_receive().ok();
        }
        if self.in_flight.is_some() {
            STATS_WRITTEN.fetch_add(1, Ordering::Relaxed);
        }
        if let Some(frame) = &self.in_flight
            && let Err(e) = self.uart.write(&frame.buf[..frame.len]).await
        {
            warn!("CH554 tx error: {}", e);
            self.in_flight = None;
        }
    }
}

impl Runnable for Ch554Link {
    async fn run(&mut self) -> ! {
        // 开机先从「无线」起步：上一次运行留下的 Usb 状态会把输入吃进一条还没验证的
        // 通道里，等第一个 ping 到了再翻上去。
        set_usb_state(UsbState::Disabled);

        loop {
            // 链路已判定断开时用长超时：此时不可能有帧（多字节帧只可能来自枚举过的主机），
            // 而每秒上千次 DMA 重启纯属空转、白耗电。注意 `read` 一旦收到字节就立刻返回，
            // 所以这个超时只影响「什么都没有时睡多久」，不影响收报文的及时性。
            let gap = if self.announced == LinkState::Disabled {
                Duration::from_millis(IDLE_GAP_MS)
            } else {
                Duration::from_millis(BYTE_GAP_MS)
            };
            match with_timeout(gap, self.uart.read(&mut self.rx_byte)).await {
                Ok(Ok(())) => {
                    // 整 1ms 没有新字节就算一帧结束，所以进到这里就是把当前帧读完了。
                    // 正在收配置帧正文：攒齐再交给 host 服务
                    if self.config_total > 0 {
                        self.config[self.config_len] = self.rx_byte[0];
                        self.config_len += 1;
                        if self.config_len >= self.config_total {
                            self.finish_config_frame();
                            self.config_total = 0;
                        }
                        continue;
                    }
                    // 太长、装不下的帧只丢不存，但字节还是要吃掉
                    if self.config_skip > 0 {
                        self.config_skip -= 1;
                        continue;
                    }

                    match classify(self.rx_byte[0]) {
                        Notification::Ping(ping) => self.on_ping(ping).await,
                        // 主机要求点亮的指示灯。本工程没配 `[light]`，没有处理器接它，
                        // 所以只把字节消费掉。
                        Notification::Led(_) => {}
                        // 主机来的配置帧。`len` 是整帧长度（含帧头与校验和），正文是 len-1；
                        // 协议允许它长过 64（CH554 会转发最多 63 字节的主机报文），装不下的丢掉。
                        Notification::ConfigFrame(len) => {
                            let body = len - 1;
                            if body <= CFG_FRAME_BUF {
                                self.config_total = body;
                                self.config_len = 0;
                            } else {
                                self.config_skip = body;
                            }
                        }
                        Notification::Unknown => {}
                    }
                }
                // 拔线时 CH554 掉电，RX 会被拉成持续低电平；噪声则会让 UARTE 报帧错误。
                // 退一步再试，顺便给看门狗一次机会。
                Ok(Err(e)) => {
                    warn!("CH554 rx error: {}", e);
                    Timer::after_millis(10).await;
                    self.check_watchdog();
                }
                // 这一毫秒没有新字节。既是帧边界，也是看门狗的心跳。
                Err(_) => {
                    self.log_stats();
                    self.check_watchdog();
                }
            }
        }
    }
}

// MARK: - host 配置通道（有线改键/读状态）

// CH554 把主机写进 EP3 的报文原样转到 UART 上，帧形状是 `[0x80+len][正文…][校验和]`；
// 反向同理：本端发出的 `[0x80+n][数据…][sum]` 会被 `ResponseConfigurePacket`
// （`usb/main.c:114-125`）塞进 64 字节的 EP3 IN 报告（首字节 0x3F）回给主机。
//
// RMK 的 host 服务是与传输无关的（`run_session<R: Read, T: Write>`），所以这里把上面那种帧
// 做成一对字节流交给它，插着线就能改键/读状态 —— 不必像蓝牙那样要求键盘先切到空闲通道。

/// 配置帧正文缓冲。CH554 侧 `recv_buff` 就是 64 字节，超过它的帧只丢不存。
const CFG_FRAME_BUF: usize = 64;

/// 一帧能带的数据上限。`0x80+n` 要求 n ≤ 0x7F，而 CH554 按 `len` 反推偏移写零
/// （`usb/main.c:122`），要给 64 字节的 EP3 留出首字节 0x3F 与结尾，取 62。
const CFG_TX_CHUNK: usize = 62;

/// 一帧配置正文（已去掉 CH554 的帧头与校验和）。
struct CfgFrame {
    buf: [u8; CFG_FRAME_BUF],
    len: usize,
}

/// 主机 → 键盘的配置正文。链路任务往里投，host 服务从另一端读。
static CFG_RX: Channel<rmk::RawMutex, CfgFrame, 4> = Channel::new();

#[derive(Debug)]
pub(crate) struct HostIoError;

impl core::fmt::Display for HostIoError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("ch554 host channel closed")
    }
}

impl core::error::Error for HostIoError {}

impl embedded_io_async::Error for HostIoError {
    fn kind(&self) -> embedded_io_async::ErrorKind {
        embedded_io_async::ErrorKind::Other
    }
}

/// host 服务读的一端。
pub(crate) struct HostRx {
    current: Option<CfgFrame>,
    offset: usize,
}

impl HostRx {
    fn new() -> Self {
        Self {
            current: None,
            offset: 0,
        }
    }
}

impl embedded_io_async::ErrorType for HostRx {
    type Error = HostIoError;
}

/// 现在能不能持有有线 host 会话。
///
/// **必须同一时刻只有一条会话**：RMK 的 host 服务（Vial/Rynk）并没有被设计成让两个
/// `run_session` 并发跑在同一个实例上。实测代价很重 —— 蓝牙侧那条会话在 SMP 配对
/// （`ble_server.rs` 里 report 特征带 `permissions(encrypted)`，macOS 必须配对才能读完
/// 服务发现）时会**卡死超过 10 秒**，然后看门狗把芯片复位：表现就是 macOS 配对一直转圈。
/// 去掉这个桥之后配对立刻正常，所以闸门是必须的，不是优化。
///
/// 判据取两头：CH554 报了「主机已枚举」（有线通道真的存在），且蓝牙**没连着**
/// （连着说明 BLE 那条会话正握着服务）。没插线 / 蓝牙已连时，有线这条根本不建会话。
fn wired_channel_available() -> bool {
    let status = rmk::state::current_connection_status();
    let usb_ready = matches!(
        status.usb,
        UsbState::Configured | UsbState::Suspended
    );
    let ble_busy = status.selected_profile().state == rmk::types::ble::BleState::Connected;
    usb_ready && !ble_busy
}

impl embedded_io_async::Read for HostRx {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        if self.current.as_ref().is_none_or(|f| self.offset >= f.len) {
            // 闸门一关就报错退出，让 `run_session` 结束、把服务让给蓝牙那条会话。
            loop {
                if !wired_channel_available() {
                    return Err(HostIoError);
                }
                if let Ok(frame) =
                    with_timeout(Duration::from_millis(200), CFG_RX.receive()).await
                {
                    self.current = Some(frame);
                    self.offset = 0;
                    break;
                }
            }
        }
        let frame = self.current.as_ref().expect("刚填过");
        let n = core::cmp::min(buf.len(), frame.len - self.offset);
        buf[..n].copy_from_slice(&frame.buf[self.offset..self.offset + n]);
        self.offset += n;
        Ok(n)
    }
}

/// host 服务写的一端：把字节流切成 ≤62 的片，按 CH554 的帧格式推进待发队列。
///
/// 和 HID 报文共用同一个 ping 驱动的队列，所以同样享受停等 ARQ 的重发 —— 配置报文比键盘
/// 报文更不能丢。
pub(crate) struct HostTx;

impl embedded_io_async::ErrorType for HostTx {
    type Error = HostIoError;
}

impl embedded_io_async::Write for HostTx {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        if !wired_channel_available() {
            return Err(HostIoError);
        }
        for chunk in buf.chunks(CFG_TX_CHUNK) {
            let mut frame = Ch554Frame {
                buf: [0; FRAME_BUF],
                len: 0,
            };
            frame.buf[0] = 0x80 + chunk.len() as u8;
            frame.buf[1..1 + chunk.len()].copy_from_slice(chunk);
            let sum = frame.buf[..1 + chunk.len()]
                .iter()
                .fold(0u8, |sum, byte| sum.wrapping_add(*byte));
            frame.buf[1 + chunk.len()] = sum;
            frame.len = chunk.len() + 2;
            TXQ.send(frame).await;
        }
        Ok(buf.len())
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        // 没有用户态缓冲：`write` 已经把整帧交给队列了
        Ok(())
    }
}

/// 把 CH554 的配置帧接到 RMK 的 host 服务上。
///
/// 由 `add_host_transport!` 在 main 里构造（那时 `host_service` 与 keymap 都在作用域内）。
pub(crate) struct Ch554HostBridge<'a> {
    service: &'a rmk::host::HostService<'a>,
}

impl<'a> Ch554HostBridge<'a> {
    pub(crate) fn new(service: &'a rmk::host::HostService<'a>) -> Self {
        Self { service }
    }
}

impl Runnable for Ch554HostBridge<'_> {
    async fn run(&mut self) -> ! {
        loop {
            // ⚠️ 闸门关着时必须**在这里等**，不能直接开会话：闸门一关，`HostRx::read`
            // 会立刻返回错误、`run_session` 随即返回，`loop` 就变成了不带任何 await 的
            // 空转 —— 会把整个执行器占满（实测：LED 的倒计时被饿死所以灯常亮，
            // 连 CH554 链路任务都跑不动、ping 超时把 usb 标成 Disabled，形成自锁）。
            while !wired_channel_available() {
                Timer::after_millis(200).await;
            }
            let (mut rx, mut tx) = (HostRx::new(), HostTx);
            // 会话结束（对端关掉通道 / 线拔了 / 闸门被关上）后退让一下再重试
            self.service.run(&mut rx, &mut tx).await;
            Timer::after_millis(200).await;
        }
    }
}
