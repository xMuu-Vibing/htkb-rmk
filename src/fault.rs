//! 崩溃现场：HardFault 处理 + 复位原因记录。
//!
//! 为什么需要这个文件：`panic-probe` 只兜 panic，**硬件异常没人管**。没有 `#[exception] HardFault`
//! 时 HardFault 会直接升级成 LOCKUP，CPU 停在那儿等看门狗复位，RTT 上一个字都不留。实测
//! `RESETREAS = 0x0E`（DOG | SREQ | LOCKUP）就是这条路径，现场全丢了、查不出是谁踩的。
//!
//! 栈是重点怀疑对象：工程开了 flip-link（`hhkb-fw/.cargo/config.toml`），它把 RAM 布局翻成
//! 「栈在底部、`.data`/`.bss` 在顶部」，于是初始 SP = 0x20005A60，栈最多长 0x5A60 ≈ 22.6KB，
//! 而且**栈溢出不会静默破坏变量，而是直接踩出 RAM 下界**（< 0x20000000 → BusFault → HardFault）。
//! 所以这里把 MSP 一起打出来：它掉到 0x20000000 附近就基本可以断定是栈用穿了。

use cortex_m_rt::ExceptionFrame;
use defmt::{error, info};
use rmk::core_traits::Runnable;

/// nRF52832 的 RAM 起点。栈从 0x20005A60 往下长，踩到这里以下就是非法地址。
const RAM_START: u32 = 0x2000_0000;

/// 初始栈顶（`hhkb-fw` 的 vector table 第 0 个字，也是 flip-link 布局下 `.data` 的起点）。
const STACK_TOP: u32 = 0x2000_5A60;

/// `RESETREAS`（0x40000400）：复位原因，写 1 清对应位。
const RESETREAS: *mut u32 = 0x4000_0400 as *mut u32;

#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &ExceptionFrame) -> ! {
    let scb = unsafe { &*cortex_m::peripheral::SCB::PTR };
    let cfsr = scb.cfsr.read();
    let hfsr = scb.hfsr.read();
    let mmfar = scb.mmfar.read();
    let bfar = scb.bfar.read();

    // 异常压栈的位置就是出错那一刻的 SP；MSP 是内核当前用的栈指针，栈越界时它已经掉出 RAM。
    let frame_sp = ef as *const ExceptionFrame as u32;
    let msp = cortex_m::register::msp::read();

    error!(
        "HardFault: pc=0x{:08X} lr=0x{:08X} xpsr=0x{:08X} frame_sp=0x{:08X} msp=0x{:08X}",
        ef.pc(),
        ef.lr(),
        ef.xpsr(),
        frame_sp,
        msp
    );
    error!(
        "HardFault: cfsr=0x{:08X} hfsr=0x{:08X} mmfar=0x{:08X} bfar=0x{:08X}",
        cfsr, hfsr, mmfar, bfar
    );
    if msp < RAM_START || frame_sp < RAM_START {
        error!(
            "HardFault: 栈指针越出 RAM 下界（栈顶 0x{:08X}，约 {} KB）—— 栈溢出",
            STACK_TOP,
            (STACK_TOP - RAM_START) / 1024
        );
    }

    // 停住等看门狗复位：RTT 还有机会被读走，但绝不能让异常处理返回（会立刻再异常）。
    loop {
        core::hint::spin_loop();
    }
}

/// 开机把上一次的复位原因打到 RTT，然后清掉。
///
/// `RESETREAS` 是累加的，不清就会「上周崩过一次，之后每次开机都在报」，反而盖住新的原因。
pub(crate) struct ResetReasonLog;

impl Runnable for ResetReasonLog {
    async fn run(&mut self) -> ! {
        let reas = unsafe { core::ptr::read_volatile(RESETREAS) };
        info!(
            "reset reason: 0x{:08X} pin={} dog={} sreq={} lockup={} off={} lorcerr={}",
            reas,
            reas & 0x1 != 0,
            reas & 0x2 != 0,
            reas & 0x4 != 0,
            reas & 0x8 != 0,
            reas & 0x10000 != 0,
            reas & 0x20000 != 0
        );
        // 写回读到的值就是清掉这些位（REG 是写 1 清零）。
        unsafe { core::ptr::write_volatile(RESETREAS, reas) };

        core::future::pending().await
    }
}
