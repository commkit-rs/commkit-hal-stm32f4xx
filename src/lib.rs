#![no_std]

mod bit_timing;
mod can;
#[cfg(target_arch = "arm")]
pub mod clock;
#[cfg(all(target_arch = "arm", feature = "stm32f446"))]
pub mod serial;
mod uart;

pub use bit_timing::{DEFAULT_SAMPLE_POINT, bit_timing};
pub use can::{CanLink, DualCan, DualCanLink};
pub use commkit_link_uart::{StreamPacketLink, UartTxError};
pub use uart::{SetBaud, Shutdown, UartStream};

pub type UartLink<S, const N: usize> = StreamPacketLink<UartStream<S>, N>;

pub use bxcan;
