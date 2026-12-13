use commkit::{Clock, Instant};
use cortex_m::peripheral::{DCB, DWT};
#[cfg(feature = "stm32f446")]
use stm32f4xx_hal::{
    pac::RCC,
    prelude::*,
    rcc::{Config, Rcc},
};

/// Return to HSI before configuring the PLL, including after a bootloader handoff.
#[cfg(feature = "stm32f446")]
pub fn configure_84mhz(rcc: RCC) -> Rcc {
    rcc.cr().modify(|_, w| w.hsion().set_bit());
    while rcc.cr().read().hsirdy().bit_is_clear() {}
    rcc.cfgr().modify(|_, w| w.sw().hsi());
    while !rcc.cfgr().read().sws().is_hsi() {}
    rcc.cr().modify(|_, w| w.pllon().clear_bit());
    while rcc.cr().read().pllrdy().bit_is_set() {}
    rcc.freeze(Config::hsi().sysclk(84.MHz()).pclk1(42.MHz()))
}

/// Monotonic microsecond clock built on the DWT cycle counter
///
/// The 32-bit counter wraps every ~51 s at 84 MHz, so poll it more frequently.
pub struct Stm32f4Clock {
    cycles_per_us: u32,
    last: u32,
    micros: u64,
    remainder: u32,
}

impl Stm32f4Clock {
    pub fn new(mut dcb: DCB, mut dwt: DWT, sysclk_hz: u32) -> Self {
        dcb.enable_trace();
        dwt.enable_cycle_counter();
        assert!(sysclk_hz >= 1_000_000 && sysclk_hz.is_multiple_of(1_000_000));
        Self {
            cycles_per_us: sysclk_hz / 1_000_000,
            last: DWT::cycle_count(),
            micros: 0,
            remainder: 0,
        }
    }
}

impl Clock for Stm32f4Clock {
    fn now(&mut self) -> Instant {
        let count = DWT::cycle_count();
        let elapsed = count.wrapping_sub(self.last);
        self.last = count;
        // Cortex-M4 has 32-bit hardware division. Avoid software u64 division
        // in the UART polling loop, while retaining sub-microsecond cycles.
        self.micros += u64::from(elapsed / self.cycles_per_us);
        self.remainder += elapsed % self.cycles_per_us;
        if self.remainder >= self.cycles_per_us {
            self.remainder -= self.cycles_per_us;
            self.micros += 1;
        }
        Instant::from_ticks(self.micros)
    }
}
