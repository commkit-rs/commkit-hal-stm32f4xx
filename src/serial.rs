mod rx;
pub use rx::usart2_rx_interrupt;

use crate::{SetBaud, Shutdown, UartStream};
use commkit::{ReadStream, Stream};
use commkit_link_uart::{ConfigureUart, TrackedUart, UartConfig, UartError, UartPacket};
use embedded_hal_nb::serial::{ErrorKind, ErrorType, Read, Write};
use stm32f4xx_hal::pac::{GPIOA, RCC, USART2};

const SR: usize = 0x00;
const DR: usize = 0x04;
const BRR: usize = 0x08;
const CR1: usize = 0x0C;
const USART_ERROR: u32 = 0x0F;
const RX_READY: u32 = 1 << 5;
const TX_COMPLETE: u32 = 1 << 6;
const TX_READY: u32 = 1 << 7;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvalidUartConfig;

/// USART2 on PA2/PA3. Only 8N1 with 16x oversampling is supported.
pub fn usart2_pa2_pa3<const N: usize>(
    usart: USART2,
    pins: GPIOA,
    apb1_hz: u32,
    config: UartConfig,
) -> Result<
    impl TrackedUart<Packet = UartPacket<N>> + Shutdown + SetBaud + commkit::ConfigurableLink,
    InvalidUartConfig,
> {
    if N == 0 {
        return Err(InvalidUartConfig);
    }
    let stream = usart2_pa2_pa3_stream(usart, pins, apb1_hz, config)?;
    Ok(crate::StreamPacketLink::<_, N>::new(stream))
}

pub fn usart2_pa2_pa3_stream(
    usart: USART2,
    pins: GPIOA,
    apb1_hz: u32,
    config: UartConfig,
) -> Result<
    impl Stream + ReadStream<Error = UartError> + Shutdown + SetBaud + ConfigureUart,
    InvalidUartConfig,
> {
    let baud = config.baud_rate;
    if config != UartConfig::new_8n1(baud) {
        return Err(InvalidUartConfig);
    }
    let divisor = baud_divisor(apb1_hz, baud)?;
    Ok(UartStream::new(Registers::new(
        usart, pins, apb1_hz, divisor,
    )))
}

/// Requires the USART2 vector to call `usart2_rx_interrupt`.
pub fn usart2_pa2_pa3_irq_stream(
    usart: USART2,
    pins: GPIOA,
    apb1_hz: u32,
    config: UartConfig,
    buffer: &'static mut [u8],
) -> Result<
    impl Stream + ReadStream<Error = UartError> + Shutdown + SetBaud + ConfigureUart,
    InvalidUartConfig,
> {
    if buffer.is_empty() || config != UartConfig::new_8n1(config.baud_rate) {
        return Err(InvalidUartConfig);
    }
    let divisor = baud_divisor(apb1_hz, config.baud_rate)?;
    let mut port = Registers::new(usart, pins, apb1_hz, divisor);
    port.interrupt_rx = true;
    rx::enable(buffer);
    Ok(UartStream::new(port))
}

fn baud_divisor(apb1_hz: u32, baud: u32) -> Result<u32, InvalidUartConfig> {
    if baud == 0 {
        return Err(InvalidUartConfig);
    }
    let divisor = apb1_hz.checked_add(baud / 2).ok_or(InvalidUartConfig)? / baud;
    if !(16..=0xffff).contains(&divisor) {
        return Err(InvalidUartConfig);
    }
    Ok(divisor)
}

struct Registers {
    _usart: USART2,
    interrupt_rx: bool,
    _pins: GPIOA,
    apb1_hz: u32,
}

impl Registers {
    fn new(usart: USART2, pins: GPIOA, apb1_hz: u32, divisor: u32) -> Self {
        // SAFETY: USART2 and GPIOA are owned by this board. RCC clock-enable bits
        // are updated after clock setup; no interrupt handlers access them.
        unsafe {
            let rcc = RCC::ptr().addr();
            update(rcc + 0x30, 0, 1);
            update(rcc + 0x40, 0, 1 << 17);
            read(rcc + 0x40);
            let gpio = GPIOA::ptr().addr();
            update(gpio + 0x20, 0xFF << 8, 0x77 << 8);
            update(gpio, 0xF << 4, 0xA << 4);
            let base = USART2::ptr().addr();
            write(base + BRR, divisor);
            write(base + CR1, (1 << 13) | (1 << 3) | (1 << 2));
        }
        Self {
            _usart: usart,
            interrupt_rx: false,
            _pins: pins,
            apb1_hz,
        }
    }
}

impl ErrorType for Registers {
    type Error = ErrorKind;
}

impl Read<u8> for Registers {
    fn read(&mut self) -> nb::Result<u8, ErrorKind> {
        if self.interrupt_rx {
            rx::pop()
        } else {
            receive_byte()
        }
    }
}

fn receive_byte() -> nb::Result<u8, ErrorKind> {
    let base = USART2::ptr().addr();
    // SAFETY: exclusive peripheral ownership. SR followed by DR clears errors.
    let status = unsafe { read(base + SR) };
    if status & USART_ERROR != 0 {
        unsafe {
            read(base + DR);
        }
        let error = if status & (1 << 3) != 0 {
            ErrorKind::Overrun
        } else if status & 1 != 0 {
            ErrorKind::Parity
        } else if status & (1 << 1) != 0 {
            ErrorKind::FrameFormat
        } else {
            ErrorKind::Noise
        };
        return Err(nb::Error::Other(error));
    }
    if status & RX_READY == 0 {
        return Err(nb::Error::WouldBlock);
    }
    Ok(unsafe { read(base + DR) } as u8)
}

impl Write<u8> for Registers {
    fn write(&mut self, byte: u8) -> nb::Result<(), ErrorKind> {
        let base = USART2::ptr().addr();
        // SAFETY: exclusive peripheral ownership; TXE means DR accepts a byte.
        if unsafe { read(base + SR) } & TX_READY == 0 {
            return Err(nb::Error::WouldBlock);
        }
        unsafe {
            write(base + DR, u32::from(byte));
        }
        Ok(())
    }
    fn flush(&mut self) -> nb::Result<(), ErrorKind> {
        // SAFETY: read-only status access; TC includes the shift register.
        if unsafe { read(USART2::ptr().addr() + SR) } & TX_COMPLETE != 0 {
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }
}

impl SetBaud for Registers {
    fn verify_baud(&self, baud: u32) -> Result<(), UartError> {
        baud_divisor(self.apb1_hz, baud)
            .map(|_| ())
            .map_err(|_| UartError::Other)
    }

    fn set_baud(&mut self, baud: u32) -> Result<(), UartError> {
        let divisor = baud_divisor(self.apb1_hz, baud).map_err(|_| UartError::Other)?;
        let base = USART2::ptr().addr();
        // SAFETY: exclusive ownership, TC includes the final stop bit.
        unsafe {
            if read(base + SR) & TX_COMPLETE == 0 {
                return Err(UartError::TxBusy);
            }
            let control = read(base + CR1);
            write(base + CR1, control & !(1 << 13));
            write(base + BRR, divisor);
            write(base + CR1, control);
        }
        Ok(())
    }
}

impl Shutdown for Registers {
    fn shutdown(&mut self) {
        if self.interrupt_rx {
            rx::disable();
        }
        // SAFETY: the response has drained and this object owns the UART and pins.
        unsafe {
            write(USART2::ptr().addr() + CR1, 0);
            update(RCC::ptr().addr() + 0x40, 1 << 17, 0);
            update(GPIOA::ptr().addr(), 0xF << 4, 0);
            update(GPIOA::ptr().addr() + 0x20, 0xFF << 8, 0);
        }
    }
}
unsafe fn read(address: usize) -> u32 {
    unsafe { (address as *const u32).read_volatile() }
}
unsafe fn write(address: usize, value: u32) {
    unsafe { (address as *mut u32).write_volatile(value) }
}
unsafe fn update(address: usize, clear: u32, set: u32) {
    unsafe {
        write(address, (read(address) & !clear) | set);
    }
}
