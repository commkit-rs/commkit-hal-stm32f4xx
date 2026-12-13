use super::{CR1, ErrorKind, USART2, receive_byte, update};
use commkit::stream::Ring;
use core::cell::RefCell;
use cortex_m::interrupt::{Mutex, free};
use cortex_m::peripheral::NVIC;
use stm32f4xx_hal::pac::Interrupt;

const RXNEIE: u32 = 1 << 5;

struct Receiver {
    bytes: Ring<'static>,
    error: Option<ErrorKind>,
}

static RX: Mutex<RefCell<Option<Receiver>>> = Mutex::new(RefCell::new(None));

pub(super) fn enable(buffer: &'static mut [u8]) {
    free(|cs| {
        RX.borrow(cs).replace(Some(Receiver {
            bytes: Ring::new(buffer),
            error: None,
        }));
    });
    // SAFETY: the receiver is initialized before the interrupt can run.
    unsafe {
        update(USART2::ptr().addr() + CR1, 0, RXNEIE);
        NVIC::unmask(Interrupt::USART2);
    }
}

pub(super) fn disable() {
    NVIC::mask(Interrupt::USART2);
    // SAFETY: the UART is owned by the caller and the ISR is masked.
    unsafe { update(USART2::ptr().addr() + CR1, RXNEIE, 0) };
    NVIC::unpend(Interrupt::USART2);
    free(|cs| {
        RX.borrow(cs).replace(None);
    });
}

pub fn usart2_rx_interrupt() {
    free(|cs| {
        let mut state = RX.borrow(cs).borrow_mut();
        let Some(rx) = state.as_mut() else { return };
        let error = match receive_byte() {
            Ok(byte) if rx.bytes.write(&[byte]) == 1 => return,
            Ok(_) => ErrorKind::Overrun,
            Err(nb::Error::Other(error)) => error,
            Err(nb::Error::WouldBlock) => return,
        };
        rx.bytes.consume(rx.bytes.len());
        rx.error = Some(error);
    });
}

pub(super) fn pop() -> nb::Result<u8, ErrorKind> {
    free(|cs| {
        let mut state = RX.borrow(cs).borrow_mut();
        let rx = state.as_mut().ok_or(nb::Error::WouldBlock)?;
        if let Some(error) = rx.error.take() {
            return Err(nb::Error::Other(error));
        }
        let byte = *rx.bytes.peek().first().ok_or(nb::Error::WouldBlock)?;
        rx.bytes.consume(1);
        Ok(byte)
    })
}
