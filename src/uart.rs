use commkit::{BufferedStream, ReadStream, WriteStream};
use commkit_link_uart::{StreamPacketLink, UartError};
use embedded_hal_nb::serial::{Error as _, ErrorKind, Read, Write};

pub trait Shutdown {
    fn shutdown(&mut self);
}

impl<S: Shutdown, const N: usize> Shutdown for StreamPacketLink<S, N> {
    fn shutdown(&mut self) {
        self.inner().shutdown();
    }
}

impl<S: Shutdown> Shutdown for BufferedStream<'_, S> {
    fn shutdown(&mut self) {
        self.inner_mut().shutdown();
    }
}

impl<S: Shutdown> Shutdown for UartStream<S> {
    fn shutdown(&mut self) {
        self.serial.shutdown();
    }
}

/// An embedded-hal-nb port with one byte of lookahead for poll_rx / peek.
pub struct UartStream<S> {
    serial: S,
    next: Option<u8>,
    rx_error: Option<UartError>,
    tx_error: Option<UartError>,
    drained: bool,
}

impl<S> UartStream<S> {
    pub const fn new(serial: S) -> Self {
        Self {
            serial,
            next: None,
            rx_error: None,
            tx_error: None,
            drained: true,
        }
    }

    pub fn inner(&mut self) -> &mut S {
        &mut self.serial
    }
    pub fn release(self) -> S {
        self.serial
    }
}

impl<S: Read<u8>> ReadStream for UartStream<S> {
    type Error = UartError;

    fn poll_rx(&mut self) -> Result<(), UartError> {
        if self.next.is_none() {
            if let Some(error) = self.rx_error.take() {
                return Err(error);
            }
            match self.serial.read() {
                Ok(byte) => self.next = Some(byte),
                Err(nb::Error::WouldBlock) => {}
                Err(nb::Error::Other(e)) => return Err(to_uart_error(e.kind())),
            }
        }
        Ok(())
    }

    fn available(&self) -> usize {
        self.next.as_slice().len()
    }
    fn peek(&self) -> &[u8] {
        self.next.as_slice()
    }
    fn consume(&mut self, count: usize) -> usize {
        usize::from(count != 0 && self.next.take().is_some())
    }

    fn read(&mut self, out: &mut [u8]) -> Result<usize, UartError> {
        for (i, byte) in out.iter_mut().enumerate() {
            if let Err(error) = self.poll_rx() {
                if i == 0 {
                    return Err(error);
                }
                self.rx_error = Some(error);
                return Ok(i);
            }
            let Some(value) = self.next.take() else {
                return Ok(i);
            };
            *byte = value;
        }
        Ok(out.len())
    }
}

impl<S: Write<u8>> WriteStream for UartStream<S> {
    type Error = UartError;

    fn writable(&self) -> usize {
        usize::from(self.drained && self.tx_error.is_none())
    }
    fn drained(&self) -> bool {
        self.drained
    }

    fn write(&mut self, bytes: &[u8]) -> Result<usize, UartError> {
        if let Some(error) = self.tx_error.take() {
            return Err(error);
        }
        for (i, &byte) in bytes.iter().enumerate() {
            match self.serial.write(byte) {
                Ok(()) => self.drained = false,
                Err(nb::Error::WouldBlock) => return Ok(i),
                Err(nb::Error::Other(e)) => {
                    let error = to_uart_error(e.kind());
                    if i == 0 {
                        return Err(error);
                    }
                    self.tx_error = Some(error);
                    return Ok(i);
                }
            }
        }
        Ok(bytes.len())
    }

    fn poll_drain(&mut self) -> Result<bool, UartError> {
        if let Some(error) = self.tx_error.take() {
            return Err(error);
        }
        self.drained = match self.serial.flush() {
            Ok(()) => true,
            Err(nb::Error::WouldBlock) => false,
            Err(nb::Error::Other(e)) => return Err(to_uart_error(e.kind())),
        };
        Ok(self.drained)
    }
}

fn to_uart_error(kind: ErrorKind) -> UartError {
    match kind {
        ErrorKind::Overrun => UartError::Overrun,
        ErrorKind::FrameFormat => UartError::Framing,
        ErrorKind::Parity => UartError::Parity,
        ErrorKind::Noise => UartError::Noise,
        _ => UartError::Other,
    }
}
