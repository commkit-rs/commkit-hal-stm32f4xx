use commkit::{ByteTransfer, DataLink};
use commkit_link_uart::{UartConfig, UartDataLink, UartError, UartPacket};
use embedded_hal_nb::serial::{Error as _, ErrorKind, Read, Write};

/// A failed UART transmission and the prefix already handed to hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UartTxError {
    pub error: UartError,
    /// Prefix already handed to hardware. Never retry that prefix automatically.
    pub written: usize,
}

/// UART data link over any `embedded-hal-nb` serial port.
/// Configuration is set when the HAL builds the port. Receive drains up to N bytes;
/// send enqueues a packet and poll_tx advances it through physical completion.
pub struct UartLink<S, const N: usize> {
    serial: S,
    /// Error hit mid-read after some bytes were already collected, reported on the next `recv`
    pending_error: Option<UartError>,
    tx: Option<UartPacket<N>>,
    written: usize,
}

impl<S, const N: usize> UartLink<S, N>
where
    S: Read<u8> + Write<u8>,
{
    pub fn new(serial: S) -> Self {
        Self {
            serial,
            pending_error: None,
            tx: None,
            written: 0,
        }
    }

    pub fn inner(&mut self) -> &mut S {
        &mut self.serial
    }

    pub fn release(self) -> S {
        self.serial
    }

    /// Stop queuing bytes from the current packet. Bytes already handed to the
    /// peripheral must still drain (poll the serial port's flush) before a new
    /// transfer or shutdown. Returns the prefix handed to hardware.
    pub fn cancel_tx(&mut self) -> usize {
        self.tx = None;
        core::mem::take(&mut self.written)
    }

    /// False while pending; true once the line has drained. On failure, abort the
    /// protocol transfer rather than resending the entire partially written packet.
    pub fn poll_tx(&mut self) -> Result<bool, UartTxError> {
        let Some(packet) = self.tx.as_ref() else {
            return Ok(true);
        };
        while self.written < packet.len() {
            match self.serial.write(packet.as_bytes()[self.written]) {
                Ok(()) => self.written += 1,
                Err(nb::Error::WouldBlock) => return Ok(false),
                Err(nb::Error::Other(error)) => {
                    self.tx = None;
                    return Err(UartTxError {
                        error: to_uart_error(error.kind()),
                        written: self.written,
                    });
                }
            }
        }
        match self.serial.flush() {
            Ok(()) => {
                self.tx = None;
                Ok(true)
            }
            Err(nb::Error::WouldBlock) => Ok(false),
            Err(nb::Error::Other(error)) => {
                self.tx = None;
                Err(UartTxError {
                    error: to_uart_error(error.kind()),
                    written: self.written,
                })
            }
        }
    }
}

impl<S, const N: usize> DataLink for UartLink<S, N>
where
    S: Read<u8> + Write<u8>,
{
    type Packet = UartPacket<N>;
    type PhysicalConfig = UartConfig;
    type Error = UartError;

    fn send(&mut self, packet: &Self::Packet) -> Result<(), Self::Error> {
        if self.tx.is_some() {
            return Err(UartError::TxBusy);
        }
        self.tx = Some(*packet);
        self.written = 0;
        Ok(())
    }

    fn recv(&mut self) -> Result<Option<Self::Packet>, Self::Error> {
        if let Some(error) = self.pending_error.take() {
            return Err(error);
        }

        let mut packet = UartPacket::empty();
        while !packet.is_full() {
            match self.serial.read() {
                Ok(byte) => {
                    packet.push(byte);
                }
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) if packet.is_empty() => {
                    return Err(to_uart_error(e.kind()));
                }
                Err(nb::Error::Other(e)) => {
                    self.pending_error = Some(to_uart_error(e.kind()));
                    break;
                }
            }
        }

        Ok((!packet.is_empty()).then_some(packet))
    }
}

impl<S, const N: usize> UartDataLink for UartLink<S, N> where S: Read<u8> + Write<u8> {}

fn to_uart_error(kind: ErrorKind) -> UartError {
    match kind {
        ErrorKind::Overrun => UartError::Overrun,
        ErrorKind::FrameFormat => UartError::Framing,
        ErrorKind::Parity => UartError::Parity,
        ErrorKind::Noise => UartError::Noise,
        _ => UartError::Other,
    }
}
