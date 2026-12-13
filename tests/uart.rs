use commkit::{BufferedStream, DataLink, ReadStream, WriteStream};
use commkit_hal_stm32f4xx::{UartLink, UartStream};
use commkit_link_uart::{StreamPacketLink, TrackedUart, UartError, UartPacket};
use embedded_hal_nb::serial::{ErrorKind, ErrorType, Read, Write};

#[derive(Default)]
struct Serial {
    rx: std::collections::VecDeque<Result<u8, ErrorKind>>,
    bytes: Vec<u8>,
    allowance: usize,
    drained: bool,
    fail_at: Option<usize>,
}
impl ErrorType for Serial {
    type Error = ErrorKind;
}
impl Read<u8> for Serial {
    fn read(&mut self) -> nb::Result<u8, ErrorKind> {
        self.rx
            .pop_front()
            .ok_or(nb::Error::WouldBlock)?
            .map_err(nb::Error::Other)
    }
}
impl Write<u8> for Serial {
    fn write(&mut self, byte: u8) -> nb::Result<(), ErrorKind> {
        if self.fail_at == Some(self.bytes.len()) {
            return Err(nb::Error::Other(ErrorKind::Other));
        }
        if self.allowance == 0 {
            return Err(nb::Error::WouldBlock);
        }
        self.allowance -= 1;
        self.bytes.push(byte);
        Ok(())
    }
    fn flush(&mut self) -> nb::Result<(), ErrorKind> {
        if self.drained {
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }
}
#[test]
fn uart_backpressure_does_not_block_or_retransmit_prefix_and_flush_is_required() {
    let mut link = UartLink::<_, 4>::new(UartStream::new(Serial {
        allowance: 1,
        ..Default::default()
    }));
    let packet = UartPacket::new(&[1, 2, 3]).unwrap();
    link.send(&packet).unwrap();
    assert_eq!(link.send(&packet), Err(UartError::TxBusy));
    assert_eq!(link.poll_tx(), Ok(false));
    assert_eq!(link.inner().inner().bytes, &[1]);
    assert_eq!(link.poll_tx(), Ok(false));
    link.inner().inner().allowance = 2;
    assert_eq!(link.poll_tx(), Ok(false));
    assert_eq!(link.inner().inner().bytes, &[1, 2, 3]);
    link.inner().inner().drained = true;
    assert_eq!(link.poll_tx(), Ok(true));
    assert_eq!(link.inner().inner().bytes, &[1, 2, 3]);
}
#[test]
fn uart_failure_reports_written_prefix_instead_of_replaying_it() {
    let mut link = UartLink::<_, 4>::new(UartStream::new(Serial {
        allowance: 4,
        fail_at: Some(2),
        ..Default::default()
    }));
    link.send(&UartPacket::new(&[1, 2, 3]).unwrap()).unwrap();
    let error = link.poll_tx().unwrap_err();
    assert_eq!(error.written, 2);
    assert_eq!(error.error, UartError::Other);
    assert_eq!(link.inner().inner().bytes, &[1, 2]);
    assert_eq!(link.poll_tx(), Ok(true));
    assert_eq!(link.inner().inner().bytes, &[1, 2]);
}

#[test]
fn receive_returns_full_and_partial_packets_before_reporting_a_fault() {
    let mut link = UartLink::<_, 2>::new(UartStream::new(Serial {
        rx: [Ok(1), Ok(2), Ok(3), Err(ErrorKind::Overrun), Ok(4)].into(),
        ..Default::default()
    }));
    assert_eq!(link.recv(), Ok(Some(UartPacket::new(&[1, 2]).unwrap())));
    assert_eq!(link.recv(), Ok(Some(UartPacket::new(&[3]).unwrap())));
    assert_eq!(link.recv(), Err(UartError::Overrun));
    assert_eq!(link.recv(), Ok(Some(UartPacket::new(&[4]).unwrap())));
    assert_eq!(link.recv(), Ok(None));
}

#[test]
fn raw_lookahead_is_non_destructive_and_reads_until_would_block() {
    let mut s = UartStream::new(Serial {
        rx: [Ok(1), Ok(2), Ok(3)].into(),
        ..Default::default()
    });
    s.poll_rx().unwrap();
    s.poll_rx().unwrap();
    assert_eq!(s.available(), 1);
    assert_eq!(s.peek(), &[1]);
    assert_eq!(s.consume(0), 0);
    let mut bytes = [0; 4];
    assert_eq!(s.read(&mut bytes), Ok(3));
    assert_eq!(bytes, [1, 2, 3, 0]);
    assert_eq!(s.read(&mut bytes), Ok(0));
    assert_eq!(s.write(b"x"), Ok(0));
}

#[test]
fn buffered_packet_cancellation_only_drains_the_submitted_prefix() {
    let stream = UartStream::new(Serial {
        allowance: 1,
        ..Default::default()
    });
    let mut tx = [0; 3];
    let mut buffered = BufferedStream::new(stream, &mut [], &mut tx);
    let mut link = StreamPacketLink::<_, 8>::new(&mut buffered);
    link.send(&UartPacket::new(b"abcd").unwrap()).unwrap();
    assert_eq!(link.poll_tx(), Ok(false));
    assert_eq!(link.cancel_tx(), 1);
    assert!(!link.drained());
    link.inner().inner_mut().inner().drained = true;
    assert!(link.drained());
    let s = link.release();
    assert_eq!(s.inner_mut().inner().bytes, b"a");
    assert_eq!(s.writable(), 3);
}

#[test]
fn packet_larger_than_both_rings_can_make_progress() {
    let mut stream = UartStream::new(Serial {
        rx: [Ok(1), Ok(2), Ok(3)].into(),
        allowance: 16,
        drained: true,
        ..Default::default()
    });
    let mut rx = [0; 2];
    let mut tx = [0; 2];
    let buffered = BufferedStream::new(&mut stream, &mut rx, &mut tx);
    let mut link = StreamPacketLink::<_, 8>::new(buffered);
    assert_eq!(link.recv(), Ok(Some(UartPacket::new(&[1, 2]).unwrap())));
    assert_eq!(link.recv(), Ok(Some(UartPacket::new(&[3]).unwrap())));
    link.send(&UartPacket::new(b"abcde").unwrap()).unwrap();
    assert_eq!(link.poll_tx(), Ok(false));
    assert_eq!(link.poll_tx(), Ok(false));
    assert_eq!(link.poll_tx(), Ok(true));
    assert_eq!(stream.inner().bytes, b"abcde");
}
