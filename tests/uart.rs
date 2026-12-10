use commkit::DataLink;
use commkit_hal_stm32f4xx::UartLink;
use commkit_link_uart::{UartError, UartPacket};
use embedded_hal_nb::serial::{ErrorKind, ErrorType, Read, Write};

#[derive(Default)]
struct Serial {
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
        Err(nb::Error::WouldBlock)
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
    let mut link = UartLink::<_, 4>::new(Serial {
        allowance: 1,
        ..Default::default()
    });
    let packet = UartPacket::new(&[1, 2, 3]).unwrap();
    link.send(&packet).unwrap();
    assert_eq!(link.send(&packet), Err(UartError::TxBusy));
    assert_eq!(link.poll_tx(), Ok(false));
    assert_eq!(link.inner().bytes, &[1]);
    assert_eq!(link.poll_tx(), Ok(false));
    link.inner().allowance = 2;
    assert_eq!(link.poll_tx(), Ok(false));
    assert_eq!(link.inner().bytes, &[1, 2, 3]);
    link.inner().drained = true;
    assert_eq!(link.poll_tx(), Ok(true));
    assert_eq!(link.inner().bytes, &[1, 2, 3]);
}
#[test]
fn uart_failure_reports_written_prefix_instead_of_replaying_it() {
    let mut link = UartLink::<_, 4>::new(Serial {
        allowance: 4,
        fail_at: Some(2),
        ..Default::default()
    });
    link.send(&UartPacket::new(&[1, 2, 3]).unwrap()).unwrap();
    let error = link.poll_tx().unwrap_err();
    assert_eq!(error.written, 2);
    assert_eq!(error.error, UartError::Other);
    assert_eq!(link.inner().bytes, &[1, 2]);
    assert_eq!(link.poll_tx(), Ok(true));
    assert_eq!(link.inner().bytes, &[1, 2]);
}
