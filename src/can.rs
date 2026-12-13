mod dual;
mod filters;

pub use dual::{DualCan, DualCanLink};

use bxcan::filter::Mask32;
use bxcan::{CanConfig, ExtendedId, Fifo, FilterOwner, Frame, Id, Instance, StandardId};
use commkit::{ConfigurableLink, DataLink};
use commkit_link_can::{
    CanBusConfig, CanBusState, CanDataLink, CanError, CanErrorCounters, CanFilter,
    CanFilterBackend, CanFrame, CanId, CanRxQueueId, CanRxQueues, LoopbackMode, OneShotMode,
    SamplePointControl, TrackedCan,
};

use crate::bit_timing::{DEFAULT_SAMPLE_POINT, bit_timing};

/// bxCAN supports Classic CAN only
const MAX_CLASSIC_LEN: usize = 8;

/// CAN_ESR offset from the peripheral base. `bxcan` keeps its register fields private
const ESR_OFFSET: usize = 0x18;
const ESR_EPVF: u32 = 1 << 1;
const ESR_BOFF: u32 = 1 << 2;

pub struct CanLink<I: Instance> {
    can: bxcan::Can<I>,
    filters: filters::Banks,
    next_fifo: u8,
    displaced: Option<Frame>,
    tracked: Option<bxcan::Mailbox>,
    pclk_hz: u32,
    open_baud_rate: Option<u32>,
    sample_point: u8,
    loopback: bool,
    one_shot: bool,
}

impl<I: Instance> CanLink<I> {
    /// Takes the peripheral with one filter bank accepting every frame into FIFO 0
    pub fn new(instance: I, pclk_hz: u32) -> Self
    where
        I: FilterOwner,
    {
        let mut link = Self::new_without_filters(instance, pclk_hz);
        link.can
            .modify_filters()
            .enable_bank(0, Fifo::Fifo0, Mask32::accept_all());
        link
    }

    /// Accept data frames for one standard or extended ID into FIFO 0.
    pub fn new_filtered(instance: I, pclk_hz: u32, rx_id: CanId) -> Result<Self, CanError>
    where
        I: FilterOwner,
    {
        let mut link = Self::new_without_filters(instance, pclk_hz);
        link.begin();
        link.add(CanFilter::exact(rx_id))
            .map_err(|_| CanError::InvalidId)?;
        link.commit().map_err(|_| CanError::Unsupported)?;
        Ok(link)
    }

    pub fn new_without_filters(instance: I, pclk_hz: u32) -> Self {
        let can = bxcan::Can::builder(instance)
            .set_loopback(false)
            .set_silent(false)
            .set_automatic_retransmit(true)
            .leave_disabled();

        Self {
            can,
            filters: filters::Banks::default(),
            next_fifo: 0,
            displaced: None,
            tracked: None,
            pclk_hz,
            open_baud_rate: None,
            sample_point: DEFAULT_SAMPLE_POINT,
            loopback: false,
            one_shot: false,
        }
    }

    /// The underlying driver. Do not clear TX flags, reconfigure, or enqueue frames
    /// through it while a tracked transmission is pending.
    pub fn inner(&mut self) -> &mut bxcan::Can<I> {
        &mut self.can
    }

    pub fn release(self) -> bxcan::Can<I> {
        self.can
    }

    fn timing(&self, config: &CanBusConfig) -> Result<u32, CanError> {
        if config.fd_enabled || config.fd_baud_rate.is_some() {
            return Err(CanError::FdNotSupported);
        }
        bit_timing(self.pclk_hz, config.baud_rate, self.sample_point)
            .ok_or(CanError::UnsupportedBitTiming)
    }

    fn tx_idle(&self) -> bool {
        self.tracked.is_none() && self.displaced.is_none() && self.can.is_transmitter_idle()
    }

    /// Start synchronization without waiting for a recessive bus.
    pub fn start(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        if !self.tx_idle() {
            return Err(CanError::TxBusy);
        }
        let btr = self.timing(config)?;
        self.can
            .modify_config()
            .set_bit_timing(btr)
            .set_silent(config.listen_only)
            .leave_disabled();
        self.open_baud_rate = Some(config.baud_rate);
        let _ = self.can.enable_non_blocking();
        Ok(())
    }

    /// Completion-aware path for a transport driver. Serializes tracked packets so
    /// mailbox displacement cannot lose the relationship to the transport token.
    /// Keep that token in the wiring until poll_tx returns true or an error.
    pub fn send_tracked(&mut self, packet: &CanFrame) -> Result<(), CanError> {
        match self.state() {
            CanBusState::Closed => return Err(CanError::NotOpen),
            CanBusState::BusOff => return Err(CanError::BusOff),
            _ => {}
        }
        if !self.tx_idle() || self.can.enable_non_blocking().is_err() {
            return Err(CanError::TxBusy);
        }
        let frame = to_bxcan(packet)?;
        self.can.clear_tx_interrupt();
        match self.can.transmit(&frame) {
            Ok(status) => {
                self.tracked = Some(status.mailbox());
                Ok(())
            }
            Err(nb::Error::WouldBlock) => Err(CanError::TxBusy),
            Err(nb::Error::Other(never)) => match never {},
        }
    }

    /// Poll physical completion of send_tracked. A failed/aborted mailbox is an
    /// error, never a successful packet_tx_done. Read before clearing TX interrupts.
    pub fn poll_tx(&mut self) -> Result<bool, CanError> {
        if !self.is_open() {
            return Err(CanError::NotOpen);
        }
        let Some(mailbox) = self.tracked else {
            return Ok(true);
        };
        if self.state() == CanBusState::BusOff {
            self.can.abort(mailbox);
            self.tracked = None;
            return Err(CanError::BusOff);
        }
        // Safety: aligned read-only access to CAN_TSR on the peripheral we own.
        let tsr = unsafe {
            core::ptr::read_volatile((I::REGISTERS as *const u8).add(0x08) as *const u32)
        };
        let flags = tsr >> (mailbox as u32 * 8);
        if flags & 1 == 0 {
            return Ok(false);
        }
        self.tracked = None;
        self.can.clear_tx_interrupt();
        if flags & 2 != 0 {
            Ok(true)
        } else {
            Err(CanError::TransmitFailed)
        }
    }

    pub fn abort_tracked(&mut self) {
        if let Some(mailbox) = self.tracked.take() {
            self.can.abort(mailbox);
        }
    }

    fn read_esr(&self) -> u32 {
        // Safety: aligned, read-only access to a status register of a peripheral this link owns
        unsafe {
            core::ptr::read_volatile((I::REGISTERS as *const u8).add(ESR_OFFSET) as *const u32)
        }
    }

    /// Applies a configuration change, leaving the peripheral in whichever open/closed state it was in
    fn reconfigure(&mut self, change: impl FnOnce(CanConfig<'_, I>) -> CanConfig<'_, I>) {
        let open = self.open_baud_rate.is_some();
        let config = change(self.can.modify_config());
        if open {
            config.enable();
        } else {
            config.leave_disabled();
        }
    }

    /// Re-queues a displaced frame, if any. Returns `false` if it is still waiting for a mailbox.
    fn requeue_displaced(&mut self) -> bool {
        // Each displacement trades a frame for a strictly lower-priority one, so this settles within the 3 mailboxes
        while let Some(frame) = self.displaced.take() {
            match self.can.transmit(&frame) {
                Ok(status) => self.displaced = status.dequeued_frame().cloned(),
                Err(nb::Error::WouldBlock) => {
                    self.displaced = Some(frame);
                    return false;
                }
                Err(nb::Error::Other(never)) => match never {},
            }
        }
        true
    }
}

impl<I: Instance> DataLink for CanLink<I> {
    type Packet = CanFrame;
    type PhysicalConfig = CanBusConfig;
    type Error = CanError;

    fn send(&mut self, packet: &Self::Packet) -> Result<(), Self::Error> {
        if self.tracked.is_some() {
            return Err(CanError::TxBusy);
        }
        match self.state() {
            CanBusState::Closed => return Err(CanError::NotOpen),
            CanBusState::BusOff => return Err(CanError::BusOff),
            CanBusState::ErrorActive | CanBusState::ErrorPassive => {}
        }

        let frame = to_bxcan(packet)?;
        if self.can.enable_non_blocking().is_err() || !self.requeue_displaced() {
            return Err(CanError::TxBusy);
        }

        match self.can.transmit(&frame) {
            Ok(status) => {
                self.displaced = status.dequeued_frame().cloned();
                Ok(())
            }
            Err(nb::Error::WouldBlock) => Err(CanError::TxBusy),
            Err(nb::Error::Other(never)) => match never {},
        }
    }

    fn recv(&mut self) -> Result<Option<Self::Packet>, Self::Error> {
        for _ in 0..2 {
            let fifo = CanRxQueueId(self.next_fifo);
            self.next_fifo ^= 1;
            if let Some(frame) = self.recv_queue(fifo)? {
                return Ok(Some(frame));
            }
        }
        Ok(None)
    }
}

impl<I: Instance> CanRxQueues for CanLink<I> {
    fn queue_count(&self) -> usize {
        2
    }

    fn recv_queue(&mut self, queue: CanRxQueueId) -> Result<Option<CanFrame>, CanError> {
        if !self.is_open() {
            return Err(CanError::NotOpen);
        }
        if self.can.enable_non_blocking().is_err() {
            return Ok(None);
        }
        self.requeue_displaced();

        let result = match queue.0 {
            0 => self.can.rx0().receive(),
            1 => self.can.rx1().receive(),
            _ => return Err(CanError::Unsupported),
        };
        match result {
            Ok(frame) => from_bxcan(&frame).map(Some),
            Err(nb::Error::WouldBlock) => Ok(None),
            Err(nb::Error::Other(_)) => Err(CanError::Overrun),
        }
    }
}

impl<I: Instance> CanDataLink for CanLink<I> {
    /// Blocks until the peripheral has synchronized with the bus (11 recessive bits)
    fn open(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        self.start(config)?;
        while self.can.enable_non_blocking().is_err() {}
        Ok(())
    }

    fn close(&mut self) -> Result<(), CanError> {
        self.abort_tracked();
        self.can.modify_config().leave_disabled();
        self.open_baud_rate = None;
        self.displaced = None;
        Ok(())
    }

    fn state(&self) -> CanBusState {
        if self.open_baud_rate.is_none() {
            return CanBusState::Closed;
        }

        let esr = self.read_esr();
        if esr & ESR_BOFF != 0 {
            CanBusState::BusOff
        } else if esr & ESR_EPVF != 0 {
            CanBusState::ErrorPassive
        } else {
            CanBusState::ErrorActive
        }
    }

    fn error_counters(&self) -> CanErrorCounters {
        let esr = self.read_esr();
        CanErrorCounters {
            tx: (esr >> 16) as u8,
            rx: (esr >> 24) as u8,
        }
    }
}

impl<I: Instance> ConfigurableLink for CanLink<I> {
    fn verify_config(&self, config: &CanBusConfig) -> Result<(), CanError> {
        if config.listen_only {
            return Err(CanError::Unsupported);
        }
        self.timing(config).map(|_| ())
    }

    fn apply_config(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        if !self.is_open() {
            return Err(CanError::NotOpen);
        }
        if config.listen_only {
            return Err(CanError::Unsupported);
        }
        self.start(config)
    }
}

impl<I: Instance> TrackedCan for CanLink<I> {
    fn send_tracked(&mut self, frame: &CanFrame) -> Result<(), CanError> {
        CanLink::send_tracked(self, frame)
    }

    fn poll_tx(&mut self) -> Result<bool, CanError> {
        CanLink::poll_tx(self)
    }

    fn abort_tracked(&mut self) {
        CanLink::abort_tracked(self)
    }
}

impl<I: Instance> LoopbackMode for CanLink<I> {
    fn set_loopback(&mut self, enable: bool) -> Result<(), CanError> {
        if self.tracked.is_some() {
            return Err(CanError::TxBusy);
        }
        self.reconfigure(|config| config.set_loopback(enable));
        self.loopback = enable;
        Ok(())
    }

    fn loopback(&self) -> bool {
        self.loopback
    }
}

impl<I: Instance> OneShotMode for CanLink<I> {
    fn set_one_shot(&mut self, enable: bool) -> Result<(), CanError> {
        if self.tracked.is_some() {
            return Err(CanError::TxBusy);
        }
        self.reconfigure(|config| config.set_automatic_retransmit(!enable));
        self.one_shot = enable;
        Ok(())
    }

    fn one_shot(&self) -> bool {
        self.one_shot
    }
}

impl<I: Instance> SamplePointControl for CanLink<I> {
    /// While closed, the sample point is validated and applied on the next `open`
    fn set_sample_point(&mut self, percent: u8) -> Result<(), CanError> {
        if self.tracked.is_some() {
            return Err(CanError::TxBusy);
        }
        if let Some(baud_rate) = self.open_baud_rate {
            let btr = bit_timing(self.pclk_hz, baud_rate, percent)
                .ok_or(CanError::UnsupportedBitTiming)?;
            self.reconfigure(|config| config.set_bit_timing(btr));
        } else if !(50..=95).contains(&percent) {
            return Err(CanError::UnsupportedBitTiming);
        }
        self.sample_point = percent;
        Ok(())
    }

    fn sample_point(&self) -> u8 {
        self.sample_point
    }
}

fn to_bxcan_id(id: CanId) -> Result<Id, CanError> {
    match id {
        CanId::Standard(raw) => StandardId::new(raw).map(Id::Standard),
        CanId::Extended(raw) => ExtendedId::new(raw).map(Id::Extended),
    }
    .ok_or(CanError::InvalidId)
}

fn to_bxcan(packet: &CanFrame) -> Result<Frame, CanError> {
    packet.validate()?;
    if packet.fd || packet.brs {
        return Err(CanError::FdNotSupported);
    }
    let data = packet.data();
    if data.len() > MAX_CLASSIC_LEN {
        return Err(CanError::DataTooLong);
    }

    let id = to_bxcan_id(packet.id)?;

    // Remote frames carry no data, so the packet's length stands in for the requested DLC
    if packet.rtr {
        return Ok(Frame::new_remote(id, data.len() as u8));
    }
    let data = bxcan::Data::new(data).ok_or(CanError::DataTooLong)?;
    Ok(Frame::new_data(id, data))
}

fn from_bxcan(frame: &Frame) -> Result<CanFrame, CanError> {
    let id = match frame.id() {
        Id::Standard(id) => CanId::Standard(id.as_raw()),
        Id::Extended(id) => CanId::Extended(id.as_raw()),
    };

    match frame.data() {
        Some(data) => CanFrame::new(id, false, false, false, data),
        None => CanFrame::new(
            id,
            false,
            false,
            true,
            &[0u8; MAX_CLASSIC_LEN][..frame.dlc() as usize],
        ),
    }
}
