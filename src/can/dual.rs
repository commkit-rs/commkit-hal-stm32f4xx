use core::cell::RefCell;

use bxcan::{Instance, MasterInstance};
use commkit::{ConfigurableLink, DataLink};
use commkit_link_can::{
    CanBusConfig, CanBusState, CanDataLink, CanError, CanErrorCounters, CanFilter,
    CanFilterBackend, CanFilterError, CanFrame, CanRxQueueId, CanRxQueues, LoopbackMode,
    OneShotMode, SamplePointControl, TrackedCan,
};

use super::CanLink;

/// CAN1 owns the shared filter registers. Keep both peripheral clocks enabled.
pub struct DualCan<M: MasterInstance, S: Instance> {
    can1: RefCell<CanLink<M>>,
    can2: RefCell<CanLink<S>>,
    split: u8,
}

impl<M: MasterInstance, S: Instance> DualCan<M, S> {
    /// `split` is the first bank assigned to CAN2. Both buses start with no filters.
    pub fn new(can1: M, can2: S, pclk_hz: u32, split: u8) -> Result<Self, CanError> {
        if split > M::NUM_FILTER_BANKS {
            return Err(CanError::Unsupported);
        }
        let mut can1 = CanLink::new_without_filters(can1, pclk_hz);
        let can2 = CanLink::new_without_filters(can2, pclk_hz);
        {
            let mut filters = can1.can.modify_filters();
            filters.set_split(split).clear();
            filters.slave_filters().clear();
        }
        Ok(Self {
            can1: RefCell::new(can1),
            can2: RefCell::new(can2),
            split,
        })
    }

    /// Borrow both links in one polling context. A filter commit briefly puts
    /// the shared filter block in initialization mode on both buses.
    pub fn split(&mut self) -> (DualCanLink<'_, M, M>, DualCanLink<'_, S, M>) {
        let can1 = DualCanLink {
            link: &self.can1,
            owner: &self.can1,
            banks: BankSet::Master(self.split),
        };
        let can2 = DualCanLink {
            link: &self.can2,
            owner: &self.can1,
            banks: BankSet::Slave(M::NUM_FILTER_BANKS - self.split),
        };
        (can1, can2)
    }
}

enum BankSet {
    Master(u8),
    Slave(u8),
}

/// One physical bus from [`DualCan::split`], with its own filter backend.
pub struct DualCanLink<'a, I: Instance, M: MasterInstance> {
    link: &'a RefCell<CanLink<I>>,
    owner: &'a RefCell<CanLink<M>>,
    banks: BankSet,
}

impl<I: Instance, M: MasterInstance> DualCanLink<'_, I, M> {
    pub fn filter_capacity(&self) -> u8 {
        match self.banks {
            BankSet::Master(count) | BankSet::Slave(count) => count,
        }
    }

    pub fn start(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        self.link.borrow_mut().start(config)
    }
}

impl<I: Instance, M: MasterInstance> CanFilterBackend for DualCanLink<'_, I, M> {
    fn begin(&mut self) {
        self.link.borrow_mut().filters.clear();
    }

    fn add(&mut self, filter: CanFilter) -> Result<(), CanFilterError> {
        self.link
            .borrow_mut()
            .filters
            .add(filter, self.filter_capacity())
    }

    fn commit(&mut self) -> Result<(), CanFilterError> {
        let mut owner = self.owner.borrow_mut();
        match self.banks {
            BankSet::Master(_) => owner.commit(),
            BankSet::Slave(_) => self.link.borrow_mut().filters.commit_slave(&mut owner.can),
        }
    }

    fn abort(&mut self) {
        self.link.borrow_mut().filters.clear();
    }
}

impl<I: Instance, M: MasterInstance> DataLink for DualCanLink<'_, I, M> {
    type Packet = CanFrame;
    type PhysicalConfig = CanBusConfig;
    type Error = CanError;

    fn send(&mut self, packet: &CanFrame) -> Result<(), CanError> {
        self.link.borrow_mut().send(packet)
    }

    fn recv(&mut self) -> Result<Option<CanFrame>, CanError> {
        self.link.borrow_mut().recv()
    }
}

impl<I: Instance, M: MasterInstance> CanDataLink for DualCanLink<'_, I, M> {
    fn open(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        self.link.borrow_mut().open(config)
    }

    fn close(&mut self) -> Result<(), CanError> {
        self.link.borrow_mut().close()
    }

    fn state(&self) -> CanBusState {
        self.link.borrow().state()
    }

    fn error_counters(&self) -> CanErrorCounters {
        self.link.borrow().error_counters()
    }
}

impl<I: Instance, M: MasterInstance> CanRxQueues for DualCanLink<'_, I, M> {
    fn queue_count(&self) -> usize {
        self.link.borrow().queue_count()
    }

    fn recv_queue(&mut self, queue: CanRxQueueId) -> Result<Option<CanFrame>, CanError> {
        self.link.borrow_mut().recv_queue(queue)
    }
}

impl<I: Instance, M: MasterInstance> TrackedCan for DualCanLink<'_, I, M> {
    fn send_tracked(&mut self, frame: &CanFrame) -> Result<(), CanError> {
        self.link.borrow_mut().send_tracked(frame)
    }

    fn poll_tx(&mut self) -> Result<bool, CanError> {
        self.link.borrow_mut().poll_tx()
    }

    fn abort_tracked(&mut self) {
        self.link.borrow_mut().abort_tracked()
    }
}

impl<I: Instance, M: MasterInstance> ConfigurableLink for DualCanLink<'_, I, M> {
    fn verify_config(&self, config: &CanBusConfig) -> Result<(), CanError> {
        self.link.borrow().verify_config(config)
    }

    fn apply_config(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        self.link.borrow_mut().apply_config(config)
    }
}

impl<I: Instance, M: MasterInstance> LoopbackMode for DualCanLink<'_, I, M> {
    fn set_loopback(&mut self, enable: bool) -> Result<(), CanError> {
        self.link.borrow_mut().set_loopback(enable)
    }

    fn loopback(&self) -> bool {
        self.link.borrow().loopback()
    }
}

impl<I: Instance, M: MasterInstance> OneShotMode for DualCanLink<'_, I, M> {
    fn set_one_shot(&mut self, enable: bool) -> Result<(), CanError> {
        self.link.borrow_mut().set_one_shot(enable)
    }

    fn one_shot(&self) -> bool {
        self.link.borrow().one_shot()
    }
}

impl<I: Instance, M: MasterInstance> SamplePointControl for DualCanLink<'_, I, M> {
    fn set_sample_point(&mut self, percent: u8) -> Result<(), CanError> {
        self.link.borrow_mut().set_sample_point(percent)
    }

    fn sample_point(&self) -> u8 {
        self.link.borrow().sample_point()
    }
}
