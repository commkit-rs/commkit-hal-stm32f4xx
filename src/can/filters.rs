use super::{CanLink, to_bxcan_id};
use bxcan::{ExtendedId, Fifo, FilterOwner, Id, MasterInstance, StandardId, filter::Mask32};
use commkit_link_can::{CanFilter, CanFilterBackend, CanFilterError};

pub(super) struct Banks {
    slots: [Mask32; 28],
    len: usize,
}

impl Default for Banks {
    fn default() -> Self {
        Self {
            slots: [Mask32::accept_all(); 28],
            len: 0,
        }
    }
}

impl Banks {
    pub(super) fn clear(&mut self) {
        self.len = 0;
    }

    pub(super) fn add(&mut self, filter: CanFilter, capacity: u8) -> Result<(), CanFilterError> {
        use CanFilterError::{HardwareFull, InvalidFilter};
        if !filter.is_valid() {
            return Err(InvalidFilter);
        }
        let mut mask = match to_bxcan_id(filter.id).map_err(|_| InvalidFilter)? {
            Id::Standard(id) => Mask32::frames_with_std_id(
                id,
                StandardId::new(filter.mask as u16).ok_or(InvalidFilter)?,
            ),
            Id::Extended(id) => {
                Mask32::frames_with_ext_id(id, ExtendedId::new(filter.mask).ok_or(InvalidFilter)?)
            }
        };
        mask.data_frames_only();
        if self.len >= usize::from(capacity) {
            return Err(HardwareFull);
        }
        *self.slots.get_mut(self.len).ok_or(HardwareFull)? = mask;
        self.len += 1;
        Ok(())
    }

    fn entries(&self) -> impl Iterator<Item = (u8, Fifo, Mask32)> + '_ {
        self.slots[..self.len]
            .iter()
            .enumerate()
            .map(|(index, mask)| {
                let fifo = if index % 2 == 0 {
                    Fifo::Fifo0
                } else {
                    Fifo::Fifo1
                };
                (index as u8, fifo, *mask)
            })
    }

    pub(super) fn commit_slave<M: MasterInstance>(
        &mut self,
        master: &mut bxcan::Can<M>,
    ) -> Result<(), CanFilterError> {
        let mut owner = master.modify_filters();
        let offset = owner.num_banks();
        let mut hardware = owner.slave_filters();
        if self.len > usize::from(hardware.num_banks()) {
            return Err(CanFilterError::HardwareFull);
        }
        hardware.clear();
        for (index, fifo, mask) in self.entries() {
            hardware.enable_bank(offset + index, fifo, mask);
        }
        self.clear();
        Ok(())
    }
}

impl<I: FilterOwner> CanFilterBackend for CanLink<I> {
    fn begin(&mut self) {
        self.filters.clear();
    }

    fn add(&mut self, filter: CanFilter) -> Result<(), CanFilterError> {
        self.filters.add(filter, I::NUM_FILTER_BANKS)
    }

    fn commit(&mut self) -> Result<(), CanFilterError> {
        let mut hardware = self.can.modify_filters();
        if self.filters.len > usize::from(hardware.num_banks()) {
            return Err(CanFilterError::HardwareFull);
        }
        hardware.clear();
        for (index, fifo, mask) in self.filters.entries() {
            hardware.enable_bank(index, fifo, mask);
        }
        self.filters.clear();
        Ok(())
    }

    fn abort(&mut self) {
        self.filters.clear();
    }
}
