use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::FLASH;
use fixed::types::I16F16;

/// Total flash size configured in `memory.x` (2 MiB).
pub const FLASH_SIZE: usize = 2 * 1024 * 1024;
/// Flash-relative offset of the `CONFIG` region (`0x101FC000 - 0x10000000`).
const CONFIG_OFFSET: u32 = 0x1FC000;
const SECTOR_SIZE: u32 = 4096;
const PAGE_SIZE: usize = 256;

const MAGIC: u32 = 0x464F_4331; // "FOC1"
const VERSION: u32 = 1;

/// Persistent configuration stored in the reserved `CONFIG` flash region.
/// Add future fields here and bump `VERSION` whenever the layout changes.
pub struct Config {
    pub electrical_offset: I16F16,
}

impl Config {
    fn checksum(offset_bits: i32) -> u32 {
        MAGIC ^ VERSION ^ (offset_bits as u32)
    }

    pub fn load(flash: &mut Flash<'_, FLASH, Blocking, FLASH_SIZE>) -> Option<Self> {
        let mut buf = [0u8; PAGE_SIZE];
        flash.blocking_read(CONFIG_OFFSET, &mut buf).ok()?;

        let magic = u32::from_le_bytes(buf[0..4].try_into().ok()?);
        let version = u32::from_le_bytes(buf[4..8].try_into().ok()?);
        let offset_bits = i32::from_le_bytes(buf[8..12].try_into().ok()?);
        let stored_checksum = u32::from_le_bytes(buf[12..16].try_into().ok()?);

        if magic == MAGIC && version == VERSION && stored_checksum == Self::checksum(offset_bits) {
            Some(Self {
                electrical_offset: I16F16::from_bits(offset_bits),
            })
        } else {
            None
        }
    }

    pub fn save(&self, flash: &mut Flash<'_, FLASH, Blocking, FLASH_SIZE>) {
        let mut buf = [0xFFu8; PAGE_SIZE];
        let offset_bits = self.electrical_offset.to_bits();

        buf[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        buf[4..8].copy_from_slice(&VERSION.to_le_bytes());
        buf[8..12].copy_from_slice(&offset_bits.to_le_bytes());
        buf[12..16].copy_from_slice(&Self::checksum(offset_bits).to_le_bytes());

        flash
            .blocking_erase(CONFIG_OFFSET, CONFIG_OFFSET + SECTOR_SIZE)
            .unwrap();
        flash.blocking_write(CONFIG_OFFSET, &buf).unwrap();
    }
}
