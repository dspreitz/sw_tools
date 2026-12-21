//! STM32 hardware backend for the CAN update CRC.
use can_update::{Crc, CrcError};
use stm32h7xx_hal::crc::{Config, Crc as HalCrc};

pub struct HardwareCrc {
    crc: HalCrc,
}

impl HardwareCrc {
    pub fn new(crc: HalCrc) -> Self {
        Self { crc }
    }
}

impl Crc for HardwareCrc {
    fn update(&mut self, initial: u32, bytes: &[u8]) -> Result<u32, CrcError> {
        if bytes.len() % 4 != 0 {
            return Err(CrcError::UnalignedLength);
        }
        self.crc.set_config(&Config::new().initial_value(initial));
        for chunk in bytes.chunks_exact(4) {
            let word = u32::from_le_bytes(chunk.try_into().unwrap());
            self.crc.inner().dr().write(|w| w.dr().bits(word));
        }
        Ok(self.crc.read_crc())
    }
}
