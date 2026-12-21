# STM32H743 CAN update test

Uses the STM32 hardware CRC for the receiving protocol via `ReceivingDevice::with_crc`. The independent flash read-back verification continues to use the software CRC. The sibling `../can-update` must contain the retry/CRC backend version.

Run from this directory: `cargo run -r`.

The test erases and programs the first 512 KiB of flash bank 2 as needed for the received image. Restart is suppressed. CAN settings, UUID, linker configuration and flash handling are unchanged from Archiv(3).zip. The hardware CRC integration has not been compiled in the creation environment.
