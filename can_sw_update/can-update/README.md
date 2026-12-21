# larus-can-update

Hardware independent, `no_std` CAN datagram codec.

- Applications own CAN identifiers and filter incoming frames before passing payloads to the library.
- The first payload byte selects the command/response.
- u24 and u32 fields use little-endian byte order.
- `TransmittingCommand::encode/decode` and `ReceivingResponse::encode/decode` handle payloads.
- No allocation, CAN driver, timer, or flash driver dependency.

Run `cargo test` and `cargo check --lib` in this directory.

## CRC module

`crc::Stm32Crc` implements the STM32 non-reflected 32-bit CRC (polynomial `0x04C11DB7`, init `0xFFFFFFFF`, no final XOR). `update_bytes` groups bytes as little-endian 32-bit words and rejects lengths not divisible by four. Call `update_bytes` incrementally across word-aligned chunks to compute the full-image CRC. The final firmware block may be shorter than 512 bytes; CRC input is padded with 0xFF to a word boundary.

## Receiving Device state machine

`ReceivingDevice::on_payload(payload, now_ms)` accepts filtered Transmitting Device payloads. `next_action()`
returns one hardware action; the application must consume it before delivering another
frame. `EraseFlash`, `WriteFlash` and `VerifyImage` must be acknowledged via
`flash_completed(success, now_ms)`. For `WriteFlash`, call `block_data()` before
acknowledging completion. After sending the final ACK, call `request_restart()`.

Assumptions for this implementation:
- Block numbering starts at **zero**, with no skipped blocks.
- Block payloads use seven bytes in every intermediate frame and 0..7 bytes
  in the final frame; last block may be shorter than 512 bytes.
- Incoming image length is nonzero.
- The final `VerifyImage` action asks the application to verify stored flash.
- `tick` checks CAN receive timeouts in waiting/receiving states; application
  flash operations have their own completion/error mechanism.
- `on_payload` returns `Busy` if an action is still pending.
- A failed erase returns `FlashFailure`; failed block writes emit BlockNack,
  failed image verification emits UploadNack.

## Transmitting Device

`TransmittingDevice` sends firmware using a caller-supplied `FirmwareSource` without
CAN identifiers. `start` reads the source to compute the complete image CRC.
Call `next_payload()` to get one outgoing payload; call `payload_sent(now_ms)` only
once the CAN driver has accepted it. Forward filtered payloads via
`on_payload(payload, now_ms, &mut source)` and periodically call `tick(now_ms)`.
A BlockNack or timeout waiting for BlockReady or BlockAck causes up to three **additional** attempts of the same block. UpdateReady and UploadAck timeouts still abort immediately. The image must fit in the protocol's u24 length; CRC input is padded with 0xFF to a word boundary.

## Integration tests

Run `cargo test`. The `tests/integration.rs` harness simulates both state
machines, flash storage, CAN frame delivery, a corrupted data frame, and
timeouts without external dependencies.

`tests/integration.rs` checks that incoming CAN protocol commands cannot
advance the Receiving Device during asynchronous flash erase or write operations.
The receiver inactivity timeout is 10 seconds; sender block acknowledgement timeouts are 1500 ms. Neither receiver timeout applies while flash hardware is busy.

Lost BlockReady and BlockAck are recovered by retransmitting the block. The receiver accepts BlockInit during an incomplete block and checks replays without writing flash or updating image CRC twice. The simulator uses immediate flash completions; it does not model flash latency, CAN queue saturation, or reset/bootloader behavior. Responses do not carry block numbers or attempt IDs, so arbitrarily delayed responses cannot be reliably distinguished from current responses.

## External CRC backend

Implement `Crc::update(&mut self, initial: u32, bytes: &[u8]) -> Result<u32, CrcError>`.
Each call must start from the supplied seed. For STM32 hardware, configure the
32-bit polynomial 0x04C11DB7, disable input/output reversal, set INIT to
`initial`, reset the CRC calculation, feed little-endian u32 words, and read DR.
Reject unaligned lengths before touching the hardware. No final XOR is applied.
The library handles FF padding and stores the running image CRC independently
of the per-block CRC. Use `ReceivingDevice::with_crc(uuid, backend)` or
`TransmittingDevice::with_crc(backend)`. Existing `new()` constructors use software.
The application still owns final flash verification through VerifyImage.
