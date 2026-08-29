# Changelog

All notable changes to this project are documented here. The format is loosely
based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Fixed

- **Buffer overflow on CAN FD reception.** FDCAN1 is initialised in
  `FDCAN_FRAME_FD_BRS` mode, so `HAL_FDCAN_GetRxMessage()` may write up to 64
  payload bytes, but `RxData` was only 16 bytes. Any FD frame with a DLC above
  16 bytes corrupted adjacent globals. The buffer is now 64 bytes.
- **UART link died permanently after a line error.** `HAL_UART_ErrorCallback()`
  was empty, so once HAL aborted the interrupt-driven reception on a parity,
  framing or noise error, nothing re-armed it and the host link stayed dead
  until the next reset. The callback now clears the error flags and restarts
  reception, with a retry from the worker task if the peripheral was busy.
- **Flags shared with interrupts are now `volatile`.** `uart_timeout_flag`,
  `uart_data_recv` and the circular buffer head/tail pointers were plain
  variables polled in the worker loop.
- **Unbounded busy-wait on CAN transmission.** The wait for a pending TX buffer
  had no timeout and did not refresh the watchdog; on a bus with no
  acknowledging node it spun until the IWDG reset the board. It is now bounded
  by `FDCAN_TX_PENDING_TIMEOUT_MS` and kicks the watchdog while waiting.
- **An oversized serial burst bricked the bridge.** More than 63 bytes between
  two idle gaps called `Error_Handler()`, which disables interrupts and spins
  forever. Excess bytes are now drained and dropped.
- **Short and malformed frames are rejected explicitly.** The parser read the
  CRC at offsets 17/18 without first checking that a full 19-byte frame had
  arrived, and accepted `data_len` values above 8.
- **A failed FIFO read no longer traps.** `HAL_FDCAN_GetRxMessage()` failing
  called `Error_Handler()`; a single bad frame took the bridge down. The frame
  is now dropped.
- **`printf()` removed from the hot path.** `__io_putchar()` is not implemented
  on this board, so a flush of newlib's stdout buffer would have branched to
  address 0. The traces are now `DBG_PRINTF()` and compile out unless
  `ENABLE_DEBUG_PRINTF` is defined. Release flash usage dropped from ~24.3 kB to
  ~18.1 kB.
- **Undefined pointer arithmetic in the circular buffer.** The full check formed
  `tail - 1`, which is out of bounds when the tail sits at the start of the
  buffer.

### Added

- CMake build system (`CMakeLists.txt` + `cmake/arm-none-eabi-gcc.cmake`)
  mirroring the STM32CubeIDE flags, defines and linker script, so the firmware
  builds from a plain command line and in CI.
- GitHub Actions CI: Debug and Release builds with artifacts and a size report,
  plus `cppcheck` static analysis on the application sources.
- GitHub Actions release workflow publishing `.elf` / `.hex` / `.bin` / `.map`
  and `SHA256SUMS` for `v*` tags.
- Issue and pull request templates, Dependabot for GitHub Actions,
  `CONTRIBUTING.md`, `.editorconfig` and `.gitattributes`.
- A much more detailed README: wiring table, wire protocol specification, data
  flow, bit timing, build and flashing instructions, configuration reference,
  known limitations and troubleshooting.

### Changed

- The two nearly identical FDCAN RX FIFO callbacks now share one
  `FDCAN_ForwardRxFrameToUart()` helper, and the two DLC conversion `switch`
  ladders became `FDCAN_DlcToLength()` / `FDCAN_LengthToDlc()`.
- Magic numbers and timeouts moved into named defines at the top of `main.c`.
- `.gitignore` trimmed to what this project actually produces, with CMake build
  directories added.
