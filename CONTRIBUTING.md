# Contributing

Thanks for taking a look. This is a small hobby firmware project, so the process
is deliberately light.

## Reporting a bug

Open an issue with the [bug report template](.github/ISSUE_TEMPLATE/bug_report.yml).
The two things that matter most are the exact hardware (board, transceiver,
USB&harr;UART adapter) and how the firmware was built.

Problems with the **PC side** of the bridge belong in the desktop application's
repository instead: <https://github.com/kurta999/CustomKeyboard>.

## Building before you open a pull request

Both build systems must keep working:

```sh
# CMake / arm-none-eabi-gcc
cmake -B build -G Ninja \
      -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake \
      -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

and the STM32CubeIDE project (`.cproject` / `.project`) must still import and
build. CI runs the CMake build for `Debug` and `Release` plus `cppcheck`; the
CubeIDE build cannot run on a GitHub runner, so please check it locally when you
touch the source list or the build flags.

Static analysis, the same way CI runs it:

```sh
cppcheck --enable=warning,performance,portability --inline-suppr --std=c17 \
         --error-exitcode=1 -I Core/Inc \
         Core/Src/main.c Core/Src/circbuff.c Core/Src/crc.c Core/Src/app_freertos.c
```

## Code style

- Follow the surrounding style: 2-space indent, braces on their own line, no
  tabs.
- **Keep hand-written code inside the `/* USER CODE BEGIN ... */` and
  `/* USER CODE END ... */` markers.** Anything outside them is erased the next
  time somebody regenerates from `CAN.ioc` in STM32CubeMX.
- Do not edit files under `Drivers/` or `Middlewares/` &mdash; they are vendor code
  and are replaced wholesale on a CubeMX/HAL update.
- Anything shared between an interrupt and the worker task must be `volatile`,
  and anything that can block must have a bounded timeout: the watchdog resets
  the board after 2 seconds.
- New magic values belong in the `/* USER CODE BEGIN PD */` block in
  `Core/Src/main.c`, not inline.

## Changing the wire protocol

The 19-byte framing is shared with the desktop application. Any change to the
layout, the magic numbers or the CRC has to land in both repositories, and the
[wire protocol section of the README](README.md#wire-protocol) has to be updated
in the same pull request.

## Commit messages

Short imperative subject line, and mention the area:

```
main: bound the CAN TX pending wait
ci: build Debug and Release in parallel
```

## Releases

Tagging `vX.Y.Z` on `main` triggers the release workflow, which builds a Release
image and attaches `.elf` / `.hex` / `.bin` / `.map` and `SHA256SUMS` to a GitHub
Release. Add an entry to [CHANGELOG.md](CHANGELOG.md) before tagging.
