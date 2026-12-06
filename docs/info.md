<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This ASIC is a general-purpose, **4-lane cycle-accurate programmable protocol emulator** inspired by PIO-style deterministic state machines. Instead of hardcoding fixed UART, SPI, or I2C peripherals in silicon, protocols are implemented as compact 16-bit firmware programs loaded into on-chip instruction memory after fabrication.

Key architectural features:
- **4 Independent Programmable Lanes**: Each lane executes a 1-cycle deterministic 16-bit ISA with zero branch-flush jitter, a dedicated fractional/integer clock divider, 32x16-bit instruction memory, 8-bit shift registers (`OSR`/`ISR`), scratch counters (`X`/`Y`), and 4-byte TX/RX FIFOs.
- **Cycle-Accurate Pin & Side-Set Control**: Every instruction supports a 4-bit cycle delay (`0..15` cycles) and optional 1-bit side-set, allowing simultaneous clock/data transitions (e.g., SPI `SCLK` + `MOSI` or I2C `SCL` + `SDA`) and open-drain direction control (`uio_oe`).
- **SPI Host Interface**: When `PROG_EN` (`ui[0]`) is high, the host microcontroller loads lane instructions and pin-mapping configuration over `HOST_SCK`/`HOST_MOSI`/`HOST_CS_N`. When `PROG_EN` is low, the same SPI interface streams TX/RX bytes to and from each lane's FIFOs.

## How to test

1. Assert `rst_n` low for at least 10 clock cycles, then release high.
2. Pull `PROG_EN` (`ui[0]`) high and shift in the assembled 16-bit protocol firmware and lane configuration words via `HOST_SCK` (`ui[1]`), `HOST_MOSI` (`ui[2]`), and `HOST_CS_N` (`ui[3]`).
3. Pull `PROG_EN` low to start execution on the enabled lanes.
4. Stream TX bytes into a lane's TX FIFO and read received bytes from its RX FIFO over the SPI host interface while monitoring `RX_VALID` (`uo[4:1]`).
5. Run the automated `cocotb` test suite in `test/` (`make`) to verify UART, SPI, and I2C firmware emulation against behavioral device models.

## External hardware

Any host microcontroller (such as the RP2040/RP2350 on the Tiny Tapeout demo board) connected to `ui[3:0]` and `uo[0]` to load protocol firmware and stream FIFO data, plus external pull-up resistors on `uio` pins when emulating open-drain protocols such as I2C.
