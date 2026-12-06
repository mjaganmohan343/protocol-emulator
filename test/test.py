# SPDX-FileCopyrightText: © 2026 Marpu Jagan Mohan
# SPDX-License-Identifier: Apache-2.0

import os
import sys
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools")))
from asm import assemble


async def spi_send_frame(dut, prog_en: int, cmd: int, data: int) -> int:
    """Send a 24-bit SPI frame (MSB first) to the protocol emulator."""
    frame = ((cmd & 0xFF) << 16) | (data & 0xFFFF)
    dut.ui_in.value = (dut.ui_in.value.to_unsigned() & 0xF0) | (prog_en & 1) | 0x08  # CS_N=1
    await ClockCycles(dut.clk, 2)

    # Assert CS_N = 0
    dut.ui_in.value = (dut.ui_in.value.to_unsigned() & 0xF0) | (prog_en & 1)
    await ClockCycles(dut.clk, 3)

    rx_val = 0
    for bit_idx in range(23, -1, -1):
        mosi = (frame >> bit_idx) & 1
        # SCK = 0, drive MOSI
        dut.ui_in.value = (dut.ui_in.value.to_unsigned() & 0xF0) | (mosi << 2) | (prog_en & 1)
        await ClockCycles(dut.clk, 3)
        # SCK = 1
        dut.ui_in.value = (dut.ui_in.value.to_unsigned() & 0xF0) | (mosi << 2) | (1 << 1) | (prog_en & 1)
        await ClockCycles(dut.clk, 3)
        miso_bit = dut.uo_out.value.to_unsigned() & 1
        rx_val = (rx_val << 1) | miso_bit

    # SCK = 0, CS_N = 1
    dut.ui_in.value = (dut.ui_in.value.to_unsigned() & 0xF0) | 0x08 | (prog_en & 1)
    await ClockCycles(dut.clk, 4)
    return rx_val & 0xFFFF


async def load_lane_program(dut, lane: int, program: list[int]):
    for addr, instr in enumerate(program):
        cmd = (0 << 7) | ((lane & 3) << 5) | (addr & 0x1F)
        await spi_send_frame(dut, prog_en=1, cmd=cmd, data=instr)


async def write_lane_cfg(dut, lane: int, reg_addr: int, val: int):
    cmd = (1 << 7) | ((lane & 3) << 5) | (reg_addr & 0x1F)
    await spi_send_frame(dut, prog_en=1, cmd=cmd, data=val)


@cocotb.test()
async def test_uart_tx_emulation(dut):
    """Emulate 8N1 UART TX on Lane 0 (uio[0]) using assembled 16-bit PIO firmware."""
    clock = Clock(dut.clk, 20, unit="ns")  # 50 MHz
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x08  # CS_N=1
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # UART TX program: 8 ticks per bit (1 tick instr + 7 delay)
    # uio[0] = TX (idle high), side-set = TX pin
    uart_tx_asm = """
        SET PINDIRS, 1      .side 1
        SET PINS, 1         .side 1
    loop:
        PULL                .side 1
        SET X, 7            .side 0 [7]   ; Start bit (0) for 8 ticks
    bitloop:
        OUT PINS, 1         [6]           ; Shift 1 LSB bit (7 ticks)
        JMP X--, bitloop                  ; +1 tick = 8 ticks per data bit
        JMP loop            .side 1 [7]   ; Stop bit (1) for 8 ticks
    """
    prog = assemble(uart_tx_asm)
    await load_lane_program(dut, lane=0, program=prog)

    # CLKDIV = 4 (1 tick = 5 sys clocks -> 1 bit = 40 sys clocks)
    await write_lane_cfg(dut, lane=0, reg_addr=0, val=4)
    # PIN_CFG: OUT_BASE=0, SET_BASE=0, SIDE_BASE=0, SIDE_EN=1
    await write_lane_cfg(dut, lane=0, reg_addr=1, val=(1 << 15))
    # SHIFT_CFG: OUT_RIGHT=1 (LSB first)
    await write_lane_cfg(dut, lane=0, reg_addr=2, val=1)
    # WRAP_CFG: wrap_top=len(prog)-1, wrap_bottom=0, set_cnt=1
    await write_lane_cfg(dut, lane=0, reg_addr=3, val=(1 << 10) | ((len(prog) - 1) << 5))
    # Enable Lane 0
    await write_lane_cfg(dut, lane=0, reg_addr=4, val=0x01)

    # Push byte 0x55 ('U') into Lane 0 TX FIFO in Run Mode (prog_en=0)
    await spi_send_frame(dut, prog_en=0, cmd=(1 << 7) | (0 << 5), data=0x55)

    # Wait for start bit (uio_out[0] == 0)
    for _ in range(200):
        await ClockCycles(dut.clk, 1)
        if (dut.uio_out.value.to_unsigned() & 1) == 0:
            break
    else:
        assert False, "UART TX start bit never observed on uio_out[0]"

    # Sample middle of each of the 8 data bits (40 sys clocks per bit)
    await ClockCycles(dut.clk, 20)  # middle of start bit
    assert (dut.uio_out.value.to_unsigned() & 1) == 0

    rx_byte = 0
    for b in range(8):
        await ClockCycles(dut.clk, 40)
        bit = dut.uio_out.value.to_unsigned() & 1
        rx_byte |= (bit << b)

    # Check stop bit
    await ClockCycles(dut.clk, 40)
    assert (dut.uio_out.value.to_unsigned() & 1) == 1
    assert rx_byte == 0x55, f"Expected UART TX 0x55, got 0x{rx_byte:02X}"
    dut._log.info(f"UART TX verified: received 0x{rx_byte:02X}")


@cocotb.test()
async def test_spi_master_emulation(dut):
    """Emulate SPI Mode 0 Master on Lane 1 (MOSI=uio[2], MISO=uio[3], SCLK=uio[4])."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x08
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # SPI Mode 0 Master: uio[2]=MOSI (OUT_BASE=2), uio[3]=MISO (IN_BASE=3), uio[4]=SCLK (SIDE_BASE=4)
    spi_asm = """
        SET PINDIRS, 1      .side 0
    loop:
        PULL                .side 0
        SET X, 7            .side 0
    bitloop:
        OUT PINS, 1         .side 0 [1]
        IN PINS, 1          .side 1 [1]
        JMP X--, bitloop    .side 0
        PUSH                .side 0
    """
    prog = assemble(spi_asm)
    await load_lane_program(dut, lane=1, program=prog)

    # CLKDIV = 1 (2 sys clocks per tick)
    await write_lane_cfg(dut, lane=1, reg_addr=0, val=1)
    # PIN_CFG: OUT_BASE=2, SET_BASE=2, IN_BASE=3, SIDE_BASE=4, SIDE_EN=1
    pin_cfg = (1 << 15) | (4 << 9) | (3 << 6) | (2 << 3) | 2
    await write_lane_cfg(dut, lane=1, reg_addr=1, val=pin_cfg)
    # SHIFT_CFG: OUT_RIGHT=0 (MSB first), IN_RIGHT=0 (MSB first)
    await write_lane_cfg(dut, lane=1, reg_addr=2, val=0)
    # WRAP_CFG: wrap_top=len(prog)-1, wrap_bottom=1 (loop), set_cnt=1
    await write_lane_cfg(dut, lane=1, reg_addr=3, val=(1 << 10) | ((len(prog) - 1) << 5) | 1)
    # Enable Lane 1
    await write_lane_cfg(dut, lane=1, reg_addr=4, val=0x02)

    # Loopback MOSI (uio_out[2]) -> MISO (uio_in[3]) in testbench!
    async def spi_loopback():
        while True:
            await ClockCycles(dut.clk, 1)
            mosi_bit = (dut.uio_out.value.to_unsigned() >> 2) & 1
            dut.uio_in.value = (mosi_bit << 3)

    cocotb.start_soon(spi_loopback())

    # Send 0xA3 over SPI Master
    await spi_send_frame(dut, prog_en=0, cmd=(1 << 7) | (1 << 5), data=0xA3)

    # Wait for RX_VALID[1] (uo_out[2])
    for _ in range(300):
        await ClockCycles(dut.clk, 1)
        if (dut.uo_out.value.to_unsigned() & (1 << 2)) != 0:
            break
    else:
        assert False, "SPI RX_VALID never asserted on uo_out[2]"

    # Read back received byte from Lane 1 RX FIFO
    rx_frame = await spi_send_frame(dut, prog_en=0, cmd=(0 << 7) | (1 << 5), data=0)
    rx_byte = rx_frame & 0xFF
    assert rx_byte == 0xA3, f"Expected SPI loopback 0xA3, got 0x{rx_byte:02X}"
    dut._log.info(f"SPI Master loopback verified: 0x{rx_byte:02X}")


@cocotb.test()
async def test_uart_rx_emulation(dut):
    """Emulate 8N1 UART RX on Lane 2 (uio[5]) using assembled 16-bit PIO firmware."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x08
    dut.uio_in.value = (1 << 5)  # UART RX idle high on uio[5]
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # UART RX program: 8 ticks per bit
    # Wait for start bit (0), delay 10 ticks + SET X (1 tick) = 11 ticks -> middle of bit 0 at tick 12
    uart_rx_asm = """
    start:
        WAIT 0, UIO, 5      [10]
        SET X, 7
    bitloop:
        IN PINS, 1          [6]
        JMP X--, bitloop
        WAIT 1, UIO, 5
        PUSH
    """
    prog = assemble(uart_rx_asm)
    await load_lane_program(dut, lane=2, program=prog)

    # CLKDIV = 4 (1 tick = 5 sys clocks -> 1 bit = 40 sys clocks)
    await write_lane_cfg(dut, lane=2, reg_addr=0, val=4)
    # PIN_CFG: IN_BASE=5
    await write_lane_cfg(dut, lane=2, reg_addr=1, val=(5 << 6))
    # SHIFT_CFG: IN_RIGHT=1 (LSB first)
    await write_lane_cfg(dut, lane=2, reg_addr=2, val=(1 << 1))
    # WRAP_CFG: wrap_top=len(prog)-1, wrap_bottom=0
    await write_lane_cfg(dut, lane=2, reg_addr=3, val=((len(prog) - 1) << 5))
    # Enable Lane 2
    await write_lane_cfg(dut, lane=2, reg_addr=4, val=0x04)

    # Exit programming mode (PROG_EN=0, CS_N=1) so Lane 2 starts running
    dut.ui_in.value = 0x08
    await ClockCycles(dut.clk, 10)

    # Drive 8N1 UART byte 0x3C onto uio_in[5] (40 sys clocks per bit)
    tx_byte = 0x3C
    # Start bit (0)
    dut.uio_in.value = 0
    await ClockCycles(dut.clk, 40)
    # 8 data bits (LSB first)
    for b in range(8):
        dut.uio_in.value = ((tx_byte >> b) & 1) << 5
        await ClockCycles(dut.clk, 40)
    # Stop bit (1)
    dut.uio_in.value = (1 << 5)
    await ClockCycles(dut.clk, 40)

    # Wait for RX_VALID[2] (uo_out[3])
    for _ in range(100):
        await ClockCycles(dut.clk, 1)
        if (dut.uo_out.value.to_unsigned() & (1 << 3)) != 0:
            break
    else:
        assert False, "UART RX_VALID never asserted on uo_out[3]"

    rx_frame = await spi_send_frame(dut, prog_en=0, cmd=(0 << 7) | (2 << 5), data=0)
    rx_byte = rx_frame & 0xFF
    assert rx_byte == tx_byte, f"Expected UART RX 0x{tx_byte:02X}, got 0x{rx_byte:02X}"
    dut._log.info(f"UART RX verified: received 0x{rx_byte:02X}")


@cocotb.test()
async def test_i2c_master_write_emulation(dut):
    """Emulate open-drain I2C Master byte write + ACK on Lane 3 (SDA=uio[6], SCL=uio[7])."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x08
    dut.uio_in.value = (1 << 6) | (1 << 7)  # Pull-ups on SDA & SCL
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    # I2C Master: SDA=uio[6] (open-drain via PINDIRS), SCL=uio[7] (side-set)
    i2c_asm = """
        SET PINS, 0         .side 1
        SET PINDIRS, 0      .side 1
    loop:
        PULL                .side 1
        MOV OSR, ~OSR       .side 1
        SET PINDIRS, 1      .side 1 [1]
        SET X, 7            .side 0 [1]
    bitloop:
        OUT PINDIRS, 1      .side 0 [1]
        JMP X--, bitloop    .side 1 [1]
        SET PINDIRS, 0      .side 0 [1]
        IN PINS, 1          .side 1 [1]
        PUSH                .side 0 [1]
        SET PINDIRS, 1      .side 0 [1]
        SET PINDIRS, 1      .side 1 [1]
        SET PINDIRS, 0      .side 1 [1]
    """
    prog = assemble(i2c_asm)
    await load_lane_program(dut, lane=3, program=prog)

    # CLKDIV = 2 (3 sys clocks per tick)
    await write_lane_cfg(dut, lane=3, reg_addr=0, val=2)
    # PIN_CFG: OUT_BASE=6, SET_BASE=6, IN_BASE=6, SIDE_BASE=7, SIDE_EN=1
    pin_cfg = (1 << 15) | (7 << 9) | (6 << 6) | (6 << 3) | 6
    await write_lane_cfg(dut, lane=3, reg_addr=1, val=pin_cfg)
    # SHIFT_CFG: OUT_RIGHT=0 (MSB first), IN_RIGHT=0
    await write_lane_cfg(dut, lane=3, reg_addr=2, val=0)
    # WRAP_CFG: wrap_top=len(prog)-1, wrap_bottom=2 (loop), set_cnt=1
    await write_lane_cfg(dut, lane=3, reg_addr=3, val=(1 << 10) | ((len(prog) - 1) << 5) | 2)
    # Enable Lane 3
    await write_lane_cfg(dut, lane=3, reg_addr=4, val=0x08)

    # Behavioral open-drain I2C bus + slave model
    captured_bits = []
    slave_state = {"started": False, "stopped": False, "ack_drive": False}

    async def i2c_bus_and_slave():
        prev_sda = 1
        prev_scl = 1
        bit_count = 0
        while True:
            await ClockCycles(dut.clk, 1)
            oe = dut.uio_oe.value.to_unsigned()
            out = dut.uio_out.value.to_unsigned()
            sda_oe = (oe >> 6) & 1
            sda_out = (out >> 6) & 1
            scl = (out >> 7) & 1 if ((oe >> 7) & 1) else 1
            sda = (sda_out if sda_oe else 1) & (0 if slave_state["ack_drive"] else 1)
            dut.uio_in.value = (scl << 7) | (sda << 6)

            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                slave_state["started"] = True
                bit_count = 0
                captured_bits.clear()
            elif prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1 and slave_state["started"]:
                slave_state["stopped"] = True
            elif slave_state["started"] and prev_scl == 0 and scl == 1:
                if bit_count < 8:
                    captured_bits.append(sda)
                bit_count += 1
            elif slave_state["started"] and prev_scl == 1 and scl == 0:
                # Drive ACK=0 on 9th clock cycle
                slave_state["ack_drive"] = (bit_count == 8)

            prev_sda = sda
            prev_scl = scl

    cocotb.start_soon(i2c_bus_and_slave())

    # Transmit I2C byte 0xA6 (0x53 << 1 | W)
    await spi_send_frame(dut, prog_en=0, cmd=(1 << 7) | (3 << 5), data=0xA6)

    # Wait for RX_VALID[3] (uo_out[4]) indicating ACK bit was sampled & pushed
    for _ in range(500):
        await ClockCycles(dut.clk, 1)
        if (dut.uo_out.value.to_unsigned() & (1 << 4)) != 0 and slave_state["stopped"]:
            break
    else:
        assert False, "I2C transaction did not complete with STOP + ACK"

    rx_frame = await spi_send_frame(dut, prog_en=0, cmd=(0 << 7) | (3 << 5), data=0)
    ack_bit = rx_frame & 1
    received_val = sum((b << (7 - i)) for i, b in enumerate(captured_bits))
    assert slave_state["started"] and slave_state["stopped"]
    assert received_val == 0xA6, f"Expected I2C byte 0xA6, got 0x{received_val:02X}"
    assert ack_bit == 0, f"Expected I2C ACK (0), got {ack_bit}"
    dut._log.info(f"I2C Master verified: sent 0x{received_val:02X}, ACK={ack_bit}")
