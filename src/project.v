/*
 * Copyright (c) 2026 Marpu Jagan Mohan
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_mjaganmohan343_protocol_emulator (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // Host SPI interface signals
  wire        imem_we;
  wire        cfg_we;
  wire [1:0]  lane_sel;
  wire [4:0]  addr;
  wire [15:0] wdata;
  wire        tx_push;
  wire [7:0]  tx_wdata;
  wire        rx_pop;
  wire        miso;

  wire [3:0]  rx_valid;
  wire [3:0]  tx_full;
  wire [7:0]  rx_rdata [0:3];

  // Global lane control & shared IRQs
  reg  [3:0]  lane_en;
  reg  [3:0]  lane_clr;
  reg  [3:0]  irq_flags;

  wire [3:0]  lane_irq_set [0:3];
  wire [3:0]  lane_irq_clr [0:3];

  wire [7:0]  lane_out_val  [0:3];
  wire [7:0]  lane_out_mask [0:3];
  wire [7:0]  lane_oe_val   [0:3];
  wire [7:0]  lane_oe_mask  [0:3];

  spi_host u_spi_host (
      .clk        (clk),
      .rst_n      (rst_n),
      .prog_en    (ui_in[0]),
      .sck        (ui_in[1]),
      .mosi       (ui_in[2]),
      .cs_n       (ui_in[3]),
      .miso       (miso),
      .imem_we    (imem_we),
      .cfg_we     (cfg_we),
      .lane_sel   (lane_sel),
      .addr       (addr),
      .wdata      (wdata),
      .tx_push    (tx_push),
      .tx_wdata   (tx_wdata),
      .rx_pop     (rx_pop),
      .rx_valid   (rx_valid),
      .tx_full    (tx_full),
      .rx_rdata_0 (rx_rdata[0]),
      .rx_rdata_1 (rx_rdata[1]),
      .rx_rdata_2 (rx_rdata[2]),
      .rx_rdata_3 (rx_rdata[3])
  );

  // Global control & IRQ update
  wire [3:0] combined_irq_set = lane_irq_set[0] | lane_irq_set[1] | lane_irq_set[2] | lane_irq_set[3];
  wire [3:0] combined_irq_clr = lane_irq_clr[0] | lane_irq_clr[1] | lane_irq_clr[2] | lane_irq_clr[3];

  always @(posedge clk) begin
    if (!rst_n) begin
      lane_en   <= 4'b0000;
      lane_clr  <= 4'b0000;
      irq_flags <= 4'b0000;
    end else begin
      lane_clr <= 4'b0000;
      if (cfg_we && (addr == 5'd4)) begin
        lane_en  <= wdata[3:0];
        lane_clr <= wdata[7:4];
      end
      irq_flags <= (irq_flags | combined_irq_set) & ~combined_irq_clr;
    end
  end

  // 4 Programmable PIO Lanes
  genvar i;
  generate
    for (i = 0; i < 4; i = i + 1) begin : gen_lanes
      pio_lane u_lane (
          .clk       (clk),
          .rst_n     (rst_n),
          .lane_en   (lane_en[i] && !ui_in[0]),
          .lane_clr  (lane_clr[i]),
          .imem_we   (imem_we && (lane_sel == i[1:0])),
          .cfg_we    (cfg_we  && (lane_sel == i[1:0]) && (addr != 5'd4)),
          .addr      (addr),
          .wdata     (wdata),
          .tx_push   (tx_push && (lane_sel == i[1:0])),
          .tx_wdata  (tx_wdata),
          .rx_pop    (rx_pop  && (lane_sel == i[1:0])),
          .tx_full   (tx_full[i]),
          .rx_valid  (rx_valid[i]),
          .rx_rdata  (rx_rdata[i]),
          .uio_in    (uio_in),
          .ui_in     (ui_in),
          .out_val   (lane_out_val[i]),
          .out_mask  (lane_out_mask[i]),
          .oe_val    (lane_oe_val[i]),
          .oe_mask   (lane_oe_mask[i]),
          .irq_flags (irq_flags),
          .irq_set   (lane_irq_set[i]),
          .irq_clr   (lane_irq_clr[i])
      );
    end
  endgenerate

  // Combine lane pin outputs and output-enables
  assign uio_out = (lane_out_val[0] & lane_out_mask[0]) |
                   (lane_out_val[1] & lane_out_mask[1]) |
                   (lane_out_val[2] & lane_out_mask[2]) |
                   (lane_out_val[3] & lane_out_mask[3]);

  assign uio_oe  = (lane_oe_val[0] & lane_oe_mask[0]) |
                   (lane_oe_val[1] & lane_oe_mask[1]) |
                   (lane_oe_val[2] & lane_oe_mask[2]) |
                   (lane_oe_val[3] & lane_oe_mask[3]);

  assign uo_out = {irq_flags[1:0], ~(&tx_full), rx_valid, miso};

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, 1'b0};

endmodule
