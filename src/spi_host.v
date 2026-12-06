/*
 * Copyright (c) 2026 Marpu Jagan Mohan
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module spi_host (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        prog_en,
    input  wire        sck,
    input  wire        mosi,
    input  wire        cs_n,
    output wire        miso,

    // Programming outputs (PROG_EN == 1)
    output reg         imem_we,
    output reg         cfg_we,
    output reg  [1:0]  lane_sel,
    output reg  [4:0]  addr,
    output reg  [15:0] wdata,

    // Host FIFO interface (PROG_EN == 0)
    output reg         tx_push,
    output reg  [7:0]  tx_wdata,
    output reg         rx_pop,
    input  wire [3:0]  rx_valid,
    input  wire [3:0]  tx_full,
    input  wire [7:0]  rx_rdata_0,
    input  wire [7:0]  rx_rdata_1,
    input  wire [7:0]  rx_rdata_2,
    input  wire [7:0]  rx_rdata_3
);

  // 2-FF synchronizers for SPI inputs
  reg [1:0] sck_sync;
  reg [1:0] mosi_sync;
  reg [1:0] cs_n_sync;
  reg [1:0] prog_sync;

  always @(posedge clk) begin
    if (!rst_n) begin
      sck_sync  <= 2'b00;
      mosi_sync <= 2'b00;
      cs_n_sync <= 2'b11;
      prog_sync <= 2'b00;
    end else begin
      sck_sync  <= {sck_sync[0], sck};
      mosi_sync <= {mosi_sync[0], mosi};
      cs_n_sync <= {cs_n_sync[0], cs_n};
      prog_sync <= {prog_sync[0], prog_en};
    end
  end

  wire sck_rise = (sck_sync == 2'b01);
  wire sck_fall = (sck_sync == 2'b10);
  wire cs_active = !cs_n_sync[1];
  wire mosi_bit = mosi_sync[1];
  wire prog_mode = prog_sync[1];

  reg [4:0]  bit_cnt;
  reg [7:0]  cmd_reg;
  reg [15:0] shift_in;
  reg [15:0] shift_out;

  assign miso = cs_active ? shift_out[15] : 1'b0;

  always @(posedge clk) begin
    if (!rst_n) begin
      bit_cnt   <= 5'd0;
      cmd_reg   <= 8'd0;
      shift_in  <= 16'd0;
      shift_out <= 16'd0;
      imem_we   <= 1'b0;
      cfg_we    <= 1'b0;
      lane_sel  <= 2'd0;
      addr      <= 5'd0;
      wdata     <= 16'd0;
      tx_push   <= 1'b0;
      tx_wdata  <= 8'd0;
      rx_pop    <= 1'b0;
    end else begin
      imem_we <= 1'b0;
      cfg_we  <= 1'b0;
      tx_push <= 1'b0;
      rx_pop  <= 1'b0;

      if (!cs_active) begin
        bit_cnt   <= 5'd0;
        shift_out <= 16'd0;
      end else begin
        if (sck_rise) begin
          if (bit_cnt < 5'd8) begin
            cmd_reg <= {cmd_reg[6:0], mosi_bit};
            if (bit_cnt == 5'd7 && !prog_mode && !cmd_reg[6]) begin
              // Next bit is bit 8; cmd_reg[6:0] + mosi_bit forms full CMD byte
              // Note: cmd_reg[6] before shift is future cmd_reg[7]
            end
          end else begin
            shift_in <= {shift_in[14:0], mosi_bit};
          end

          if (bit_cnt == 5'd7) begin
            // Full CMD byte is {cmd_reg[6:0], mosi_bit}
            if (!prog_mode && !cmd_reg[6]) begin
              // Host RX FIFO Read: latch status + RX byte and pop FIFO
              lane_sel  <= cmd_reg[5:4];
              shift_out <= {rx_valid[cmd_reg[5:4]], tx_full[cmd_reg[5:4]], 6'd0,
                            (cmd_reg[5:4] == 2'd0) ? rx_rdata_0 :
                            (cmd_reg[5:4] == 2'd1) ? rx_rdata_1 :
                            (cmd_reg[5:4] == 2'd2) ? rx_rdata_2 : rx_rdata_3};
              rx_pop    <= 1'b1;
            end
          end

          if (bit_cnt == 5'd23) begin
            lane_sel <= cmd_reg[6:5];
            addr     <= cmd_reg[4:0];
            wdata    <= {shift_in[14:0], mosi_bit};
            if (prog_mode) begin
              if (cmd_reg[7] == 1'b0)
                imem_we <= 1'b1;
              else
                cfg_we  <= 1'b1;
            end else begin
              if (cmd_reg[7] == 1'b1) begin
                tx_push  <= 1'b1;
                tx_wdata <= {shift_in[6:0], mosi_bit};
              end
            end
            bit_cnt <= 5'd0;
          end else begin
            bit_cnt <= bit_cnt + 5'd1;
          end
        end else if (sck_fall && bit_cnt > 5'd8) begin
          shift_out <= {shift_out[14:0], 1'b0};
        end
      end
    end
  end

endmodule
