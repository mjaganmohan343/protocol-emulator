/*
 * Copyright (c) 2026 Marpu Jagan Mohan
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module fifo_4x8 (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clr,
    input  wire       push,
    input  wire       pop,
    input  wire [7:0] wdata,
    output wire [7:0] rdata,
    output wire       full,
    output wire       empty
);

  reg [7:0] mem [0:3];
  reg [1:0] wr_ptr;
  reg [1:0] rd_ptr;
  reg [2:0] count;

  assign rdata = mem[rd_ptr];
  assign full  = (count == 3'd4);
  assign empty = (count == 3'd0);

  wire do_push = push && !full;
  wire do_pop  = pop  && !empty;

  always @(posedge clk) begin
    if (!rst_n || clr) begin
      wr_ptr <= 2'd0;
      rd_ptr <= 2'd0;
      count  <= 3'd0;
    end else begin
      if (do_push) begin
        mem[wr_ptr] <= wdata;
        wr_ptr      <= wr_ptr + 2'd1;
      end
      if (do_pop) begin
        rd_ptr <= rd_ptr + 2'd1;
      end
      case ({do_push, do_pop})
        2'b10: count <= count + 3'd1;
        2'b01: count <= count - 3'd1;
        default: count <= count;
      endcase
    end
  end

endmodule
