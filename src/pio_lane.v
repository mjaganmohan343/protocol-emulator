/*
 * Copyright (c) 2026 Marpu Jagan Mohan
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module pio_lane (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        lane_en,
    input  wire        lane_clr,

    // Configuration & IMEM write
    input  wire        imem_we,
    input  wire        cfg_we,
    input  wire [4:0]  addr,
    input  wire [15:0] wdata,

    // Host FIFO interface
    input  wire        tx_push,
    input  wire [7:0]  tx_wdata,
    input  wire        rx_pop,
    output wire        tx_full,
    output wire        rx_valid,
    output wire [7:0]  rx_rdata,

    // External pins
    input  wire [7:0]  uio_in,
    input  wire [7:0]  ui_in,
    output reg  [7:0]  out_val,
    output reg  [7:0]  out_mask,
    output reg  [7:0]  oe_val,
    output reg  [7:0]  oe_mask,

    // Shared IRQs
    input  wire [3:0]  irq_flags,
    output reg  [3:0]  irq_set,
    output reg  [3:0]  irq_clr
);

  // Instruction memory (32 x 16-bit)
  reg [15:0] imem [0:31];

  // Configuration registers
  reg [15:0] clkdiv_cfg;
  reg [15:0] pin_cfg;
  reg [15:0] shift_cfg;
  reg [15:0] wrap_cfg;

  wire [2:0] out_base   = pin_cfg[2:0];
  wire [2:0] set_base   = pin_cfg[5:3];
  wire [2:0] in_base    = pin_cfg[8:6];
  wire [2:0] side_base  = pin_cfg[11:9];
  wire [2:0] jmp_pin    = pin_cfg[14:12];
  wire       side_en    = pin_cfg[15];

  wire       out_right  = shift_cfg[0];
  wire       in_right   = shift_cfg[1];
  wire       autopull   = shift_cfg[2];
  wire       autopush   = shift_cfg[3];
  wire [3:0] pull_thresh = (shift_cfg[7:4] == 4'd0) ? 4'd8 : shift_cfg[7:4];
  wire [3:0] push_thresh = (shift_cfg[11:8] == 4'd0) ? 4'd8 : shift_cfg[11:8];
  wire [2:0] out_cnt_cfg = shift_cfg[14:12];

  wire [4:0] wrap_bottom = wrap_cfg[4:0];
  wire [4:0] wrap_top    = wrap_cfg[9:5];
  wire [2:0] set_cnt_cfg = wrap_cfg[12:10];
  wire [7:0] set_pin_mask_base = (set_cnt_cfg <= 3'd1) ? 8'h01 :
                                 (set_cnt_cfg >= 3'd5) ? 8'h1F :
                                 ((8'h01 << set_cnt_cfg) - 8'h01);

  // FIFOs
  reg        lane_tx_pop;
  wire [7:0] lane_tx_rdata;
  wire       lane_tx_empty;

  reg        lane_rx_push;
  reg  [7:0] lane_rx_wdata;
  wire       lane_rx_full;
  wire       lane_rx_empty;

  assign rx_valid = !lane_rx_empty;

  fifo_4x8 u_tx_fifo (
      .clk   (clk),
      .rst_n (rst_n),
      .clr   (lane_clr),
      .push  (tx_push),
      .pop   (lane_tx_pop),
      .wdata (tx_wdata),
      .rdata (lane_tx_rdata),
      .full  (tx_full),
      .empty (lane_tx_empty)
  );

  fifo_4x8 u_rx_fifo (
      .clk   (clk),
      .rst_n (rst_n),
      .clr   (lane_clr),
      .push  (lane_rx_push),
      .pop   (rx_pop),
      .wdata (lane_rx_wdata),
      .rdata (rx_rdata),
      .full  (lane_rx_full),
      .empty (lane_rx_empty)
  );

  // Lane state
  reg [4:0]  pc;
  reg [3:0]  delay_cnt;
  reg [15:0] clkdiv_cnt;
  reg [7:0]  reg_x;
  reg [7:0]  reg_y;
  reg [7:0]  osr;
  reg [3:0]  osr_cnt;  // bits shifted out so far (8 = empty)
  reg [7:0]  isr;
  reg [3:0]  isr_cnt;  // bits shifted in so far (8 = full)

  wire tick = (clkdiv_cnt == clkdiv_cfg);

  // IMEM & Config writes
  always @(posedge clk) begin
    if (!rst_n) begin
      clkdiv_cfg <= 16'd0;
      pin_cfg    <= 16'd0;
      shift_cfg  <= 16'd0;
      wrap_cfg   <= 16'b0000_00_11111_00000; // wrap_top=31, wrap_bottom=0
    end else begin
      if (imem_we) begin
        imem[addr] <= wdata;
      end
      if (cfg_we) begin
        case (addr[1:0])
          2'd0: clkdiv_cfg <= wdata;
          2'd1: pin_cfg    <= wdata;
          2'd2: shift_cfg  <= wdata;
          2'd3: wrap_cfg   <= wdata;
        endcase
      end
    end
  end

  // Current instruction decode
  wire [15:0] instr    = imem[pc];
  wire [2:0]  opcode   = instr[15:13];
  wire        side_bit = instr[12];
  wire [3:0]  delay_imm = instr[11:8];
  wire [7:0]  payload  = instr[7:0];

  // Helper: bit-reverse 8-bit
  function [7:0] bitrev8;
    input [7:0] d;
    begin
      bitrev8 = {d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]};
    end
  endfunction

  // Helper: rotate right 8-bit for pin reading starting at base
  function [7:0] ror8;
    input [7:0] d;
    input [2:0] sh;
    begin
      case (sh)
        3'd0: ror8 = d;
        3'd1: ror8 = {d[0], d[7:1]};
        3'd2: ror8 = {d[1:0], d[7:2]};
        3'd3: ror8 = {d[2:0], d[7:3]};
        3'd4: ror8 = {d[3:0], d[7:4]};
        3'd5: ror8 = {d[4:0], d[7:5]};
        3'd6: ror8 = {d[5:0], d[7:6]};
        3'd7: ror8 = {d[6:0], d[7]};
      endcase
    end
  endfunction

  // Helper: rotate left 8-bit for pin writing starting at base
  function [7:0] rol8;
    input [7:0] d;
    input [2:0] sh;
    begin
      case (sh)
        3'd0: rol8 = d;
        3'd1: rol8 = {d[6:0], d[7]};
        3'd2: rol8 = {d[5:0], d[7:6]};
        3'd3: rol8 = {d[4:0], d[7:5]};
        3'd4: rol8 = {d[3:0], d[7:4]};
        3'd5: rol8 = {d[2:0], d[7:3]};
        3'd6: rol8 = {d[1:0], d[7:2]};
        3'd7: rol8 = {d[0], d[7:1]};
      endcase
    end
  endfunction

  wire [3:0] bit_cnt = (payload[4:0] == 5'd0) ? 4'd8 : {1'b0, payload[2:0]};
  wire [7:0] pin_mask_n = (bit_cnt >= 4'd8) ? 8'hFF : ((8'h01 << bit_cnt) - 8'h01);

  // WAIT condition check
  reg wait_cond_met;
  always @(*) begin
    case (payload[6:5])
      2'd0: wait_cond_met = (uio_in[payload[2:0]] == payload[7]);
      2'd1: wait_cond_met = (ui_in[payload[2:0]]  == payload[7]);
      2'd2: wait_cond_met = (irq_flags[payload[1:0]] == payload[7]);
      default: wait_cond_met = 1'b1;
    endcase
  end

  // Next PC calculation
  wire [4:0] pc_inc = (pc == wrap_top) ? wrap_bottom : (pc + 5'd1);

  // Stall detection
  wire osr_empty = (osr_cnt >= pull_thresh);
  wire stall_wait = (opcode == 3'b001) && !wait_cond_met;
  wire stall_push = (opcode == 3'b100) && !payload[7] && payload[5] && lane_rx_full && (!payload[6] || (isr_cnt >= push_thresh));
  wire stall_pull = (opcode == 3'b100) &&  payload[7] && payload[5] && lane_tx_empty && (!payload[6] || osr_empty);
  wire stall_autopull = (opcode == 3'b011) && autopull && osr_empty && lane_tx_empty;
  wire stall_autopush = (opcode == 3'b010) && autopush && ((isr_cnt + bit_cnt) >= push_thresh) && lane_rx_full;
  wire stall_irq = (opcode == 3'b110) && !payload[7] && payload[6] && irq_flags[payload[1:0]];

  wire stalled = stall_wait || stall_push || stall_pull || stall_autopull || stall_autopush || stall_irq;

  // Execution
  reg [7:0] next_out_val;
  reg [7:0] next_out_mask;
  reg [7:0] next_oe_val;
  reg [7:0] next_oe_mask;
  reg [7:0] shift_val;
  reg [7:0] mov_src_val;
  reg [7:0] out_pins_mask;
  reg [7:0] out_pins_data;
  reg [7:0] set_pins_mask;
  reg [7:0] set_pins_data;
  reg       jmp_taken;

  always @(posedge clk) begin
    if (!rst_n || lane_clr) begin
      pc          <= 5'd0;
      delay_cnt   <= 4'd0;
      clkdiv_cnt  <= 16'd0;
      reg_x       <= 8'd0;
      reg_y       <= 8'd0;
      osr         <= 8'd0;
      osr_cnt     <= 4'd8;
      isr         <= 8'd0;
      isr_cnt     <= 4'd0;
      out_val     <= 8'd0;
      out_mask    <= 8'd0;
      oe_val      <= 8'd0;
      oe_mask     <= 8'd0;
      lane_tx_pop <= 1'b0;
      lane_rx_push<= 1'b0;
      lane_rx_wdata <= 8'd0;
      irq_set     <= 4'd0;
      irq_clr     <= 4'd0;
    end else begin
      lane_tx_pop  <= 1'b0;
      lane_rx_push <= 1'b0;
      irq_set      <= 4'd0;
      irq_clr      <= 4'd0;

      if (!lane_en) begin
        clkdiv_cnt <= 16'd0;
      end else begin
        if (tick)
          clkdiv_cnt <= 16'd0;
        else
          clkdiv_cnt <= clkdiv_cnt + 16'd1;

        if (tick) begin
          if (delay_cnt != 4'd0) begin
            delay_cnt <= delay_cnt - 4'd1;
          end else if (!stalled) begin
            delay_cnt <= delay_imm;
            pc        <= pc_inc;

            // Side-set applies on execution cycle
            next_out_val  = out_val;
            next_out_mask = out_mask;
            next_oe_val   = oe_val;
            next_oe_mask  = oe_mask;

            if (side_en) begin
              next_out_val[side_base]  = side_bit;
              next_out_mask[side_base] = 1'b1;
              next_oe_val[side_base]   = 1'b1;
              next_oe_mask[side_base]  = 1'b1;
            end

            case (opcode)
              // 000: JMP cond, addr
              3'b000: begin
                jmp_taken = 1'b0;
                case (payload[7:5])
                  3'd0: jmp_taken = 1'b1;
                  3'd1: jmp_taken = (reg_x == 8'd0);
                  3'd2: begin
                    jmp_taken = (reg_x != 8'd0);
                    reg_x <= reg_x - 8'd1;
                  end
                  3'd3: jmp_taken = (reg_y == 8'd0);
                  3'd4: begin
                    jmp_taken = (reg_y != 8'd0);
                    reg_y <= reg_y - 8'd1;
                  end
                  3'd5: jmp_taken = (uio_in[jmp_pin] == 1'b1);
                  3'd6: jmp_taken = (uio_in[jmp_pin] == 1'b0);
                  3'd7: jmp_taken = !osr_empty;
                endcase
                if (jmp_taken) pc <= payload[4:0];
              end

              // 001: WAIT (already checked not stalled)
              3'b001: begin
                // Condition met, advance PC
              end

              // 010: IN src, bit_cnt
              3'b010: begin
                case (payload[7:5])
                  3'd0: shift_val = ror8(uio_in, in_base) & pin_mask_n;
                  3'd1: shift_val = reg_x & pin_mask_n;
                  3'd2: shift_val = reg_y & pin_mask_n;
                  3'd3: shift_val = 8'd0;
                  3'd4: shift_val = isr & pin_mask_n;
                  3'd5: shift_val = osr & pin_mask_n;
                  default: shift_val = 8'd0;
                endcase

                if (in_right)
                  shift_val = (isr >> bit_cnt) | (shift_val << (4'd8 - bit_cnt));
                else
                  shift_val = (isr << bit_cnt) | shift_val;

                if (autopush && ((isr_cnt + bit_cnt) >= push_thresh)) begin
                  lane_rx_wdata <= shift_val;
                  lane_rx_push  <= 1'b1;
                  isr           <= 8'd0;
                  isr_cnt       <= 4'd0;
                end else begin
                  isr     <= shift_val;
                  isr_cnt <= isr_cnt + bit_cnt;
                end
              end

              // 011: OUT dst, bit_cnt
              3'b011: begin
                // Grab bits from OSR (or auto-pulled TX FIFO if empty)
                if (autopull && osr_empty) begin
                  shift_val = lane_tx_rdata;
                  lane_tx_pop <= 1'b1;
                  if (out_right) begin
                    osr <= lane_tx_rdata >> bit_cnt;
                    shift_val = lane_tx_rdata & pin_mask_n;
                  end else begin
                    osr <= lane_tx_rdata << bit_cnt;
                    shift_val = (lane_tx_rdata >> (4'd8 - bit_cnt)) & pin_mask_n;
                  end
                  osr_cnt <= bit_cnt;
                end else begin
                  if (out_right) begin
                    shift_val = osr & pin_mask_n;
                    osr <= osr >> bit_cnt;
                  end else begin
                    shift_val = (osr >> (4'd8 - bit_cnt)) & pin_mask_n;
                    osr <= osr << bit_cnt;
                  end
                  osr_cnt <= osr_cnt + bit_cnt;
                end

                case (payload[7:5])
                  3'd0: begin // PINS
                    out_pins_mask = rol8(pin_mask_n, out_base);
                    out_pins_data = rol8(shift_val, out_base);
                    next_out_val  = (next_out_val & ~out_pins_mask) | (out_pins_data & out_pins_mask);
                    next_out_mask = next_out_mask | out_pins_mask;
                  end
                  3'd1: reg_x <= shift_val;
                  3'd2: reg_y <= shift_val;
                  3'd3: ; // NULL
                  3'd4: begin // PINDIRS
                    out_pins_mask = rol8(pin_mask_n, out_base);
                    out_pins_data = rol8(shift_val, out_base);
                    next_oe_val   = (next_oe_val & ~out_pins_mask) | (out_pins_data & out_pins_mask);
                    next_oe_mask  = next_oe_mask | out_pins_mask;
                  end
                  3'd5: pc  <= shift_val[4:0];
                  3'd6: isr <= shift_val;
                  default: ;
                endcase
              end

              // 100: PUSH / PULL
              3'b100: begin
                if (!payload[7]) begin
                  // PUSH
                  if (!payload[6] || (isr_cnt >= push_thresh)) begin
                    if (!lane_rx_full) begin
                      lane_rx_wdata <= isr;
                      lane_rx_push  <= 1'b1;
                    end
                    isr     <= 8'd0;
                    isr_cnt <= 4'd0;
                  end
                end else begin
                  // PULL
                  if (!payload[6] || osr_empty) begin
                    if (!lane_tx_empty) begin
                      osr         <= lane_tx_rdata;
                      lane_tx_pop <= 1'b1;
                    end else begin
                      osr <= reg_x;
                    end
                    osr_cnt <= 4'd0;
                  end
                end
              end

              // 101: MOV dst, op, src
              3'b101: begin
                case (payload[2:0])
                  3'd0: mov_src_val = ror8(uio_in, in_base);
                  3'd1: mov_src_val = reg_x;
                  3'd2: mov_src_val = reg_y;
                  3'd3: mov_src_val = 8'd0;
                  3'd4: mov_src_val = {6'd0, !lane_rx_empty, !lane_tx_empty};
                  3'd5: mov_src_val = isr;
                  3'd6: mov_src_val = osr;
                  default: mov_src_val = 8'd0;
                endcase
                if (payload[4:3] == 2'd1) mov_src_val = ~mov_src_val;
                else if (payload[4:3] == 2'd2) mov_src_val = bitrev8(mov_src_val);

                case (payload[7:5])
                  3'd0: begin
                    out_pins_mask = rol8((out_cnt_cfg == 3'd0) ? 8'hFF : ((8'h01 << out_cnt_cfg) - 8'h01), out_base);
                    out_pins_data = rol8(mov_src_val, out_base);
                    next_out_val  = (next_out_val & ~out_pins_mask) | (out_pins_data & out_pins_mask);
                    next_out_mask = next_out_mask | out_pins_mask;
                  end
                  3'd1: reg_x <= mov_src_val;
                  3'd2: reg_y <= mov_src_val;
                  3'd3: begin
                    out_pins_mask = rol8((out_cnt_cfg == 3'd0) ? 8'hFF : ((8'h01 << out_cnt_cfg) - 8'h01), out_base);
                    out_pins_data = rol8(mov_src_val, out_base);
                    next_oe_val   = (next_oe_val & ~out_pins_mask) | (out_pins_data & out_pins_mask);
                    next_oe_mask  = next_oe_mask | out_pins_mask;
                  end
                  3'd4: pc  <= mov_src_val[4:0];
                  3'd5: begin isr <= mov_src_val; isr_cnt <= 4'd0; end
                  3'd6: begin osr <= mov_src_val; osr_cnt <= 4'd0; end
                  default: ;
                endcase
              end

              // 110: IRQ
              3'b110: begin
                if (payload[7])
                  irq_clr[payload[1:0]] <= 1'b1;
                else
                  irq_set[payload[1:0]] <= 1'b1;
              end

              // 111: SET dst, imm5
              3'b111: begin
                case (payload[7:5])
                  3'd0: begin
                    set_pins_mask = rol8(set_pin_mask_base, set_base);
                    set_pins_data = rol8({3'd0, payload[4:0]}, set_base);
                    next_out_val  = (next_out_val & ~set_pins_mask) | (set_pins_data & set_pins_mask);
                    next_out_mask = next_out_mask | set_pins_mask;
                  end
                  3'd1: reg_x <= {3'd0, payload[4:0]};
                  3'd2: reg_y <= {3'd0, payload[4:0]};
                  3'd4: begin
                    set_pins_mask = rol8(set_pin_mask_base, set_base);
                    set_pins_data = rol8({3'd0, payload[4:0]}, set_base);
                    next_oe_val   = (next_oe_val & ~set_pins_mask) | (set_pins_data & set_pins_mask);
                    next_oe_mask  = next_oe_mask | set_pins_mask;
                  end
                  default: ;
                endcase
              end
            endcase

            out_val  <= next_out_val;
            out_mask <= next_out_mask;
            oe_val   <= next_oe_val;
            oe_mask  <= next_oe_mask;
          end
        end
      end
    end
  end

endmodule
