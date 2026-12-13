/*
 * TinyCord: compact 1-tile iterative CORDIC DSP coprocessor.
 *
 *   - OP 0x01 ROT: (x, y, z) -> (x*cos z - y*sin z, x*sin z + y*cos z)
 *   - OP 0x02 VEC: (x, y)    -> (sqrt(x^2+y^2), atan2(y, x))
 *   - OP 0x03 DIV: x = denominator, y = numerator -> (y/x, 0),
 *     requires x != 0 and |y| < |x| (|quotient| < 1)
 *
 * Fixed point: 16-bit signed Q15 (1.0 == 32768, full scale +/-32767).
 * Angles: 16-bit signed, pi == 32768 (range [-pi, pi)).
 * Gain compensation (1/K = 0.607253) uses 6-cycle sequential CSD shift-add
 * reusing the existing barrel shifters and accumulators - zero multipliers.
 *
 * UART frame (8N1, big-endian 16-bit words):
 *   send: OP, x_hi, x_lo, y_hi, y_lo, z_hi, z_lo   (7 bytes)
 *   recv: ACK(0x06), x_hi, x_lo, y_hi, y_lo        (5 bytes)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tcc_cordic (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx_valid,
    input  wire [7:0] rx_data,
    input  wire       tx_busy,
    output reg        tx_load,
    output reg  [7:0] tx_data,
    output wire       busy,
    output wire [1:0] op_echo
);

  localparam signed [17:0] PI      = 18'sd32768;
  localparam signed [17:0] HALF_PI = 18'sd16384;
  localparam signed [17:0] MAX_S16 = 18'sd32767;
  localparam signed [17:0] MIN_S16 = -18'sd32768;

  // Frame receive states
  localparam [2:0] F_HDR = 3'd0, F_XH = 3'd1, F_XL = 3'd2,
                   F_YH  = 3'd3, F_YL = 3'd4, F_ZH = 3'd5, F_ZL = 3'd6;

  // Compute / TX FSM states
  localparam [2:0] C_IDLE  = 3'd0,
                   C_PREP  = 3'd1,
                   C_ITER  = 3'd2,
                   C_POSTX = 3'd3,
                   C_POSTY = 3'd4,
                   C_TX    = 3'd5;

  reg [2:0]         fst;
  reg [1:0]         op;          // 1=ROT, 2=VEC, 3=DIV
  reg [2:0]         cst;
  reg signed [17:0] cx, cy, cz;  // shared RX buffer, datapath, and TX buffer
  reg [3:0]         it;
  reg [2:0]         tx_phase;
  reg               tx_pending;

  assign busy    = (cst != C_IDLE);
  assign op_echo = op;

  // atan(2^-i) / pi * 32768 (14-bit unsigned, range 0..8192)
  function [13:0] atan_lut;
    input [3:0] idx;
    begin
      case (idx)
        4'd0:    atan_lut = 14'd8192;
        4'd1:    atan_lut = 14'd4836;
        4'd2:    atan_lut = 14'd2555;
        4'd3:    atan_lut = 14'd1297;
        4'd4:    atan_lut = 14'd651;
        4'd5:    atan_lut = 14'd326;
        4'd6:    atan_lut = 14'd163;
        4'd7:    atan_lut = 14'd81;
        4'd8:    atan_lut = 14'd41;
        4'd9:    atan_lut = 14'd20;
        4'd10:   atan_lut = 14'd10;
        4'd11:   atan_lut = 14'd5;
        4'd12:   atan_lut = 14'd3;
        4'd13:   atan_lut = 14'd1;
        4'd14:   atan_lut = 14'd1;
        default: atan_lut = 14'd0;
      endcase
    end
  endfunction

  // Saturate 18-bit signed value to 16-bit signed range [-32768, 32767]
  function signed [17:0] sat16;
    input signed [17:0] v;
    begin
      if (v > MAX_S16)      sat16 = MAX_S16;
      else if (v < MIN_S16) sat16 = MIN_S16;
      else                  sat16 = v;
    end
  endfunction

  // 6-term CSD schedule for 1/K = 0.607253:
  //   +2^-1 + 2^-3 - 2^-6 - 2^-9 - 2^-12 + 2^-14 = 0.607239
  reg [3:0] csd_sh;
  always @(*) begin
    case (it[2:0])
      3'd0:    csd_sh = 4'd1;
      3'd1:    csd_sh = 4'd3;
      3'd2:    csd_sh = 4'd6;
      3'd3:    csd_sh = 4'd9;
      3'd4:    csd_sh = 4'd12;
      default: csd_sh = 4'd14;
    endcase
  end
  wire csd_sub = (it[2:0] == 3'd2) || (it[2:0] == 3'd3) || (it[2:0] == 3'd4);

  // Sign-extended 16-bit inputs captured in cx/cy/cz[15:0]
  wire signed [17:0] ix_ext   = $signed({{2{cx[15]}}, cx[15:0]});
  wire signed [17:0] iy_ext   = $signed({{2{cy[15]}}, cy[15:0]});
  wire signed [17:0] iz_ext   = $signed({{2{cz[15]}}, cz[15:0]});

  // Shared barrel shifters and step constants
  wire [3:0]         sh_amt   = (cst == C_ITER) ? it : csd_sh;
  wire signed [17:0] x_sh     = cx >>> sh_amt;
  wire signed [17:0] y_sh     = cy >>> sh_amt;
  wire signed [17:0] atan_ext = $signed({4'b0000, atan_lut(it)});
  wire signed [17:0] dz       = 18'sd32768 >>> it;
  wire signed [17:0] cy_x2    = $signed({cy[16:0], 1'b0});

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fst        <= F_HDR;
      op         <= 2'd0;
      cst        <= C_IDLE;
      cx         <= 18'sd0;
      cy         <= 18'sd0;
      cz         <= 18'sd0;
      it         <= 4'd0;
      tx_phase   <= 3'd0;
      tx_pending <= 1'b0;
      tx_load    <= 1'b0;
      tx_data    <= 8'h00;
    end else begin
      tx_load <= 1'b0;

      case (cst)
        C_IDLE: begin
          if (rx_valid) begin
            case (fst)
              F_HDR: begin
                if (rx_data >= 8'h01 && rx_data <= 8'h03) begin
                  op  <= rx_data[1:0];
                  fst <= F_XH;
                end
              end
              F_XH: begin cx[15:8] <= rx_data; fst <= F_XL; end
              F_XL: begin cx[7:0]  <= rx_data; fst <= F_YH; end
              F_YH: begin cy[15:8] <= rx_data; fst <= F_YL; end
              F_YL: begin cy[7:0]  <= rx_data; fst <= F_ZH; end
              F_ZH: begin cz[15:8] <= rx_data; fst <= F_ZL; end
              F_ZL: begin
                cz[7:0] <= rx_data;
                fst     <= F_HDR;
                cst     <= C_PREP;
              end
              default: fst <= F_HDR;
            endcase
          end
        end

        C_PREP: begin
          it  <= 4'd0;
          cst <= C_ITER;
          if (op == 2'd1) begin
            // ROT: fold z into [-pi/2, pi/2)
            if (iz_ext >= HALF_PI) begin
              cx <= -ix_ext;
              cy <= -iy_ext;
              cz <= iz_ext - PI;
            end else if (iz_ext < -HALF_PI) begin
              cx <= -ix_ext;
              cy <= -iy_ext;
              cz <= iz_ext + PI;
            end else begin
              cx <= ix_ext;
              cy <= iy_ext;
              cz <= iz_ext;
            end
          end else if (op == 2'd2) begin
            // VEC: pre-rotate +/-90 deg when x < 0 so cx >= 0
            if (cx[15]) begin
              if (!cy[15]) begin
                cx <= iy_ext;
                cy <= -ix_ext;
                cz <= HALF_PI;
              end else begin
                cx <= -iy_ext;
                cy <= ix_ext;
                cz <= -HALF_PI;
              end
            end else begin
              cx <= ix_ext;
              cy <= iy_ext;
              cz <= 18'sd0;
            end
          end else begin
            // DIV: normalize denominator cx >= 0
            if (cx[15]) begin
              cx <= -ix_ext;
              cy <= -iy_ext;
            end else begin
              cx <= ix_ext;
              cy <= iy_ext;
            end
            cz <= 18'sd0;
          end
        end

        C_ITER: begin
          if (op == 2'd1) begin
            // Circular rotation: drive cz -> 0
            cx <= cz[17] ? (cx + y_sh) : (cx - y_sh);
            cy <= cz[17] ? (cy - x_sh) : (cy + x_sh);
            cz <= (it == 4'd15) ? 18'sd0
                                : (cz[17] ? (cz + atan_ext) : (cz - atan_ext));
          end else if (op == 2'd2) begin
            // Circular vectoring: drive cy -> 0, accumulate angle in cz
            cx <= cy[17] ? (cx - y_sh) : (cx + y_sh);
            cy <= (it == 4'd15) ? 18'sd0
                                : (cy[17] ? (cy + x_sh) : (cy - x_sh));
            cz <= cy[17] ? (cz - atan_ext) : (cz + atan_ext);
          end else begin
            // Non-restoring binary division: cx constant, cy = remainder, cz = 2*q
            cy <= cy[17] ? (cy_x2 + cx) : (cy_x2 - cx);
            cz <= cy[17] ? (cz - dz)    : (cz + dz);
          end

          if (it == 4'd15) begin
            it  <= 4'd0;
            cst <= C_POSTX;
          end else begin
            it <= it + 4'd1;
          end
        end

        C_POSTX: begin
          if (op == 2'd3) begin
            // DIV: exact nearest-integer rounding using remainder sign cy[17]
            cx       <= sat16(cy[17] ? (cz >>> 1) : ((cz + 18'sd1) >>> 1));
            cy       <= 18'sd0;
            tx_phase <= 3'd0;
            cst      <= C_TX;
          end else if (op == 2'd2) begin
            // VEC: gain-compensate magnitude cx using cy as CSD accumulator
            if (it == 4'd5) begin
              cx       <= sat16(cy + x_sh);
              cy       <= sat16(cz);
              it       <= 4'd0;
              tx_phase <= 3'd0;
              cst      <= C_TX;
            end else begin
              cy <= csd_sub ? (cy - x_sh) : (cy + x_sh);
              it <= it + 4'd1;
            end
          end else begin
            // ROT: gain-compensate cx using cz as CSD accumulator
            if (it == 4'd5) begin
              cx  <= sat16(cz + x_sh);
              cz  <= 18'sd0;
              it  <= 4'd0;
              cst <= C_POSTY;
            end else begin
              cz <= csd_sub ? (cz - x_sh) : (cz + x_sh);
              it <= it + 4'd1;
            end
          end
        end

        C_POSTY: begin
          // ROT: gain-compensate cy using cz as CSD accumulator
          if (it == 4'd5) begin
            cy       <= sat16(cz + y_sh);
            it       <= 4'd0;
            tx_phase <= 3'd0;
            cst      <= C_TX;
          end else begin
            cz <= csd_sub ? (cz - y_sh) : (cz + y_sh);
            it <= it + 4'd1;
          end
        end

        C_TX: begin
          // Stream 5 bytes: ACK(0x06), ox_hi, ox_lo, oy_hi, oy_lo
          if (tx_pending && !tx_busy && !tx_load) begin
            tx_pending <= 1'b0;
            if (tx_phase == 3'd4) begin
              cst      <= C_IDLE;
              tx_phase <= 3'd0;
            end else begin
              tx_phase <= tx_phase + 3'd1;
            end
          end else if (!tx_pending && !tx_busy) begin
            tx_load    <= 1'b1;
            tx_pending <= 1'b1;
            case (tx_phase)
              3'd0:    tx_data <= 8'h06;
              3'd1:    tx_data <= cx[15:8];
              3'd2:    tx_data <= cx[7:0];
              3'd3:    tx_data <= cy[15:8];
              default: tx_data <= cy[7:0];
            endcase
          end
        end

        default: cst <= C_IDLE;
      endcase
    end
  end

endmodule

`default_nettype wire
