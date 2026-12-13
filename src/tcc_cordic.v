/*
 * TinyCord: ultra-compact 1-tile bit-serial CORDIC DSP coprocessor.
 *
 * Bit-serial 18-bit shift-register datapath (cx, cy, cz) with three 1-bit
 * full adders/subtractors and 1-bit tap muxes for arithmetic right shift.
 * Zero multipliers, zero barrel shifters, zero 18-bit adders/comparators.
 *
 *   - OP 0x01 ROT: (x, y, z) -> (x*cos z - y*sin z, x*sin z + y*cos z)
 *   - OP 0x02 VEC: (x, y)    -> (sqrt(x^2+y^2), atan2(y, x))
 *   - OP 0x03 DIV: x = denominator, y = numerator -> (y/x, 0), |y| < |x|
 *
 * UART frame (8N1, big-endian 16-bit signed Q15 words, pi == 32768):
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
    output wire       tx_load,
    output reg  [7:0] tx_data,
    output wire       busy,
    output wire [1:0] op_echo
);

  localparam signed [17:0] HALF_PI = 18'sd16384;
  localparam signed [17:0] MAX_S16 = 18'sd32767;
  localparam signed [17:0] MIN_S16 = -18'sd32768;

  // Frame receive states (reused as TX byte counter 0..5 in C_TX)
  localparam [2:0] F_HDR = 3'd0, F_XH = 3'd1, F_XL = 3'd2,
                   F_YH  = 3'd3, F_YL = 3'd4, F_ZH = 3'd5, F_ZL = 3'd6;

  // Compute / TX FSM states
  localparam [2:0] C_IDLE  = 3'd0,
                   C_PREP  = 3'd1,
                   C_ITER  = 3'd2,
                   C_POSTX = 3'd3,
                   C_POSTY = 3'd4,
                   C_SAT   = 3'd5,
                   C_TX    = 3'd6;

  reg [2:0]         fst;
  reg [1:0]         op;          // 1=ROT, 2=VEC, 3=DIV
  reg [2:0]         cst;
  reg signed [17:0] cx, cy, cz;  // 18-bit serial shift registers
  reg [4:0]         b_cnt;       // bit index 0..17 within serial pass
  reg [3:0]         it;          // iteration 0..15 / CSD step 0..5
  reg               sx, sy, sz;  // latched initial signs at b_cnt==0
  reg               c_x, c_y, c_z; // 1-bit serial adder carries
  reg               prev_y;      // 1-bit delay for 2*cy in DIV

  assign busy    = (cst != C_IDLE);
  assign op_echo = op;

  // Combinational TX handshake & mux
  assign tx_load = (cst == C_TX) && !tx_busy && (fst != 3'd5);

  always @(*) begin
    case (fst)
      3'd0:    tx_data = 8'h06;
      3'd1:    tx_data = cx[15:8];
      3'd2:    tx_data = cx[7:0];
      3'd3:    tx_data = cy[15:8];
      default: tx_data = cy[7:0];
    endcase
  end

  // atan(2^-i) / pi * 32768 (14-bit unsigned, 0..8192)
  reg [13:0] atan_v;
  always @(*) begin
    case (it)
      4'd0:    atan_v = 14'd8192;
      4'd1:    atan_v = 14'd4836;
      4'd2:    atan_v = 14'd2555;
      4'd3:    atan_v = 14'd1297;
      4'd4:    atan_v = 14'd651;
      4'd5:    atan_v = 14'd326;
      4'd6:    atan_v = 14'd163;
      4'd7:    atan_v = 14'd81;
      4'd8:    atan_v = 14'd41;
      4'd9:    atan_v = 14'd20;
      4'd10:   atan_v = 14'd10;
      4'd11:   atan_v = 14'd5;
      4'd12:   atan_v = 14'd3;
      4'd13:   atan_v = 14'd1;
      4'd14:   atan_v = 14'd1;
      default: atan_v = 14'd0;
    endcase
  end
  wire atan_bit = (b_cnt < 5'd14) ? atan_v[b_cnt[3:0]] : 1'b0;

  // 6-term CSD schedule for 1/K = 0.607253: +1, +3, -6, -9, -12, +14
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

  // Bit-serial arithmetic right-shift tap (1-bit 16:1 mux per operand)
  wire       b0       = (b_cnt == 5'd0);
  wire       cur_sx   = b0 ? cx[17] : sx;
  wire       cur_sy   = b0 ? cy[17] : sy;
  wire       cur_sz   = b0 ? cz[17] : sz;
  wire [3:0] sh_amt   = (cst == C_ITER) ? it : csd_sh;
  wire [5:0] tap_sum  = {1'b0, b_cnt} + {2'b00, sh_amt};
  wire [15:0] cx_tap  = cx[15:0];
  wire [15:0] cy_tap  = cy[15:0];
  wire       x_sh_bit = (tap_sum >= 6'd17) ? cur_sx : cx_tap[sh_amt];
  wire       y_sh_bit = (tap_sum >= 6'd17) ? cur_sy : cy_tap[sh_amt];
  wire       dz_bit   = (b_cnt == {1'b0, (4'd15 - it)});

  // Three 1-bit serial full adders/subtractors
  reg ax, bx, sub_x;
  reg ay, by, sub_y;
  reg az, bz, sub_z;

  always @(*) begin
    ax = 1'b0; bx = 1'b0; sub_x = 1'b0;
    ay = 1'b0; by = 1'b0; sub_y = 1'b0;
    az = 1'b0; bz = 1'b0; sub_z = 1'b0;
    case (cst)
      C_PREP: begin
        if (op == 2'd2) begin
          // VEC x<0 pre-rotation: if y>=0: (y, -x), else (-y, x)
          bx    = cy[0];
          sub_x = cur_sy;
          by    = cx[0];
          sub_y = !cur_sy;
        end else begin
          // ROT fold or DIV x<0: (-x, -y)
          bx    = cx[0];
          sub_x = 1'b1;
          by    = cy[0];
          sub_y = 1'b1;
        end
      end
      C_ITER: begin
        if (op == 2'd1) begin
          ax = cx[0]; bx = y_sh_bit; sub_x = !cur_sz;
          ay = cy[0]; by = x_sh_bit; sub_y =  cur_sz;
          az = cz[0]; bz = atan_bit; sub_z = !cur_sz;
        end else if (op == 2'd2) begin
          ax = cx[0]; bx = y_sh_bit; sub_x =  cur_sy;
          ay = cy[0]; by = x_sh_bit; sub_y = !cur_sy;
          az = cz[0]; bz = atan_bit; sub_z =  cur_sy;
        end else begin
          // DIV: cy <= 2*cy +/- cx, cz <= cz -/+ dz
          ay = b0 ? 1'b0 : prev_y; by = cx[0];  sub_y = !cur_sy;
          az = cz[0];              bz = dz_bit; sub_z =  cur_sy;
        end
      end
      C_POSTX: begin
        if (op == 2'd3) begin
          // DIV exact rounding: cz + (!cur_sy)
          az = cz[0]; bz = b0 && !cur_sy; sub_z = 1'b0;
        end else if (op == 2'd2) begin
          // VEC gain comp: cy <= cy +/- (cx >>> csd_sh)
          ay = cy[0]; by = x_sh_bit; sub_y = csd_sub;
        end else begin
          // ROT X gain comp: cz <= cz +/- (cx >>> csd_sh)
          az = cz[0]; bz = x_sh_bit; sub_z = csd_sub;
        end
      end
      C_POSTY: begin
        // ROT Y gain comp: cz <= cz +/- (cy >>> csd_sh)
        az = cz[0]; bz = y_sh_bit; sub_z = csd_sub;
      end
      default: begin end
    endcase
  end

  wire cin_x = b0 ? sub_x : c_x;
  wire cin_y = b0 ? sub_y : c_y;
  wire cin_z = b0 ? sub_z : c_z;

  wire [1:0] fa_x = {1'b0, ax} + {1'b0, bx ^ sub_x} + {1'b0, cin_x};
  wire [1:0] fa_y = {1'b0, ay} + {1'b0, by ^ sub_y} + {1'b0, cin_y};
  wire [1:0] fa_z = {1'b0, az} + {1'b0, bz ^ sub_z} + {1'b0, cin_z};

  // Single shared 3-gate saturation helper (used in C_SAT)
  // Selects which register is being saturated into cx or cy
  wire signed [17:0] sat_src =
      (op == 2'd3)              ? (cz >>> 1) :
      (op == 2'd2 && it == 4'd0) ? cy :
      cz;
  wire [2:0]         sat_top = sat_src[17:15];
  wire signed [17:0] sat_val =
      (!sat_top[2] && (sat_top[1] | sat_top[0]))  ? MAX_S16 :
      ( sat_top[2] && !(sat_top[1] & sat_top[0])) ? MIN_S16 :
      sat_src;

  wire rot_fold = cz[15] ^ cz[14];
  wire pass_end = (b_cnt == 5'd17);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fst    <= F_HDR;
      op     <= 2'd0;
      cst    <= C_IDLE;
      cx     <= 18'sd0;
      cy     <= 18'sd0;
      cz     <= 18'sd0;
      b_cnt  <= 5'd0;
      it     <= 4'd0;
      sx     <= 1'b0;
      sy     <= 1'b0;
      sz     <= 1'b0;
      c_x    <= 1'b0;
      c_y    <= 1'b0;
      c_z    <= 1'b0;
      prev_y <= 1'b0;
    end else begin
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
              F_XH: begin cx[17:8] <= {{2{rx_data[7]}}, rx_data}; fst <= F_XL; end
              F_XL: begin cx[7:0]  <= rx_data;                    fst <= F_YH; end
              F_YH: begin cy[17:8] <= {{2{rx_data[7]}}, rx_data}; fst <= F_YL; end
              F_YL: begin cy[7:0]  <= rx_data;                    fst <= F_ZH; end
              F_ZH: begin cz[17:8] <= {{2{rx_data[7]}}, rx_data}; fst <= F_ZL; end
              F_ZL: begin
                cz[7:0] <= rx_data;
                fst     <= F_HDR;
                b_cnt   <= 5'd0;
                it      <= 4'd0;
                cst     <= C_PREP;
              end
              default: fst <= F_HDR;
            endcase
          end
        end

        C_PREP: begin
          if (b0 && ((op == 2'd1 && !rot_fold) || (op != 2'd1 && !cx[17]))) begin
            // No pre-rotation / negation needed
            if (op != 2'd1) cz <= 18'sd0;
            cst <= C_ITER;
          end else begin
            if (b0) begin
              sx <= cx[17];
              sy <= cy[17];
              sz <= cz[17];
              if (op == 2'd1) cz <= $signed({{3{~cz[15]}}, cz[14:0]});
            end
            cx  <= $signed({fa_x[0], cx[17:1]});
            cy  <= $signed({fa_y[0], cy[17:1]});
            c_x <= fa_x[1];
            c_y <= fa_y[1];
            if (pass_end) begin
              if (op == 2'd2)      cz <= cur_sy ? -HALF_PI : HALF_PI;
              else if (op == 2'd3) cz <= 18'sd0;
              b_cnt <= 5'd0;
              cst   <= C_ITER;
            end else begin
              b_cnt <= b_cnt + 5'd1;
            end
          end
        end

        C_ITER: begin
          if (b0) begin
            sx <= cx[17];
            sy <= cy[17];
            sz <= cz[17];
          end
          prev_y <= cy[0];

          if (op == 2'd3) begin
            cx  <= $signed({cx[0], cx[17:1]});  // rotate unchanged
            cy  <= $signed({fa_y[0], cy[17:1]});
            cz  <= $signed({fa_z[0], cz[17:1]});
            c_y <= fa_y[1];
            c_z <= fa_z[1];
          end else begin
            cx  <= $signed({fa_x[0], cx[17:1]});
            cy  <= $signed({(op == 2'd2 && it == 4'd15) ? 1'b0 : fa_y[0], cy[17:1]});
            cz  <= $signed({(op == 2'd1 && it == 4'd15) ? 1'b0 : fa_z[0], cz[17:1]});
            c_x <= fa_x[1];
            c_y <= fa_y[1];
            c_z <= fa_z[1];
          end

          if (pass_end) begin
            b_cnt <= 5'd0;
            if (it == 4'd15) begin
              it  <= 4'd0;
              cst <= C_POSTX;
            end else begin
              it <= it + 4'd1;
            end
          end else begin
            b_cnt <= b_cnt + 5'd1;
          end
        end

        C_POSTX: begin
          if (b0) begin
            sx <= cx[17];
            sy <= cy[17];
            sz <= cz[17];
          end

          if (op == 2'd3) begin
            // DIV rounding pass: cz <= cz + (!cur_sy)
            cz  <= $signed({fa_z[0], cz[17:1]});
            c_z <= fa_z[1];
            if (pass_end) begin
              b_cnt <= 5'd0;
              it    <= 4'd0;
              cst   <= C_SAT;
            end else begin
              b_cnt <= b_cnt + 5'd1;
            end
          end else begin
            // ROT/VEC CSD gain comp of cx (6 passes: it = 0..5)
            cx <= $signed({cx[0], cx[17:1]});
            if (op == 2'd2) begin
              cy  <= $signed({fa_y[0], cy[17:1]});
              c_y <= fa_y[1];
            end else begin
              cz  <= $signed({fa_z[0], cz[17:1]});
              c_z <= fa_z[1];
            end
            if (pass_end) begin
              b_cnt <= 5'd0;
              if (it == 4'd5) begin
                it  <= 4'd0;
                cst <= C_SAT;
              end else begin
                it <= it + 4'd1;
              end
            end else begin
              b_cnt <= b_cnt + 5'd1;
            end
          end
        end

        C_POSTY: begin
          // ROT CSD gain comp of cy (6 passes: it = 0..5)
          if (b0) begin
            sy <= cy[17];
          end
          cy  <= $signed({cy[0], cy[17:1]});
          cz  <= $signed({fa_z[0], cz[17:1]});
          c_z <= fa_z[1];
          if (pass_end) begin
            b_cnt <= 5'd0;
            if (it == 4'd5) begin
              it  <= 4'd1;  // tell C_SAT to write cy and finish
              cst <= C_SAT;
            end else begin
              it <= it + 4'd1;
            end
          end else begin
            b_cnt <= b_cnt + 5'd1;
          end
        end

        C_SAT: begin
          if (op == 2'd3) begin
            cx  <= sat_val;
            cy  <= 18'sd0;
            fst <= 3'd0;
            cst <= C_TX;
          end else if (op == 2'd2) begin
            if (it == 4'd0) begin
              cx <= sat_val;  // saturated magnitude from cy
              it <= 4'd1;
            end else begin
              cy  <= sat_val; // saturated angle from cz
              it  <= 4'd0;
              fst <= 3'd0;
              cst <= C_TX;
            end
          end else begin
            if (it == 4'd0) begin
              cx  <= sat_val; // saturated ROT X from cz
              cz  <= 18'sd0;
              cst <= C_POSTY;
            end else begin
              cy  <= sat_val; // saturated ROT Y from cz
              it  <= 4'd0;
              fst <= 3'd0;
              cst <= C_TX;
            end
          end
        end

        C_TX: begin
          if (!tx_busy) begin
            if (fst == 3'd5) begin
              fst <= F_HDR;
              cst <= C_IDLE;
            end else begin
              fst <= fst + 3'd1;
            end
          end
        end

        default: cst <= C_IDLE;
      endcase
    end
  end

endmodule

`default_nettype wire
