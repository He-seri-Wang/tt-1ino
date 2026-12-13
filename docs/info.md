<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

**TinyCord** is a compact 1×1-tile iterative **CORDIC DSP coprocessor** accessible over a standard 8N1 UART interface. It computes trigonometric, polar, and division operations in 16-bit signed fixed-point (Q15) **without any hardware multipliers** — using only shift, add, and subtract operations.

### Supported Operations

| Opcode | Mode | Inputs `(x, y, z)` | Outputs `(ox, oy)` | Typical Error |
| :---: | :--- | :--- | :--- | :--- |
| `0x01` | **ROT** (Circular Rotation) | 16-bit signed `x, y`, angle `z` in `[-π, π)` | `(x·cos z - y·sin z, x·sin z + y·cos z)` | ≤ 6 LSB |
| `0x02` | **VEC** (Circular Vectoring) | 16-bit signed `x, y` (all 4 quadrants) | `(hypot(x, y), atan2(y, x))` | mag ≤ 3 LSB, ang ≤ 6 LSB |
| `0x03` | **DIV** (Signed Division) | denominator `x ≠ 0`, numerator `y` (`|y| < |x|`) | `(y / x, 0)` | 0 LSB (exact Q15 round) |

- **Fixed-point format**: 16-bit two's-complement Q15 (`1.0 ≈ 32767`, `-1.0 = -32768`). Angles are scaled so `π = 32768` (`π/2 = 16384`, `π/4 = 8192`). All outputs saturate to `[-32768, 32767]`.
- **Architecture**:
  - Bit-serial 18-bit signed shift-register datapath (`cx`, `cy`, `cz`) with three 1-bit full adders/subtractors and 1-bit shift-tap muxes, plus a half-duplex UART sharing a single baud counter and shift register (~13,900 µm², comfortably fits 1×1 IHP SG13CMOS5L tile).
  - Full-circle `[-π, π)` support via quadrant folding in `C_PREP` (ROT folds `|z| ≥ π/2`; VEC pre-rotates `x < 0` by `±90°`; DIV normalizes `x ≥ 0`).
  - 16 iterations in `C_ITER` (18 clock cycles/iteration): circular CORDIC for ROT/VEC, non-restoring binary division with exact remainder-sign rounding for DIV.
  - Multiplier-free gain compensation (`1/K ≈ 0.607253`) using a 6-pass bit-serial CSD schedule (`2⁻¹ + 2⁻³ - 2⁻⁶ - 2⁻⁹ - 2⁻¹² + 2⁻¹⁴`) reusing the same shift-tap muxes and 1-bit adders.

### UART Protocol (8N1, Big-Endian 16-bit Words)

- **Request (7 bytes)**: `OP`, `x_hi`, `x_lo`, `y_hi`, `y_lo`, `z_hi`, `z_lo`
  - Unrecognized header bytes (outside `0x01..0x03`) are ignored so the parser resynchronizes automatically.
- **Response (5 bytes)**: `0x06` (ACK), `ox_hi`, `ox_lo`, `oy_hi`, `oy_lo`

### Baud Rate Selection (`ui[1:0]` at 50 MHz)

| `ui[1:0]` | `div16` | Effective Baud @ 50 MHz | Notes |
| :---: | :---: | :---: | :--- |
| `00` | 27 | 115,741 (+0.47%) | Default 115,200 baud |
| `01` | 14 | 223,214 | ~230,400 baud |
| `10` | 7 | 446,429 | ~460,800 baud |
| `11` | 2 | 1,562,500 | High-speed UART mode |

## How to test

1. Configure the Tiny Tapeout demo board clock to **50 MHz** (`tt.clock_project_PWM(50e6)`), leave `ui[1:0] = 2'b00` (115,200 baud 8N1), and connect to the RP2040 USB-serial bridge (`ui[3]` = RX, `uo[4]` = TX).
2. Send a 7-byte command frame and read the 5-byte response. For example, in Python with `pyserial`:

```python
import struct, math, serial

ser = serial.Serial("/dev/ttyACM0", 115200, timeout=1)

def cordic(op, x, y, z=0):
    ser.write(struct.pack(">Bhhh", op, x, y, z))
    ack, ox, oy = struct.unpack(">Bhh", ser.read(5))
    assert ack == 0x06
    return ox, oy

# cos(45°), sin(45°) scaled by 32767
cx, cy = cordic(0x01, 32767, 0, 8192)
print("cos45, sin45:", cx / 32767, cy / 32767)

# hypot(12000, 16000) == 20000, atan2(16000, 12000)
mag, ang = cordic(0x02, 12000, 16000)
print("mag:", mag, "deg:", ang * 180.0 / 32768.0)

# 16384 / 32767 == 0.500015
q, _ = cordic(0x03, 32767, 16384)
print("quotient:", q / 32768.0)
```

3. Observe `uo[1:0]` for the last executed opcode (`1=ROT`, `2=VEC`, `3=DIV`), `uo[2]` toggling once per completed transaction, and `uo[3]` asserting high while busy.

## External hardware

None required beyond the standard Tiny Tapeout demo board (uses the onboard RP2040 USB-UART bridge on `ui[3]` / `uo[4]` and onboard LEDs on `uo[3:0]`).
