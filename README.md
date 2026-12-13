![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# TinyCord — 1-Tile Iterative CORDIC DSP Coprocessor

- [Read the full project datasheet](docs/info.md)

**TinyCord** (`tt_um_hewang_cordic`) is a single-tile (`1x1`) multiplier-free CORDIC DSP coprocessor targeting Tiny Tapeout (**TTIHP27a**, IHP SG13CMOS5L) with a standard 8N1 UART host interface.

## Features

- **OP `0x01` (ROT)**: Full-circle `[-π, π)` vector rotation (`cos`/`sin` and 2D rotation) in Q15 fixed-point
- **OP `0x02` (VEC)**: 4-quadrant vectoring (`hypot(x, y)` magnitude + `atan2(y, x)`) with output saturation
- **OP `0x03` (DIV)**: Exact nearest-integer rounded Q15 signed division (`y / x` for `|y| < |x|`)
- **Multiplier-free & ultra-compact**: Bit-serial 18-bit shift-register datapath (~13.9k µm² in IHP SG13CMOS5L, ~958 standard cells) with 6-pass CSD gain compensation (`1/K ≈ 0.607253`) and half-duplex UART
- **Zero external hardware**: Connects directly to the Tiny Tapeout demo board RP2040 USB-serial pins (`ui[3]` RX, `uo[4]` TX) at 115,200 baud @ 50 MHz (plus 230.4k / 460.8k / 1.56M baud presets on `ui[1:0]`)

## Local Simulation

```bash
cd test
make SIM=icarus
python -m cocotb_tools.check_results results.xml
```

All 5 cocotb test cases (`test_uart_115200`, `test_rotation`, `test_vectoring`, `test_division`, `test_frame_sync`) are black-box pin-level tests compatible with both RTL and gate-level simulation (`GATES=yes`).
