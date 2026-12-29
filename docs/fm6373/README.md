# FM6373 source documents

What the [FM6373 driver](../FM6373.md) is based on.

| File | Content | Origin |
|---|---|---|
| [FM6373_DRIVING_GUIDE.md](FM6373_DRIVING_GUIDE.md) | Frame format, pixel mapping and grayscale, measured on P4-2121-64x32-16S panels at about 1 MHz. **The driver follows this.** | Measured for this driver |
| [FM6373_DP32019B_128x64_registers.xlsx](FM6373_DP32019B_128x64_registers.xlsx) | Register words captured from a commercial controller on a 128x64 panel | [rpi-rgb-led-matrix #1866](https://github.com/hzeller/rpi-rgb-led-matrix/issues/1866) |
| [FM6373_LedMatrix_LICENSE.txt](FM6373_LedMatrix_LICENSE.txt) | License of the library the register table comes from | [DaoDang/FM6373_LedMatrix](https://github.com/DaoDang/FM6373_LedMatrix) |

## Linked, not copied

- [FM6373 datasheet](https://github.com/user-attachments/files/23784098/FM6373.16.1.64.EPWM.LED.pdf) (S&CIC2604, version
  1.0, Chinese, 10 pages): pins, electrical limits and signal timing. No protocol or register map.
- [DP3264S datasheet](https://github.com/user-attachments/files/25688276/DP3264S_EN_translated.pdf) (English machine
  translation). A similar chip whose datasheet does describe the protocol. Its pages say copying is forbidden.
- [hub75-pwm-esp signal specification](https://github.com/danbrun/hub75-pwm-esp/blob/HEAD/FM6373_SIGNAL_SPEC.md),
  [DMD_STM32](https://github.com/board707/DMD_STM32),
  [rpi-rgb-led-matrix_pwm_experiment](https://github.com/kingdo9/rpi-rgb-led-matrix_pwm_experiment) and
  [ESP32-PWM-MatrixPanel-DMA](https://github.com/mrcodetastic/ESP32-PWM-MatrixPanel-DMA): working drivers for other
  FM6373 panels. They are GPL-licensed, so no code from them is used in this MIT-licensed library.

## What they add to the driving guide

The guide was written without a datasheet. These documents answer some of its open questions. Statements about the
DP3264S are assumed, not proven, to hold for the FM6373.

- **OE is a row-change signal.** The FM6373 datasheet has no OE pin but a `SWITCH` pin ("line change signal"). In the
  DP3264S its rising edge starts a row, a 12-clock pulse marks the first row of a display group, and every other row
  gets a 4-clock pulse. That explains why OE must pulse, and why the guide's frame starts with 12 clocks of OE. The
  guide's 1-clock pulses also work at 1 MHz.
- **Clock rate.** The FM6373 needs 3 ns of data setup, 4 ns of data hold, 7 ns of setup and hold on LAT, and a LAT
  pulse of at least 15 ns. No maximum clock is given; the DP3264S allows 25 MHz. Other FM6373 drivers run at 5 to 12 MHz.
- **Address lead.** The other drivers change the row address about 16 clocks before the row pulse and use a period of
  112 or 128 clocks per row. One 64x32 panel gives 128.
- **Current gain is register 0x1C.** Bit 7 selects the range and bits 6-0 the gain, 22% to 200% in total. The driver
  leaves it at the working value, `0xC1`.
- **Register 0x02 is the scan count minus one** in the DP3264S, and only the low 14 bits of a grayscale word count.
