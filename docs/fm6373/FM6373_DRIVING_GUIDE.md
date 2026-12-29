# Driving FM6373D LED matrix panels (P4-2121-64x32-16S)

Specification for a developer or coding agent adding support for this panel to a DMA-based driver
(LCD_CAM, I2S or similar). It is self-contained: sections 3 to 7 are enough to write a driver, and
section 8 gives reference code that builds the DMA frame buffer, checked on a PC.

Each claim is marked where it matters:

- **[measured]** seen on the real panels
- **[works]** this exact sequence runs on the real panels, but why each part is needed is not known
- **[inferred]** a reading of the code or results, not tested

No FM6373 datasheet was used (one has since been found:
[FM6373 datasheet, Chinese](https://github.com/user-attachments/files/23784098/FM6373.16.1.64.EPWM.LED.pdf), without
protocol or register details). The configuration sequence comes from the open-source Arduino library
[DaoDang/FM6373_LedMatrix](https://github.com/DaoDang/FM6373_LedMatrix) (MIT, commit `9f2fa88`).
Its pixel mapping was wrong for these panels and was replaced by a measured one. Everything about grayscale
and the frame format in sections 5 to 7 was measured with a serial-controlled, bit-banged test program.

## 1. Key points

1. **It is not a plain HUB75 shift-register panel.** The connector and signals are HUB75, but the chips need a
   register setup at power-up and take one **16-bit grayscale word per LED**, not one bit per pixel.
2. **8 chips per data line per panel**, each covering 16 columns x 8 rows. Two panels = 16 words per latch.
3. **Configuration must be shifted through every chip of the whole chain** before it is latched.
4. **LAT is also a command line.** The number of clocks while LAT is high selects the operation.
5. **The stream must never stop.** The chips store the pixel data, but they only light the LEDs while they
   receive clocks, latches and row addresses. Stop the stream and the panel goes dark [measured].
6. **Grayscale is done by the chip.** The word is a brightness value, most significant bit first. Full
   brightness is reached at or below `0x3C0F`. Do not use bit-plane or binary code modulation.
7. **Send 16 scan steps per frame**, steps 8-15 repeating steps 0-7, with the row address counting 0-7 [measured].
   With only 8, half of the chips' display memory keeps random power-up data, which lights up over the image.
8. **OE must pulse high on each latch clock and stay low otherwise.** Held low or held high, the panel is dark.
9. **Send the 3-clock "vsync" before each frame.** Without it, some frames are not shown.
10. **Keep resending the configuration.** Plugging a panel in while the controller runs corrupts the chips'
    registers (shifted image, wrong colours or dark). One configuration word after every frame, cycling through
    the list, makes it recover almost instantly [measured].

## 2. Tested hardware

| Item | Value |
|---|---|
| Panels | 2 x P4-2121-64x32-16S, FM6373D chips, chained: 128x32 |
| Controller | Adafruit MatrixPortal ESP32-S3 |
| Orientation | Seen from the front, controller at far left, near panel on the left, (0,0) at top-left |
| Software | PlatformIO `espressif32`, Arduino core 2.0.x, GPIO bit-banging at about 1 MHz |
| Power | 5 V, 30 A supply |

| Signal | r0 | g0 | b0 | r1 | g1 | b1 | A | B | C | D | CLK | LAT | OE |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPIO | 42 | 41 | 40 | 38 | 39 | 37 | 45 | 36 | 48 | 35 | 2 | 47 | 14 |

In this orientation **r1/g1/b1 drive the top half (rows 0-15) and r0/g0/b0 the bottom half (rows 16-31)**
[measured]. This is the reverse of the usual HUB75 convention. If the display is mounted the other way up,
rotate the coordinates by 180 degrees and leave the mapping alone.

**Everything here was tested at bit-banging speed (about 1 MHz CLK).** Nothing is known about higher clock rates.

## 3. Signal rules

- CLK idles low. Data, LAT, OE and A-D are read on the rising edge.
- Words go out most significant bit first [measured with grayscale, section 6].
- All six RGB lines are shifted in parallel: each is its own chain of `numChips` chips.
- The first word sent ends up in the **farthest** chip, the last word in the **nearest** [measured].
- Changing RGB, LAT, OE and A-D together before a clock, as one DMA sample does, works [measured at 1 MHz].

| LAT high for | Used as | Where |
|---|---|---|
| 1 clock | Latch one output's data word into all chips | Every latch in a frame |
| 3 clocks | "Vsync" (the library's name): frame start | Setup, and before every frame |
| 5 clocks | Write a configuration register | Setup only |
| 11 clocks | Command, purpose unknown | Setup only |
| 14 clocks | Command, purpose unknown | Setup only |

For the 1-clock and 5-clock cases, LAT is high during the **last** clocks of the last word of the chain.
For 3, 11 and 14, RGB is 0 and LAT is high for that many separate clocks.

## 4. Configuration at power-up [works]

Set RGB, LAT, OE, CLK and the row address to 0 and wait 100 ms. For each register word below, in order:

1. One clock with LAT low, then LAT high for 3 clocks
2. `8 * numChips` clocks, then LAT high for 11 clocks
3. `8 * numChips` clocks, then LAT high for 14 clocks
4. `8 * numChips` clocks
5. Write five words, each to all chips on all six RGB lines with a 5-clock LAT:
   `0x00AA`, `0x01AA`, **register word**, `0x0055`, `0x0155`
6. 8 clocks, then wait 10 us

```
0x020F 0x033F 0x0402 0x0507 0x0603 0x0720 0x0820 0x0900 0x0A00 0x0B00
0x0C01 0x0D01 0x0E04 0x0F01 0x10C2 0x1121 0x1201 0x17F0 0x181F 0x1900
0x1A1F 0x1B10 0x1CC1 0x1D0A 0x1E42 0x1F04 0x2008 0x2101 0x221C
```

- The high byte looks like a register address and the low byte its value [inferred].
- `0x020F` is computed as `0x0200 | (panelHeight/2 - 1)`, so it is probably the scan line count [inferred].
  It matches the 16 scan steps that each frame must send (section 5). `0x0207` with 8 steps has not been tried.
- `0x00AA/0x01AA` and `0x0055/0x0155` look like unlock and lock [inferred].
- The working driver runs the whole sequence once per panel. Since every word now reaches all chips, one pass
  is probably enough, but that has not been tested.
- The configuration can be bit-banged or sent as a one-time DMA transfer before the frame loop starts.
- **The registers do not survive a hot-plug.** Unplugging and replugging the HUB75 cable while the panel keeps
  its power gives a shifted image, wrong colours or nothing [measured]. Sending the configuration again fixes it.
  The likely cause is noise on the floating inputs that the chips take as commands [inferred]. HUB75 has no
  return line, so the controller cannot detect the plug event: keep resending the configuration (section 7).

## 5. Frame format

### Recommended frame [measured]

This is the format to stream with DMA. It was tested as one configuration (16 scan steps, row address 0-7,
all pins changing together, vsync before every frame) and looks the same as the original format.

| Part | Clocks | RGB | LAT | OE | A-D |
|---|---|---|---|---|---|
| Vsync | 1 | 0 | low | low | unchanged |
| | 3 | 0 | high | low | unchanged |
| Preamble | 12 | 0 | low | high | unchanged |
| Data: 16 scan steps x 16 outputs x `numChips` words of 16 clocks | 32,768 per panel | data | see below | see below | see below |

```
for scan = 0..15                 (steps 8-15 send the same data as 0-7)
  for output = 0..15
    for each chip, farthest first
      shift one 16-bit word, MSB first, with LAT low and OE low
      on the LAST clock of the LAST chip (the nearest):
        A-D = rowAddress, LAT high, OE high      (all in that one clock)
        rowAddress = (rowAddress + 1) % 8
```

- A-D only change on latch clocks and keep their value until the next latch, across frame boundaries.
  At the start of a frame they still hold the last latch's row, 7.
- **All 16 steps are needed.** The chips are configured for 16 scan lines (register `0x020F`) and display all of them:
  each row shows lines n and n + 8 in turn. Lines that are never written show random power-up data [measured with DMA].
- There is one latch per output: 16 per scan step, so **256 latches per frame**, one every `16 * numChips`
  clocks. The row address advances on every latch, not on every scan step: it runs 0-7 twice per scan step.
- Tying A-D to `scan`, as in a normal HUB75 driver, does not match the working code.
- The D line stays low. Whether the panel needs it at all was not checked.
- Frame length for two panels: 4 + 12 + 65,536 = **65,552 clocks**.

### Original frame [works]

The upstream library sends 16 scan steps and counts the row address 0-15, with OE taken high just before the
latch clock and low just after it, and no vsync. That also works, but frames can be skipped (section 7).

## 6. Grayscale [measured]

Each LED gets its own 16-bit word, sent most significant bit first. The chip turns it into brightness itself.

| Finding | Evidence |
|---|---|
| Every bit has an effect, the most significant bit first | One bit set per LED: bits 15-6 fade gradually, bits 5-0 are dim |
| Brightness rises with the value, consistent with linear | `ramp`, `word 0400` and side-by-side halving tests; not measured with a light meter [inferred linear] |
| Full brightness is reached at or below `0x3C0F` | `3C0F`, `3FFF`, `7FFF` and `FFFF` look the same. `1FFF` is still brighter than `0FFF` |
| Low values flicker | `0x0010` flickers, `0x0040` slightly, `0x0080` and up are steady |
| The flicker does not depend on frame rate | Same at 14.7 and 29.4 frames/s. It gets worse only with gaps in the stream |

- **Usable range:** `0x0080` (darkest steady) to `0x3C0F` (full brightness), about 120:1. Where exactly between
  `0x2000` and `0x3C0F` brightness stops rising was not measured. `0x3C0F` is what the upstream library sends as
  "on", so it is a safe maximum.
- **Mapping 8-bit colour:** use a lookup table, 0 maps to 0 and 1-255 map onto the usable range with gamma about
  2.2 (`buildLut` in section 8). Lower `maxWord` to dim the whole display.
- **Brightness register:** a current-gain register probably exists, but which one is unknown. Dimming through the
  table works without it, at the cost of dark shades.
- Only white and the eight on/off colours were tested. Each channel is assumed to behave the same.
- The old library's word layout (planes in bits 13-10 and 3-0, so "on" = `0x3C0F`) has no meaning for the chip.
  It was a 4-level scheme that never used different values.

## 7. Stream behaviour [measured]

| Test | Result | Rule |
|---|---|---|
| Stop sending frames for 10 s | Dark until frames resume | Stream continuously. A looping DMA descriptor chain fits |
| Wait 100 ms or 500 ms between frames | More flicker, then a rapid flash | No gaps between frames |
| 8 scan steps instead of 16 | Same image, but only because 16-step frames had been sent since power-up. From a cold start, random bright pixels cover the image | Use 16 |
| Row address 0-7 instead of 0-15 | Same image | Use 0-7 |
| All pins change together before each clock | Same image, no ghosting seen | DMA samples work at 1 MHz |
| OE held low | Dark | OE must pulse |
| OE held high | Dark, a brief flicker on the top line | OE must pulse |
| Moving bar, one column per frame, no vsync | Bar straight, but skips columns | No tearing, but frames are lost |
| Same with vsync before every frame | Bar moves through every column | Send vsync every frame |
| One configuration word after every frame, cycling | Very slight flicker. A replugged panel recovers almost instantly | Do this (below) |
| Full configuration once a second | Visible off/on blink every second. A replugged panel recovers | Avoid |

- **Bit-banged refresh:** 68 ms per frame (14.7 frames/s) with 16 scan steps, 34 ms with 8. Even at 16, the
  image is steady, because the row address cycles many times per frame.
- **No tearing was seen**, but the test only changed the image between whole frames. With DMA, use two frame
  buffers and swap them at a frame boundary [inferred].

### Configuration refresh [measured with bit-banging]

After each frame, send one word of the section 4 list with the full section 4 sequence (steps 1 to 6),
then move to the next word, wrapping after the last. `buildConfigBlock` in section 8 produces it as DMA samples:
1,701 clocks for two panels, about 3% of a frame. All 29 words go out every 29 frames.

- The slight flicker probably comes from the time without latches while the word is sent. At bit-banging speed this
  is about 2 ms per frame; a faster DMA clock shortens it in proportion [inferred].
- If it is still visible, send a word every few frames instead. Recovery after a replug is then slower.
- The DMA layout can be a frame buffer with a configuration slot at its end: either rewrite the slot's
  1,280 data samples for the next word at each buffer swap, or keep 29 prebuilt blocks and relink the
  descriptor that follows the frame.
- The bit-banged version waits 10 us after each word with the clock stopped. `buildConfigBlock` can pad with
  idle clocks instead (`padSamples`); whether the chips need the pause at all is not known.

## 8. Reference implementation

Builds one frame as an array of 16-bit DMA samples, one per CLK, in the recommended format.
The array holds scan steps 0-7 once. **Stream all of it, then stream it again from sample 16** (`HEADER_SAMPLES`) for
steps 8-15. With DMA descriptors this needs no second copy.
Grayscale comes from an 8-bit RGB frame buffer through a gamma table. Adapt the bit positions to your bus.

```cpp
#include <stdint.h>
#include <stddef.h>
#include <math.h>

// One DMA sample per CLK. Adapt the bit positions to your bus.
// CLK itself is generated by the peripheral; data must be stable at its rising edge.
enum : uint16_t {
  R0 = 1 << 0, G0 = 1 << 1, B0 = 1 << 2,   // bottom half (rows 16-31)
  R1 = 1 << 3, G1 = 1 << 4, B1 = 1 << 5,   // top half (rows 0-15)
  ROW_SHIFT = 6,                           // A..D = bits 6..9
  LAT = 1 << 10, OE = 1 << 11,
};

constexpr int PANELS = 2, PANEL_W = 64, H = 32, HALF = H / 2;
constexpr int CHIPS_PER_PANEL = 8, CHIPS = PANELS * CHIPS_PER_PANEL;
constexpr int W = PANELS * PANEL_W;
constexpr int SCAN = 8;                                  // stored scan steps, streamed twice; row address 0..7
constexpr int HEADER_SAMPLES = 4 + 12;                   // vsync and preamble, streamed once per frame
constexpr int FRAME_SAMPLES = HEADER_SAMPLES + SCAN * 16 * CHIPS * 16;   // 32,784 stored for two panels

uint8_t  fb[H][W][3];              // 8-bit R, G, B per pixel
uint16_t lut[256];                 // 8-bit value -> 16-bit chip word

// minWord: darkest steady level. maxWord: full brightness; lower it to dim.
void buildLut(float gamma = 2.2f, uint16_t minWord = 0x0080, uint16_t maxWord = 0x3C0F) {
  lut[0] = 0;
  for (int v = 1; v < 256; v++)
    lut[v] = minWord + (uint16_t)((maxWord - minWord) * powf(v / 255.0f, gamma) + 0.5f);
}

// Fills s[0 .. FRAME_SAMPLES-1]. Stream s[0 ..], then s[HEADER_SAMPLES ..] again, and frames back to back with no gap.
size_t buildFrame(uint16_t *s) {
  size_t n = 0;
  uint16_t row = (SCAN - 1) << ROW_SHIFT;  // A-D as the previous frame left them

  s[n++] = row;                            // vsync: 1 clock LAT low,
  for (int i = 0; i < 3; i++) s[n++] = row | LAT;   // then 3 clocks LAT high
  for (int i = 0; i < 12; i++) s[n++] = row | OE;   // preamble: 12 clocks OE high

  int next = 0;
  for (int scan = 0; scan < SCAN; scan++)
    for (int out = 0; out < 16; out++)
      for (int p = CHIPS - 1; p >= 0; p--) {         // farthest chip first
        int q = p % CHIPS_PER_PANEL;
        int x = (p / CHIPS_PER_PANEL) * PANEL_W + (q % 4) * 16 + (15 - out);
        int y = (q < 4 ? 8 : 0) + (8 - scan) % 8;
        uint16_t t[3], b[3];
        for (int c = 0; c < 3; c++) { t[c] = lut[fb[y][x][c]]; b[c] = lut[fb[y + HALF][x][c]]; }

        for (int bit = 15; bit >= 0; bit--) {        // MSB first
          uint16_t v = ((b[0] >> bit) & 1) * R0 | ((b[1] >> bit) & 1) * G0 | ((b[2] >> bit) & 1) * B0
                     | ((t[0] >> bit) & 1) * R1 | ((t[1] >> bit) & 1) * G1 | ((t[2] >> bit) & 1) * B1;
          if (p == 0 && bit == 0) {                  // last clock of the last chip: latch
            row = next << ROW_SHIFT;
            next = (next + 1) % SCAN;
            s[n++] = v | row | LAT | OE;
          } else {
            s[n++] = v | row;
          }
        }
      }
  return n;
}

// One configuration word as DMA samples, to append after a frame (one word per frame,
// cycling through the power-up list). Same sequence as the bit-banged writeConfigWord().
// `row` = the A-D value the frame left (7 << ROW_SHIFT). OE stays low.
// padSamples replaces the bit-banged 10 us pause with idle clocks (untested, see section 10).
constexpr int CONFIG_SAMPLES = 4 + 3 * 8 * CHIPS + 11 + 14 + 5 * 16 * CHIPS + 8;   // 1,701

size_t buildConfigBlock(uint16_t *s, uint16_t word, uint16_t row, int padSamples = 0) {
  const uint16_t ALL = R0 | G0 | B0 | R1 | G1 | B1;
  size_t n = 0;
  auto clocks  = [&](int k) { while (k--) s[n++] = row; };
  auto latches = [&](int k) { while (k--) s[n++] = row | LAT; };
  auto toAll   = [&](uint16_t w) {            // same word into every chip, LAT on the last 5 clocks
    for (int chip = 0; chip < CHIPS; chip++)
      for (int bit = 15; bit >= 0; bit--)
        s[n++] = row | (((w >> bit) & 1) ? ALL : 0) | ((chip == CHIPS - 1 && bit < 5) ? LAT : 0);
  };
  clocks(1);         latches(3);              // vsync
  clocks(8 * CHIPS); latches(11);
  clocks(8 * CHIPS); latches(14);
  clocks(8 * CHIPS);
  toAll(0x00AA); toAll(0x01AA); toAll(word); toAll(0x0055); toAll(0x0155);
  clocks(8 + padSamples);
  return n;
}

// The power-up list (section 4). The first word is 0x0200 | (scan lines - 1).
const uint16_t CONFIG_WORDS[] = {
  0x020F, 0x033F, 0x0402, 0x0507, 0x0603, 0x0720, 0x0820, 0x0900, 0x0A00, 0x0B00,
  0x0C01, 0x0D01, 0x0E04, 0x0F01, 0x10C2, 0x1121, 0x1201, 0x17F0, 0x181F, 0x1900,
  0x1A1F, 0x1B10, 0x1CC1, 0x1D0A, 0x1E42, 0x1F04, 0x2008, 0x2101, 0x221C };
constexpr int CONFIG_COUNT = sizeof(CONFIG_WORDS) / sizeof(CONFIG_WORDS[0]);    // 29
```

### Memory

32,784 samples x 2 bytes = **about 64 KB per frame** for two panels, 128 KB with double buffering,
plus 1,701 samples (3.4 KB) for the configuration block. Streaming the 8 stored scan steps twice takes no extra memory.
Rebuilding only changed regions is possible, since each pixel maps to one fixed 16-clock word.

**Compared with BCM on a conventional HUB75 panel of the same size (128x32, 1/16 scan), this takes about twice
the memory of 8-bit BCM.** Both use one 16-bit DMA sample per clock. The BCM figures assume the higher bit planes
are repeated through DMA descriptors rather than copied, as `ESP32-HUB75-MatrixPanel-DMA` does.

| Method | DMA samples per frame | One buffer | Double buffered |
|---|---|---|---|
| BCM, 6-bit colour | 16 rows x 128 x 6 = 12,288 | 24 KB | 48 KB |
| BCM, 8-bit colour | 16 rows x 128 x 8 = 16,384 | 32 KB | 64 KB |
| BCM, 10-bit colour | 20,480 | 40 KB | 80 KB |
| **FM6373** | 32,768 + 16 (vsync, preamble) | **64 KB** | **128 KB** |

- Each sample carries one bit for two pixels' R, G and B, so a pixel pair costs one clock per colour bit.
  The FM6373 always takes 16, whatever depth is used: the same as 16-bit BCM.
- With full brightness at `0x3C0F`, bits 15 and 14 are always 0, but they still have to be clocked out.
- 8-bit samples are not enough: the bus needs 11 signals (6 RGB, LAT, OE, A-C; D stays low).
- In return, the frame length does not depend on colour depth, there is no refresh-rate trade-off, and the
  CPU only touches changed pixels plus one configuration word per frame. BCM is not an option on these chips
  anyway, since they are not plain shift registers.

To save memory:

- **Single buffer (64 KB):** update the DMA buffer in place while it streams. At worst one frame shows a mix of
  old and new pixels, a few milliseconds at DMA speed, which is hard to see with text and graphics [inferred, untested].
- **No separate frame buffer:** write each pixel straight into its 16 samples through the gamma table. The 12 KB
  RGB buffer in the code above is optional.
- **PSRAM:** the ESP32-S3 LCD_CAM can stream from PSRAM, at a bandwidth cost. See the PSRAM boot issue in
  section 11 for this board's Arduino core.

**What was checked:** on a PC, the output has the right length, 131 LAT and 140 OE clocks, latches every
256 clocks, the row address sequence 0-7 at latches and unchanged between them, every pixel mapped to
exactly one word, and the 9 points of section 9 that apply to the 8 stored scan steps, for both halves. The sequence was
compared by reading with the test program's single-edge mode, which ran on the panels with these settings.
`buildConfigBlock` was compared sample by sample with the bit-banged `writeConfigWord()` for all 29 words: identical.
This code itself has not run on the panels.

## 9. Pixel mapping [measured]

Chain position `p`: 0 = chip nearest the controller. `q = p % 8` is the chip within its panel.

```
panel  = p / 8
x      = panel * 64 + (q % 4) * 16 + (15 - output)
row    = (q < 4 ? 8 : 0) + (8 - scan) % 8        // row within the half, scan = 0..7
y      = row          for r1/g1/b1 (top half)
y      = row + 16     for r0/g0/b0 (bottom half)
```

- Chips 0-3 cover the lower 8 rows of each half and chips 4-7 the upper 8, both left to right.
- Columns run backwards inside a chip.
- "16S" in the panel name did not translate into 16 distinct rows per chip.

Check a new implementation against these points. Each is one lit data word. The last two were measured with
the original 16-step frame and show that steps 8-15 repeat steps 0-7:

| p | output | scan | Lit by r1/g1/b1 | Lit by r0/g0/b0 |
|---|---|---|---|---|
| 0 | 0 | 0 | (15, 8) | (15, 24) |
| 1 | 0 | 0 | (31, 8) | (31, 24) |
| 7 | 0 | 0 | (63, 0) | (63, 16) |
| 8 | 0 | 0 | (79, 8) | (79, 24) |
| 0 | 7 | 0 | (8, 8) | (8, 24) |
| 0 | 8 | 0 | (7, 8) | (7, 24) |
| 0 | 15 | 0 | (0, 8) | (0, 24) |
| 0 | 0 | 1 | (15, 15) | (15, 31) |
| 0 | 0 | 7 | (15, 9) | (15, 25) |
| 0 | 0 | 8 | (15, 8) | (15, 24) |
| 0 | 0 | 15 | (15, 9) | (15, 25) |

## 10. Open questions

These need the DMA hardware to answer.

- **Maximum clock rate.** Only about 1 MHz was tested. Increase it step by step and watch for wrong pixels.
- **Ghosting at speed.** At 1 MHz, changing all pins on one clock edge showed none. At higher rates, LAT, OE and
  A-D may need a clock of setup before the latch.
- **Darkest steady level at the final rate.** Measured as `0x0080` at 15-30 frames/s. Repeat with `cmp 0040 0000`
  style tests once DMA runs.
- **Where brightness stops rising** between `0x2000` and `0x3C0F`, and whether it is linear (a light meter would tell).
- **Brightness register.** Probably one of the configuration registers; unknown which.
- **Scan count register.** Whether `0x0207` instead of `0x020F` allows an 8-step frame.
- **Vsync position.** Whether vsync must come before the preamble or could replace it.
- **Configuration refresh through DMA.** The idle-clock padding instead of the 10 us pause, and whether the
  refresh flicker disappears at the final clock rate.
- **Other sizes.** Only two 64x32 panels were tested. The mapping extends to more panels by formula only.

## 11. Lessons from bring-up

| Symptom | Cause found |
|---|---|
| Fill and clear work, but single pixels land in the wrong place or appear twice | Wrong chip count or mapping. A full-screen fill hides mapping errors |
| Far panel shows a shifted copy of the near panel | Too few words per latch: the code assumed 4 chips per panel, not 8 |
| Config never correctly reached the far panel | Config words were shifted through one panel's chips, not the whole chain |
| Odd pink or red lines | Wrong pins, plus an out-of-bounds read when 8 chips were used with the old 4-chip mapping |
| All brightness tests look the same in photos | Phone cameras saturate on LEDs. Judge brightness by eye, side by side |

**For a different panel variant, measure before writing the mapping.** Build a probe that sends zeros everywhere
except one word, chosen by chip position, output and scan step. Use different colours on the two RGB groups, so one
command shows both halves. The 11 points in section 9 were enough here. Then confirm with a full row, a full
column and text. Upstream reports three chained panels working with 4 chips per panel, so other variants probably exist.

### ESP32-S3 specifics

- **PSRAM crash at boot.** With Arduino core 2.0.x on this board, PSRAM startup can crash the chip before
  `setup()`, depending on code layout. The board then drops into its UF2 bootloader (`MATRXS3BOOT` drive, no serial
  port). The fix used was `build_unflags = -DBOARD_HAS_PSRAM`. This is unrelated to the FM6373.
- **Keep bit-banged refresh code in IRAM.** The upstream author did this to avoid timing disturbances from flash
  cache misses. Keep direct GPIO register access in free functions marked `noinline`: in C++ member functions placed
  in IRAM, upstream hit the linker error `dangerous relocation: l32r`.
- **Never block the main loop** when bit-banging from it. Read serial input without waiting.
