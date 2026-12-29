// SPDX-FileCopyrightText: 2026 MacDap Inc.
// SPDX-License-Identifier: MIT
//
// @file fm6373_frame.h
// @brief FM6373 frame format: DMA samples, configuration words and descriptor rings
//
// The FM6373 is not a BCM shift register. Each chip stores one 16-bit grayscale word per
// LED and generates the PWM itself, while CLK keeps running and OE pulses once per row
// change. One DMA sample is one CLK. See docs/FM6373.md and docs/fm6373/ for the protocol.
//
// The register values come from https://github.com/DaoDang/FM6373_LedMatrix (MIT,
// Copyright (c) 2026 Dao Dang).
//
// No ESP-IDF dependency: test/host/fm6373_test.cpp runs this code on a PC.

#pragma once

#include "hub75_config.h"
#include "../../color/color_lut.h"
#include <cstddef>
#include <cstdint>

// Clocks OE stays high at each row change, ending on the latch clock
#ifndef HUB75_FM6373_OE_CLOCKS
#ifdef CONFIG_HUB75_FM6373_OE_CLOCKS
#define HUB75_FM6373_OE_CLOCKS CONFIG_HUB75_FM6373_OE_CLOCKS
#else
#define HUB75_FM6373_OE_CLOCKS 1
#endif
#endif

// Clocks the row address changes ahead of the latch clock
#ifndef HUB75_FM6373_ROW_LEAD_CLOCKS
#ifdef CONFIG_HUB75_FM6373_ROW_LEAD_CLOCKS
#define HUB75_FM6373_ROW_LEAD_CLOCKS CONFIG_HUB75_FM6373_ROW_LEAD_CLOCKS
#else
#define HUB75_FM6373_ROW_LEAD_CLOCKS 0
#endif
#endif

namespace hub75 {
namespace fm6373 {

// Bus bits, as routed by GdmaDma::configure_gpio()
constexpr uint16_t UPPER_R = 1 << 0;
constexpr uint16_t UPPER_G = 1 << 1;
constexpr uint16_t UPPER_B = 1 << 2;
constexpr int LOWER_SHIFT = 3;  // R2/G2/B2 follow R1/G1/B1
constexpr uint16_t UPPER_RGB = UPPER_R | UPPER_G | UPPER_B;
constexpr uint16_t ALL_RGB = UPPER_RGB | (UPPER_RGB << LOWER_SHIFT);
constexpr int ROW_SHIFT = 6;
constexpr uint16_t LAT = 1 << 11;
constexpr uint16_t OE = 1 << 12;

constexpr uint16_t PANEL_HEIGHT = 32;
constexpr int SCAN_STEPS = 8;
// Register 0x02 sets 16 scan lines, so the chips display 16 lines of their memory: each row shows
// lines n and n + 8. Both must be written, or the second shows random power-up data. The DMA
// plays the same 8 steps twice.
constexpr int SCAN_PASSES = PANEL_HEIGHT / 2 / SCAN_STEPS;
constexpr int OUTPUTS = 16;  // Per chip
constexpr int WORD_BITS = 16;
constexpr size_t HEADER_SAMPLES = 4 + 12;  // Vsync, then the 12-clock OE pulse that starts a display group

// Row address on the bus between frames: the last latch's row
constexpr uint16_t IDLE_ROW = (SCAN_STEPS - 1) << ROW_SHIFT;

static_assert(HUB75_FM6373_OE_CLOCKS >= 1 && HUB75_FM6373_OE_CLOCKS <= 8, "FM6373 OE pulse must be 1-8 clocks");
static_assert(HUB75_FM6373_ROW_LEAD_CLOCKS >= 0 && HUB75_FM6373_ROW_LEAD_CLOCKS <= 16,
              "FM6373 row address lead must be 0-16 clocks");

// Register writes: address in the high byte, value in the low byte
constexpr uint16_t CONFIG_WORDS[] = {
    0x0200 | (PANEL_HEIGHT / 2 - 1),
    0x033F,
    0x0402,
    0x0507,
    0x0603,
    0x0720,
    0x0820,
    0x0900,
    0x0A00,
    0x0B00,
    0x0C01,
    0x0D01,
    0x0E04,
    0x0F01,
    0x10C2,
    0x1121,
    0x1201,
    0x17F0,
    0x181F,
    0x1900,
    0x1A1F,
    0x1B10,
    0x1CC1,  // Current gain
    0x1D0A,
    0x1E42,
    0x1F04,
    0x2008,
    0x2101,
    0x221C,
};
constexpr size_t CONFIG_COUNT = sizeof(CONFIG_WORDS) / sizeof(CONFIG_WORDS[0]);

// ============================================================================
// Geometry
// ============================================================================

// Each panel half is two bands of 8 rows. The shift chain runs through the lower band's
// chips (rows 8-15), then the upper band's (rows 0-7), farthest from the controller first.
struct Geometry {
  uint16_t panel_width;
  uint16_t panels;  // In the whole chain

  constexpr size_t chips_per_band() const { return panel_width / OUTPUTS; }
  constexpr size_t chips() const { return size_t{panels} * chips_per_band() * 2; }
  constexpr size_t latch_period() const { return chips() * WORD_BITS; }
  constexpr size_t words() const { return SCAN_STEPS * OUTPUTS * chips(); }  // Each holds an upper and a lower LED
  constexpr size_t frame_samples() const { return words() * WORD_BITS; }     // In memory: one pass, without the header
  constexpr size_t sent_samples() const { return HEADER_SAMPLES + SCAN_PASSES * frame_samples(); }
};

struct WordPosition {
  size_t word;  // Index in shift order
  bool lower;   // On R2/G2/B2
};

// Where a pixel's word goes. x runs along the whole chain, x = 0 farthest from the
// controller, as in the other backends; y is 0-31.
inline constexpr WordPosition locate(const Geometry &g, uint16_t x, uint16_t y) {
  const bool lower = y >= PANEL_HEIGHT / 2;
  const unsigned row = y % (PANEL_HEIGHT / 2);
  const size_t scan = (row + 1) % SCAN_STEPS;
  const size_t output = x % OUTPUTS;
  const size_t panel = x / g.panel_width;
  const size_t band_chip = (x % g.panel_width) / OUTPUTS;
  const size_t chip =
      panel * g.chips_per_band() * 2 + (row < SCAN_STEPS ? g.chips_per_band() : 0) + band_chip;  // Shift order
  return {(scan * OUTPUTS + output) * g.chips() + chip, lower};
}

// ============================================================================
// Grayscale
// ============================================================================

constexpr uint16_t MIN_WORD = 0x0080;   // Darkest level that does not flicker
constexpr uint16_t FULL_WORD = 0x3C0F;  // Full brightness

// The chip takes 16-bit levels, so use the finest curve whatever HUB75_BIT_DEPTH is
#if HUB75_GAMMA_MODE == 0
static constexpr auto CURVE = generate_linear_lut<12>();
#elif HUB75_GAMMA_MODE == 1
static constexpr auto CURVE = generate_cie1931_lut<12>();
#else
static constexpr auto CURVE = generate_gamma22_lut<12>();
#endif

// Fill the 8-bit value -> grayscale word table. level: display brightness, 0.0 (off) to 1.0
inline void build_lut(uint16_t (&lut)[256], float level) {
  const uint32_t range = level > 0.0f ? static_cast<uint32_t>((FULL_WORD - MIN_WORD) * level) : 0;
  lut[0] = 0;
  for (int v = 1; v < 256; v++) {
    lut[v] = level > 0.0f ? static_cast<uint16_t>(MIN_WORD + (range * CURVE[v] + 2047) / 4095) : 0;
  }
}

// ============================================================================
// Frame samples
// ============================================================================

// Fill s[0 .. HEADER_SAMPLES-1] with what starts every frame
inline void build_header(uint16_t *s) {
  *s++ = IDLE_ROW;
  for (int i = 0; i < 3; i++) {
    *s++ = IDLE_ROW | LAT;
  }
  for (int i = 0; i < 12; i++) {
    *s++ = IDLE_ROW | OE;
  }
}

// Fill s[0 .. frame_samples()-1] with a black frame: every control line, RGB = 0
inline void build_blank_frame(const Geometry &g, uint16_t *s) {
  uint16_t row = IDLE_ROW;

  // The row address advances on every latch, not on every scan step
  const size_t last = g.latch_period() - 1;
  for (int latch = 0; latch < SCAN_STEPS * OUTPUTS; latch++) {
    for (size_t clock = 0; clock <= last; clock++) {
      const size_t remaining = last - clock;
      if (remaining == HUB75_FM6373_ROW_LEAD_CLOCKS) {
        row = (latch % SCAN_STEPS) << ROW_SHIFT;
      }
      *s++ = row | (remaining < HUB75_FM6373_OE_CLOCKS ? OE : 0) | (remaining == 0 ? LAT : 0);
    }
  }
}

// Write one LED's grayscale words into a frame, most significant bit first
__attribute__((always_inline)) inline void write_word(uint16_t *frame, WordPosition pos, uint16_t r, uint16_t g,
                                                      uint16_t b) {
  uint16_t *s = frame + pos.word * WORD_BITS;
  const int shift = pos.lower ? LOWER_SHIFT : 0;
  const uint16_t keep = ~(UPPER_RGB << shift);
  for (int bit = WORD_BITS - 1; bit >= 0; bit--) {
    const uint16_t rgb = ((r >> bit) & 1) | (((g >> bit) & 1) << 1) | (((b >> bit) & 1) << 2);
    *s = (*s & keep) | (rgb << shift);
    s++;
  }
}

// ============================================================================
// Configuration block: prefix, one register word, suffix
// ============================================================================

constexpr size_t config_prefix_samples(const Geometry &g) {
  return 4 + 3 * 8 * g.chips() + 11 + 14 + 2 * g.latch_period();
}
constexpr size_t config_word_samples(const Geometry &g) { return g.latch_period(); }
constexpr size_t config_suffix_samples(const Geometry &g, size_t idle_clocks) {
  return 2 * g.latch_period() + 8 + idle_clocks;
}

inline uint16_t *append_clocks(uint16_t *s, size_t count, uint16_t bits = 0) {
  while (count-- > 0) {
    *s++ = IDLE_ROW | bits;
  }
  return s;
}

// The same word into `count` clocks' worth of chips, on all six lanes. latch: LAT high on the last 5 clocks
inline uint16_t *append_word(uint16_t *s, size_t count, uint16_t word, bool latch) {
  for (size_t remaining = count; remaining-- > 0;) {
    const bool set = (word >> (remaining % WORD_BITS)) & 1;
    *s++ = IDLE_ROW | (set ? ALL_RGB : 0) | (latch && remaining < 5 ? LAT : 0);
  }
  return s;
}

// Every panel of the chain gets the same samples, except for the latch in the last one. So a
// register word is stored as one panel without the latch, then one panel with it, and the DMA
// repeats the first.
constexpr size_t word_panel_samples(const Geometry &g) { return g.latch_period() / g.panels; }
constexpr size_t word_block_samples(const Geometry &g) { return 2 * word_panel_samples(g); }

inline void build_config_word(const Geometry &g, uint16_t *s, uint16_t word) {
  s = append_word(s, word_panel_samples(g), word, false);
  append_word(s, word_panel_samples(g), word, true);
}

inline void build_config_prefix(const Geometry &g, uint16_t *s) {
  s = append_clocks(s, 1);
  s = append_clocks(s, 3, LAT);
  s = append_clocks(s, 8 * g.chips());
  s = append_clocks(s, 11, LAT);
  s = append_clocks(s, 8 * g.chips());
  s = append_clocks(s, 14, LAT);
  s = append_clocks(s, 8 * g.chips());
  s = append_word(s, g.latch_period(), 0x00AA, true);  // Unlock
  append_word(s, g.latch_period(), 0x01AA, true);
}

inline void build_config_suffix(const Geometry &g, uint16_t *s, size_t idle_clocks) {
  s = append_word(s, g.latch_period(), 0x0055, true);  // Lock
  s = append_word(s, g.latch_period(), 0x0155, true);
  append_clocks(s, 8 + idle_clocks);
}

// The samples every ring shares
struct SharedBlocks {
  uint16_t *header;  // HEADER_SAMPLES
  uint16_t *prefix;
  uint16_t *words;  // CONFIG_COUNT blocks of word_block_samples()
  uint16_t *suffix;
  size_t idle_clocks;
};

// ============================================================================
// Descriptor rings (Desc: dma_descriptor_t)
// ============================================================================
//
// One ring per frame buffer: the frame followed by one configuration word, once for each
// word. The hardware loops through it, so the registers are refreshed (a panel plugged in
// while running recovers) with no CPU work.

// The frame may be in PSRAM. The DMA then needs every descriptor's address and length to be a
// multiple of its burst size, so frames are split at multiples of the largest one. Everything
// else has odd lengths and stays in internal RAM.
constexpr size_t DMA_BURST_BYTES = 64;
constexpr size_t MAX_DESC_SAMPLES = 4095 / DMA_BURST_BYTES * DMA_BURST_BYTES / sizeof(uint16_t);

constexpr size_t descriptors_for(size_t samples) { return (samples + MAX_DESC_SAMPLES - 1) / MAX_DESC_SAMPLES; }
constexpr size_t config_descriptors(const Geometry &g, size_t idle_clocks) {
  return descriptors_for(config_prefix_samples(g)) + g.panels * descriptors_for(word_panel_samples(g)) +
         descriptors_for(config_suffix_samples(g, idle_clocks));
}
// Descriptors of one frame and its configuration word
constexpr size_t ring_segment_descriptors(const Geometry &g, size_t idle_clocks) {
  return descriptors_for(HEADER_SAMPLES) + SCAN_PASSES * descriptors_for(g.frame_samples()) +
         config_descriptors(g, idle_clocks);
}

// Append samples as descriptors, each linked to the one after it. Returns the next free descriptor.
template<typename Desc> Desc *append_descriptors(Desc *d, uint16_t *samples, size_t count) {
  while (count > 0) {
    const size_t n = count < MAX_DESC_SAMPLES ? count : MAX_DESC_SAMPLES;
    d->dw0.size = n * sizeof(uint16_t);
    d->dw0.length = n * sizeof(uint16_t);
    d->dw0.suc_eof = 0;
    d->dw0.owner = 1;  // DMA
    d->buffer = samples;
    d->next = d + 1;
    d++;
    samples += n;
    count -= n;
  }
  return d;
}

template<typename Desc> Desc *append_config(Desc *d, const Geometry &g, const SharedBlocks &shared, size_t word_index) {
  d = append_descriptors(d, shared.prefix, config_prefix_samples(g));
  uint16_t *word = shared.words + word_index * word_block_samples(g);
  for (int panel = 1; panel < g.panels; panel++) {
    d = append_descriptors(d, word, word_panel_samples(g));
  }
  d = append_descriptors(d, word + word_panel_samples(g), word_panel_samples(g));
  return append_descriptors(d, shared.suffix, config_suffix_samples(g, shared.idle_clocks));
}

template<typename Desc> void build_ring(Desc *ring, const Geometry &g, uint16_t *frame, const SharedBlocks &shared) {
  Desc *d = ring;
  for (size_t i = 0; i < CONFIG_COUNT; i++) {
    d = append_descriptors(d, shared.header, HEADER_SAMPLES);
    for (int pass = 0; pass < SCAN_PASSES; pass++) {
      d = append_descriptors(d, frame, g.frame_samples());
    }
    d = append_config(d, g, shared, i);
  }
  (d - 1)->next = ring;
}

// The whole configuration once, then on to `then`
template<typename Desc> void build_power_up(Desc *list, const Geometry &g, const SharedBlocks &shared, Desc *then) {
  Desc *d = list;
  for (size_t i = 0; i < CONFIG_COUNT; i++) {
    d = append_config(d, g, shared, i);
  }
  (d - 1)->next = then;
}

// Point the end of every segment of `from` at the following segment of `to`. With from == to
// this closes the ring. Used while the DMA runs: it moves over at the next frame boundary.
template<typename Desc> void link_segments(Desc *from, Desc *to, size_t segment) {
  for (size_t i = 0; i < CONFIG_COUNT; i++) {
    from[(i + 1) * segment - 1].next = &to[((i + 1) % CONFIG_COUNT) * segment];
  }
}

}  // namespace fm6373
}  // namespace hub75
