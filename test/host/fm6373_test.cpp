// Host test of the FM6373 frame format (fm6373_frame.h). The expected samples come from the reference code in section 8
// of docs/fm6373/FM6373_DRIVING_GUIDE.md, which was derived from a driver running on real panels. The guide looks at
// the panels upside down compared with this library (its x = 0 is the chip nearest the controller), so its display is
// ours rotated by 180 degrees. The descriptor rings are then replayed the way the DMA reads them. Run: make check.
#include <cstdio>
#include <vector>

#include "panels/panel_layout.h"
#include "panels/rotation.h"
#include "platforms/gdma/fm6373_frame.h"

using namespace hub75;

namespace guide {  // Section 8, with the panel count as a variable and grayscale words as input

enum : uint16_t {
  R0 = 1 << 0,
  G0 = 1 << 1,
  B0 = 1 << 2,
  R1 = 1 << 3,
  G1 = 1 << 4,
  B1 = 1 << 5,
  ROW_SHIFT = 6,
  LAT = 1 << 11,  // Bits 10 and 11 in the guide; bit 10 is row address E on our bus
  OE = 1 << 12,
};
constexpr int PANEL_W = 64, HALF = 16, CHIPS_PER_PANEL = 8, SCAN = 8;

template<typename Pixel> std::vector<uint16_t> frame(int panels, Pixel pixel) {
  const int CHIPS = panels * CHIPS_PER_PANEL;
  std::vector<uint16_t> s;
  uint16_t row = (SCAN - 1) << ROW_SHIFT;
  s.push_back(row);
  for (int i = 0; i < 3; i++)
    s.push_back(row | LAT);
  for (int i = 0; i < 12; i++)
    s.push_back(row | OE);
  int next = 0;
  for (int scan = 0; scan < SCAN; scan++)
    for (int out = 0; out < 16; out++)
      for (int p = CHIPS - 1; p >= 0; p--) {
        int q = p % CHIPS_PER_PANEL;
        int x = (p / CHIPS_PER_PANEL) * PANEL_W + (q % 4) * 16 + (15 - out);
        int y = (q < 4 ? 8 : 0) + (8 - scan) % 8;
        uint16_t t[3], b[3];
        for (int c = 0; c < 3; c++) {
          t[c] = pixel(x, y, c);
          b[c] = pixel(x, y + HALF, c);
        }
        for (int bit = 15; bit >= 0; bit--) {
          uint16_t v = ((b[0] >> bit) & 1) * R0 | ((b[1] >> bit) & 1) * G0 | ((b[2] >> bit) & 1) * B0 |
                       ((t[0] >> bit) & 1) * R1 | ((t[1] >> bit) & 1) * G1 | ((t[2] >> bit) & 1) * B1;
          if (p == 0 && bit == 0) {
            row = next << ROW_SHIFT;
            next = (next + 1) % SCAN;
            s.push_back(v | row | LAT | OE);
          } else {
            s.push_back(v | row);
          }
        }
      }
  return s;
}

std::vector<uint16_t> config_block(int panels, uint16_t word, int pad) {
  const int CHIPS = panels * CHIPS_PER_PANEL;
  const uint16_t ALL = R0 | G0 | B0 | R1 | G1 | B1, row = 7 << ROW_SHIFT;
  std::vector<uint16_t> s;
  auto clocks = [&](int k) {
    while (k--)
      s.push_back(row);
  };
  auto latches = [&](int k) {
    while (k--)
      s.push_back(row | LAT);
  };
  auto to_all = [&](uint16_t w) {
    for (int chip = 0; chip < CHIPS; chip++)
      for (int bit = 15; bit >= 0; bit--)
        s.push_back(row | (((w >> bit) & 1) ? ALL : 0) | ((chip == CHIPS - 1 && bit < 5) ? LAT : 0));
  };
  clocks(1);
  latches(3);
  clocks(8 * CHIPS);
  latches(11);
  clocks(8 * CHIPS);
  latches(14);
  clocks(8 * CHIPS);
  to_all(0x00AA);
  to_all(0x01AA);
  to_all(word);
  to_all(0x0055);
  to_all(0x0155);
  clocks(8 + pad);
  return s;
}

const uint16_t CONFIG_WORDS[] = {0x020F, 0x033F, 0x0402, 0x0507, 0x0603, 0x0720, 0x0820, 0x0900, 0x0A00, 0x0B00,
                                 0x0C01, 0x0D01, 0x0E04, 0x0F01, 0x10C2, 0x1121, 0x1201, 0x17F0, 0x181F, 0x1900,
                                 0x1A1F, 0x1B10, 0x1CC1, 0x1D0A, 0x1E42, 0x1F04, 0x2008, 0x2101, 0x221C};

}  // namespace guide

namespace {

int failures = 0;
void check(bool ok, const char *what, int panels) {
  if (!ok) {
    printf("FAIL: %s (%d panels)\n", what, panels);
    failures++;
  }
}

// Any distinct word per LED and channel
uint16_t test_word(int x, int y, int c) {
  return uint16_t((x * 7919u + y * 104729u + c * 1299709u) * 2654435761u >> 16);
}

std::vector<uint16_t> draw(const fm6373::Geometry &g, int seed) {
  std::vector<uint16_t> s(g.frame_samples());
  fm6373::build_blank_frame(g, s.data());
  for (int pass = 0; pass < 2; pass++)  // The second pass must replace the first
    for (int y = 0; y < 32; y++)
      for (int x = 0; x < g.panels * g.panel_width; x++) {
        const int k = pass == 0 ? 99 : seed;
        fm6373::write_word(s.data(), fm6373::locate(g, x, y), test_word(x, y, k), test_word(x, y, k + 1),
                           test_word(x, y, k + 2));
      }
  return s;
}

std::vector<uint16_t> with_header(const std::vector<uint16_t> &frame) {
  std::vector<uint16_t> s(fm6373::HEADER_SAMPLES);
  fm6373::build_header(s.data());
  s.insert(s.end(), frame.begin(), frame.end());
  return s;
}

// The control lines, whatever the pulse options are: LAT on the last clock of each latch period, OE high for
// OE_CLOCKS up to it, and the row address changing ROW_LEAD_CLOCKS ahead of it
void test_control_lines(const fm6373::Geometry &g) {
  const std::vector<uint16_t> s = draw(g, 0);
  const size_t period = g.latch_period();
  bool ok = true;
  for (size_t i = 0; i < s.size(); i++) {
    const size_t latch = i / period, remaining = period - 1 - i % period;
    const size_t row = (remaining <= HUB75_FM6373_ROW_LEAD_CLOCKS ? latch : latch + 7) % 8;
    const uint16_t expected =
        row << 6 | (remaining == 0 ? guide::LAT : 0) | (remaining < HUB75_FM6373_OE_CLOCKS ? guide::OE : 0);
    ok = ok && (s[i] & ~0x3F) == expected;
  }
  check(ok && s.size() == 128 * period, "control lines", g.panels);
}

void test_frame([[maybe_unused]] int panels) {
#if HUB75_FM6373_OE_CLOCKS == 1 && HUB75_FM6373_ROW_LEAD_CLOCKS == 0  // The guide's timing
  const fm6373::Geometry g{64, uint16_t(panels)};
  const int w = panels * 64;
  check(with_header(draw(g, 0)) ==
            guide::frame(panels, [&](int x, int y, int c) { return test_word(w - 1 - x, 31 - y, c); }),
        "frame differs from the guide", panels);
#endif
}

void test_mapping(const fm6373::Geometry &g) {
  std::vector<int> used(g.words() * 2);
  for (int y = 0; y < 32; y++)
    for (int x = 0; x < g.panels * g.panel_width; x++) {
      const auto pos = fm6373::locate(g, x, y);
      if (pos.word < g.words())
        used[pos.word * 2 + pos.lower]++;
    }
  bool ok = used.size() == size_t(g.panels) * g.panel_width * 32;
  for (int n : used)
    ok = ok && n == 1;
  check(ok, "each LED needs its own word", g.panels);
}

// dma_descriptor_t, with the host's pointers
struct Desc {
  struct {
    unsigned size : 12, length : 12, reserved : 6, suc_eof : 1, owner : 1;
  } dw0;
  void *buffer;
  Desc *next;
};

struct Rings {
  Rings(const fm6373::Geometry &geometry, size_t idle_clocks) : g(geometry), idle(idle_clocks) {
    const size_t word = fm6373::word_block_samples(g);
    header.resize(fm6373::HEADER_SAMPLES);
    fm6373::build_header(header.data());
    prefix.resize(fm6373::config_prefix_samples(g));
    words.resize(word * fm6373::CONFIG_COUNT);
    suffix.resize(fm6373::config_suffix_samples(g, idle));
    fm6373::build_config_prefix(g, prefix.data());
    for (size_t i = 0; i < fm6373::CONFIG_COUNT; i++)
      fm6373::build_config_word(g, words.data() + i * word, fm6373::CONFIG_WORDS[i]);
    fm6373::build_config_suffix(g, suffix.data(), idle);
    const fm6373::SharedBlocks blocks = {header.data(), prefix.data(), words.data(), suffix.data(), idle};
    segment = fm6373::ring_segment_descriptors(g, idle);
    for (int i = 0; i < 2; i++) {
      frames[i] = draw(g, i * 10);
      rings[i].resize(segment * fm6373::CONFIG_COUNT);
      fm6373::build_ring(rings[i].data(), g, frames[i].data(), blocks);
    }
    power_up.resize(fm6373::CONFIG_COUNT * fm6373::config_descriptors(g, idle));
    fm6373::build_power_up(power_up.data(), g, blocks, rings[0].data());
  }

  // Read `count` samples from the DMA's position and compare
  bool reads(Desc *&d, const std::vector<uint16_t> &expected) const {
    size_t n = 0;
    while (n < expected.size()) {
      const size_t samples = d->dw0.length / 2;
      if (d->dw0.owner != 1 || d->dw0.length != d->dw0.size || samples == 0 || n + samples > expected.size())
        return false;
      const auto *data = static_cast<const uint16_t *>(d->buffer);
      for (size_t i = 0; i < samples; i++)
        if (data[i] != expected[n + i])
          return false;
      n += samples;
      d = d->next;
    }
    return true;
  }

  // What the chips must receive: 16 scan steps, the second 8 repeating the first
  std::vector<uint16_t> sent(int i) const {
    std::vector<uint16_t> s = with_header(frames[i]);
    s.insert(s.end(), frames[i].begin(), frames[i].end());
    return s;
  }

  // Everything the DMA reads from PSRAM, relative to an aligned buffer: only whole bursts
  bool whole_bursts() const {
    auto aligned = [](const std::vector<uint16_t> &block, const Desc &d) {
      const auto *data = static_cast<const uint16_t *>(d.buffer);
      if (data < block.data() || data >= block.data() + block.size())
        return true;
      return (data - block.data()) * 2 % 64 == 0 && d.dw0.length % 64 == 0;
    };
    bool ok = frames[0].size() * 2 % 64 == 0;
    for (const std::vector<Desc> *list : {&rings[0], &rings[1], &power_up})
      for (const Desc &d : *list)
        ok = ok && aligned(frames[0], d) && aligned(frames[1], d);
    return ok;
  }

  void flip(int to) {
    fm6373::link_segments(rings[to].data(), rings[to].data(), segment);
    fm6373::link_segments(rings[1 - to].data(), rings[to].data(), segment);
    power_up.back().next = rings[to].data();
  }

  fm6373::Geometry g;
  size_t idle, segment;
  std::vector<uint16_t> header, prefix, words, suffix, frames[2];
  std::vector<Desc> rings[2], power_up;
};

void test_rings(int panels) {
  const size_t idle = 100;
  Rings r({64, uint16_t(panels)}, idle);
  Desc *d = r.power_up.data();
  bool ok = true;
  for (uint16_t word : guide::CONFIG_WORDS)
    ok = ok && r.reads(d, guide::config_block(panels, word, idle));
  check(ok, "power-up configuration", panels);

  // Every scan line named by register 0x02 needs its 16 latches in each frame
  int latches = 0;
  const std::vector<uint16_t> sent = r.sent(0);
  for (size_t i = fm6373::HEADER_SAMPLES; i < sent.size(); i++)
    latches += (sent[i] & guide::LAT) != 0;
  check(latches == ((fm6373::CONFIG_WORDS[0] & 0xFF) + 1) * 16, "scan lines written", panels);

  // Three times around the ring, flipping in the middle of some frames: the running frame ends, the next one comes from
  // the other buffer, and the configuration list goes on without a gap
  int shown = 0;
  for (int i = 0; ok && i < 29 * 3; i++) {
    const int current = shown;
    Desc *start = d;
    if (i % 5 == 3 || i == 28 || i == 29) {
      shown = 1 - shown;
      r.flip(shown);
    }
    ok = start == d && r.reads(d, r.sent(current)) &&
         r.reads(d, guide::config_block(panels, guide::CONFIG_WORDS[i % 29], idle));
  }
  check(ok, "refresh ring", panels);

  // A flip during power-up
  Rings early({64, uint16_t(panels)}, idle);
  early.flip(1);
  d = early.power_up.data();
  for (uint16_t word : guide::CONFIG_WORDS)
    early.reads(d, guide::config_block(panels, word, idle));
  check(early.reads(d, early.sent(1)), "flip during power-up", panels);
}

void test_lut() {
  uint16_t lut[256];
  fm6373::build_lut(lut, 1.0f);
  bool ok = lut[0] == 0 && lut[1] >= 0x0080 && lut[255] == 0x3C0F;
  for (int v = 1; v < 256; v++)
    ok = ok && lut[v] >= lut[v - 1];
  fm6373::build_lut(lut, 1 / 255.0f);
  ok = ok && lut[0] == 0 && lut[1] >= 0x0080 && lut[255] > 0x0080 && lut[255] < 0x0100;
  fm6373::build_lut(lut, 0.0f);
  for (uint16_t word : lut)
    ok = ok && word == 0;
  check(ok, "grayscale table", 0);
}

// A whole image drawn in shift order must give the same frame as one pixel at a time, for every layout and rotation
void test_whole_image(uint16_t panel_width, uint16_t rows, uint16_t cols, Hub75PanelLayout layout,
                      Hub75Rotation rotation) {
  const fm6373::Geometry g{panel_width, uint16_t(rows * cols)};
  const uint16_t phys_w = panel_width * cols, phys_h = 32 * rows;
  const uint16_t w = RotationTransform::get_rotated_width(phys_w, phys_h, rotation);
  const uint16_t h = RotationTransform::get_rotated_height(phys_w, phys_h, rotation);
  const auto map = [&](uint16_t x, uint16_t y) {
    Coords c = RotationTransform::apply({x, y}, rotation, phys_w, phys_h);
    c = PanelLayoutRemap::remap(c, layout, panel_width, 32, rows, cols);
    return fm6373::locate(g, c.x, c.y);
  };
  uint16_t lut[256];
  for (int v = 0; v < 256; v++)
    lut[v] = test_word(v, 3, 5);  // Every bit in use, unlike the real table
  std::vector<uint8_t> image(size_t(w) * h * 3);
  for (size_t i = 0; i < image.size(); i++)
    image[i] = test_word(i, i >> 9, 1) >> 4;

  std::vector<uint16_t> expected(g.frame_samples()), frame;
  fm6373::build_blank_frame(g, expected.data());
  frame = expected;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      const uint8_t *p = &image[(size_t(y) * w + x) * 3];
      fm6373::write_word(expected.data(), map(x, y), lut[p[0]], lut[p[1]], lut[p[2]]);
    }

  std::vector<fm6373::SourceRun> runs(fm6373::source_run_count(g));
  fm6373::build_source_runs(g, runs.data(), w, h, map);
  std::vector<uint8_t> colors(g.words() * 6);
  bool in_range = true;
  const auto spread = fm6373::make_spread_table();
  const auto draw = [&] {
    return fm6373::draw_image(g, runs.data(), frame.data(), colors.data(), lut, spread, [&](size_t i, uint8_t *rgb) {
      in_range = in_range && i < size_t(w) * h;
      for (int c = 0; c < 3 && in_range; c++)
        rgb[c] = image[i * 3 + c];
    });
  };
  // The frame must match its colours before the first draw
  fm6373::write_frame(g, frame.data(), colors.data(), lut, spread);
  draw();
  check(in_range && frame == expected, "whole image", g.panels);

  // The same image again writes nothing, and one changed pixel writes one word
  fm6373::WordRange written = draw();
  check(written.first >= written.end, "unchanged image", g.panels);
  const int x = w / 3, y = h / 2;
  uint8_t *p = &image[(size_t(y) * w + x) * 3];
  p[1] ^= 0xFF;
  fm6373::write_word(expected.data(), map(x, y), lut[p[0]], lut[p[1]], lut[p[2]]);
  written = draw();
  check(frame == expected && written.first == map(x, y).word && written.end == written.first + 1, "one changed pixel",
        g.panels);
  fm6373::write_frame(g, frame.data(), colors.data(), lut, spread);
  check(frame == expected, "colours kept", g.panels);
}

}  // namespace

int main() {
  for (int panels = 1; panels <= 4; panels++) {
    test_frame(panels);
    test_rings(panels);
    for (uint16_t width : {uint16_t(32), uint16_t(64)}) {
      test_control_lines({width, uint16_t(panels)});
      test_mapping({width, uint16_t(panels)});
    }
  }
  for (uint16_t width : {uint16_t(16), uint16_t(48), uint16_t(64), uint16_t(128)})
    for (int panels = 1; panels <= 4; panels++)
      check(Rings({width, uint16_t(panels)}, 100).whole_bursts(), "PSRAM alignment", panels);
  for (int layout = int(Hub75PanelLayout::HORIZONTAL); layout <= int(Hub75PanelLayout::BOTTOM_RIGHT_UP_ZIGZAG);
       layout++)
    for (Hub75Rotation rotation :
         {Hub75Rotation::ROTATE_0, Hub75Rotation::ROTATE_90, Hub75Rotation::ROTATE_180, Hub75Rotation::ROTATE_270})
      for (uint16_t width : {uint16_t(16), uint16_t(64)})
        for (uint16_t rows = 1; rows <= (layout == int(Hub75PanelLayout::HORIZONTAL) ? 1 : 3); rows++)
          for (uint16_t cols = 1; cols <= 3; cols++)
            test_whole_image(width, rows, cols, Hub75PanelLayout(layout), rotation);
  test_lut();
  printf("FM6373 (OE %d clocks, row lead %d): %s\n", HUB75_FM6373_OE_CLOCKS, HUB75_FM6373_ROW_LEAD_CLOCKS,
         failures ? "FAILED" : "ok");
  return failures != 0;
}
