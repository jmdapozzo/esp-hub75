// SPDX-FileCopyrightText: 2026 MacDap Inc.
// SPDX-License-Identifier: MIT
//
// @file fm6373_dma.cpp
// @brief ESP32-S3 backend for FM6373 S-PWM panels
//
// The DMA first sends every configuration word, then loops through a descriptor ring that
// alternates the frame with one configuration word (fm6373_frame.h). Drawing edits the
// frame in place. Nothing runs on the CPU between draws.

#include <sdkconfig.h>

// Only compile for ESP32-S3
#ifdef CONFIG_IDF_TARGET_ESP32S3

#include "fm6373_dma.h"
#include "../../color/color_convert.h"
#include "../../panels/panel_layout.h"
#include "../../panels/rotation.h"
#include <algorithm>
#include <atomic>
#include <cstring>
#include <utility>
#include <esp_heap_caps.h>
#include <esp_log.h>

static const char *const TAG = "Fm6373Dma";

namespace hub75 {

static constexpr uint32_t DMA_CAPS = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL;

Fm6373Dma::Fm6373Dma(const Hub75Config &config)
    : GdmaDma(config),
      geometry_{config.panel_width, static_cast<uint16_t>(config.layout_rows * config.layout_cols)},
      virtual_width_(config.panel_width * config.layout_cols),
      virtual_height_(config.panel_height * config.layout_rows),
      rotation_(config.rotation),
      basis_brightness_(config.brightness),
      idle_clocks_(actual_clock_hz() / 100000) {}

Fm6373Dma::~Fm6373Dma() {
  // ~GdmaDma releases the peripheral
  GdmaDma::stop_transfer();
  free_memory();
}

// ============================================================================
// Setup
// ============================================================================

bool Fm6373Dma::validate_config() const {
  if (config_.panel_height != fm6373::PANEL_HEIGHT || config_.panel_width % fm6373::OUTPUTS != 0) {
    ESP_LOGE(TAG, "FM6373 needs 32-pixel-high panels with a width that is a multiple of 16 (configured: %ux%u)",
             (unsigned) config_.panel_width, (unsigned) config_.panel_height);
    return false;
  }
  if (config_.row_decoder != Hub75RowDecoder::BINARY) {
    ESP_LOGE(TAG, "FM6373 supports only the binary row decoder");
    return false;
  }
  if (config_.scan_wiring != Hub75ScanWiring::STANDARD_TWO_SCAN || config_.scan_rate != 0) {
    ESP_LOGW(TAG, "Scan settings are ignored: FM6373 has its own pixel mapping");
  }
#if HUB75_EXTERNAL_FRAMEBUFFERS
  ESP_LOGW(TAG, "External framebuffers are not supported with FM6373: using internal RAM");
#endif
  return true;
}

bool Fm6373Dma::init() {
  if (!validate_config() || !init_peripheral() || !allocate()) {
    return false;
  }

  const size_t period = geometry_.sent_samples() + fm6373::config_prefix_samples(geometry_) +
                        fm6373::config_word_samples(geometry_) + fm6373::config_suffix_samples(geometry_, idle_clocks_);
  const unsigned refresh_hz = actual_clock_hz() / period;
  ESP_LOGI(TAG, "%u chips per data line, %.2f MHz, %u frames/s", (unsigned) geometry_.chips(),
           actual_clock_hz() / 1000000.0f, refresh_hz);
  if (refresh_hz < config_.min_refresh_rate) {
    ESP_LOGW(TAG, "Below the minimum refresh rate of %u Hz: raise the clock speed or use fewer panels",
             (unsigned) config_.min_refresh_rate);
  }
  return true;
}

bool Fm6373Dma::allocate() {
  const size_t prefix = fm6373::config_prefix_samples(geometry_);
  const size_t word = fm6373::config_word_samples(geometry_);
  const size_t suffix = fm6373::config_suffix_samples(geometry_, idle_clocks_);
  const size_t config_bytes = (prefix + fm6373::CONFIG_COUNT * word + suffix) * sizeof(uint16_t);
  const size_t frame_bytes = geometry_.frame_samples() * sizeof(uint16_t);
  const size_t color_bytes = geometry_.words() * 2 * 3;

  segment_ = fm6373::ring_segment_descriptors(geometry_, idle_clocks_);
  power_up_count_ = fm6373::CONFIG_COUNT * fm6373::config_descriptors(geometry_, idle_clocks_);

  const int buffers = config_.double_buffer ? 2 : 1;
  const size_t ring_bytes = fm6373::CONFIG_COUNT * segment_ * sizeof(dma_descriptor_t);
  ESP_LOGI(TAG, "Allocating %d x (%u frame + %u ring + %u color) + %u configuration bytes of internal RAM", buffers,
           (unsigned) frame_bytes, (unsigned) ring_bytes, (unsigned) color_bytes,
           (unsigned) (config_bytes + power_up_count_ * sizeof(dma_descriptor_t)));

  config_samples_ = static_cast<uint16_t *>(heap_caps_malloc(config_bytes, DMA_CAPS));
  power_up_ = static_cast<dma_descriptor_t *>(heap_caps_calloc(power_up_count_, sizeof(dma_descriptor_t), DMA_CAPS));
  bool ok = config_samples_ && power_up_;
  for (int i = 0; i < buffers; i++) {
    frames_[i] = static_cast<uint16_t *>(heap_caps_malloc(frame_bytes, DMA_CAPS));
    colors_[i] = static_cast<uint8_t *>(heap_caps_calloc(1, color_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    rings_[i] = static_cast<dma_descriptor_t *>(heap_caps_calloc(1, ring_bytes, DMA_CAPS));
    ok = ok && frames_[i] && colors_[i] && rings_[i];
  }
  if (!ok) {
    ESP_LOGE(TAG, "Not enough internal RAM (largest free DMA block: %u bytes)",
             (unsigned) heap_caps_get_largest_free_block(DMA_CAPS));
    free_memory();
    return false;
  }

  const fm6373::ConfigBlocks blocks = {config_samples_, config_samples_ + prefix,
                                       config_samples_ + prefix + fm6373::CONFIG_COUNT * word, idle_clocks_};
  fm6373::build_config_prefix(geometry_, blocks.prefix);
  for (size_t i = 0; i < fm6373::CONFIG_COUNT; i++) {
    fm6373::build_config_word(geometry_, blocks.words + i * word, fm6373::CONFIG_WORDS[i]);
  }
  fm6373::build_config_suffix(geometry_, blocks.suffix, idle_clocks_);

  for (int i = 0; i < buffers; i++) {
    fm6373::build_blank_frame(geometry_, frames_[i]);
    fm6373::build_ring(rings_[i], geometry_, frames_[i], blocks);
  }
  front_ = 0;
  active_ = buffers - 1;
  fm6373::build_power_up(power_up_, geometry_, blocks, rings_[front_]);

  apply_brightness();
  return true;
}

void Fm6373Dma::free_memory() {
  for (int i = 0; i < 2; i++) {
    heap_caps_free(frames_[i]);
    heap_caps_free(colors_[i]);
    heap_caps_free(rings_[i]);
    frames_[i] = nullptr;
    colors_[i] = nullptr;
    rings_[i] = nullptr;
  }
  heap_caps_free(config_samples_);
  heap_caps_free(power_up_);
  config_samples_ = nullptr;
  power_up_ = nullptr;
}

void Fm6373Dma::start_transfer() {
  if (!power_up_) {
    ESP_LOGE(TAG, "Not initialized");
    return;
  }
  start_engine(power_up_);
  ESP_LOGI(TAG, "DMA stream started");
}

void Fm6373Dma::shutdown() {
  GdmaDma::shutdown();  // Stops the DMA before its memory goes away
  free_memory();
}

// ============================================================================
// Brightness
// ============================================================================

// Brightness scales the grayscale words: OE marks row changes on these chips and cannot dim
void Fm6373Dma::apply_brightness() {
  fm6373::build_lut(lut_, basis_brightness_ / 255.0f * intensity_);

  for (int i = 0; i < 2; i++) {
    if (!frames_[i]) {
      continue;
    }
    const uint8_t *color = colors_[i];
    for (size_t word = 0; word < geometry_.words(); word++) {
      for (bool lower : {false, true}) {
        fm6373::write_word(frames_[i], {word, lower}, lut_[color[0]], lut_[color[1]], lut_[color[2]]);
        color += 3;
      }
    }
  }
}

void Fm6373Dma::set_basis_brightness(uint8_t brightness) {
  basis_brightness_ = brightness;
  apply_brightness();
}

void Fm6373Dma::set_intensity(float intensity) {
  intensity_ = std::clamp(intensity, 0.0f, 1.0f);
  apply_brightness();
}

void Fm6373Dma::set_rotation(Hub75Rotation rotation) { rotation_ = rotation; }

// ============================================================================
// Drawing
// ============================================================================

HUB75_IRAM bool Fm6373Dma::clip(uint16_t x, uint16_t y, uint16_t &w, uint16_t &h) const {
  const uint16_t width = RotationTransform::get_rotated_width(virtual_width_, virtual_height_, rotation_);
  const uint16_t height = RotationTransform::get_rotated_height(virtual_width_, virtual_height_, rotation_);
  if (!frames_[active_] || x >= width || y >= height) {
    return false;
  }
  w = std::min<uint16_t>(w, width - x);
  h = std::min<uint16_t>(h, height - y);
  return true;
}

HUB75_IRAM fm6373::WordPosition Fm6373Dma::map_pixel(uint16_t x, uint16_t y) const {
  Coords c = RotationTransform::apply({x, y}, rotation_, virtual_width_, virtual_height_);
  c = PanelLayoutRemap::remap(c, config_.layout, config_.panel_width, config_.panel_height, config_.layout_rows,
                              config_.layout_cols);
  return fm6373::locate(geometry_, c.x, c.y);
}

HUB75_IRAM void Fm6373Dma::put_pixel(fm6373::WordPosition pos, uint8_t r, uint8_t g, uint8_t b) {
  uint8_t *color = colors_[active_] + (pos.word * 2 + pos.lower) * 3;
  color[0] = r;
  color[1] = g;
  color[2] = b;
  fm6373::write_word(frames_[active_], pos, lut_[r], lut_[g], lut_[b]);
}

HUB75_IRAM void Fm6373Dma::draw_pixels(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *buffer,
                                       Hub75PixelFormat format, Hub75ColorOrder color_order, bool big_endian) {
  const size_t source_width = w;  // Source rows stay this far apart however the draw is clipped
  if (!buffer || !clip(x, y, w, h)) {
    return;
  }
  for (uint16_t dy = 0; dy < h; dy++) {
    for (uint16_t dx = 0; dx < w; dx++) {
      uint8_t r = 0, g = 0, b = 0;
      extract_rgb888_from_format(buffer, dy * source_width + dx, format, color_order, big_endian, r, g, b);
      put_pixel(map_pixel(x + dx, y + dy), r, g, b);
    }
  }
}

HUB75_IRAM void Fm6373Dma::fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r, uint8_t g, uint8_t b) {
  if (!clip(x, y, w, h)) {
    return;
  }
  for (uint16_t dy = 0; dy < h; dy++) {
    for (uint16_t dx = 0; dx < w; dx++) {
      put_pixel(map_pixel(x + dx, y + dy), r, g, b);
    }
  }
}

void Fm6373Dma::clear() {
  uint16_t *frame = frames_[active_];
  if (!frame) {
    return;
  }
  for (size_t i = 0; i < geometry_.frame_samples(); i++) {
    frame[i] &= ~fm6373::ALL_RGB;
  }
  std::memset(colors_[active_], 0, geometry_.words() * 2 * 3);
}

void Fm6373Dma::flip_buffer() {
  if (!rings_[1]) {
    return;
  }

  // Close the new ring before anything leads into it, then lead the running one over.
  // The DMA moves at the next frame boundary and keeps its place in the configuration list.
  fm6373::link_segments(rings_[active_], rings_[active_], segment_);
  std::atomic_thread_fence(std::memory_order_release);
  fm6373::link_segments(rings_[front_], rings_[active_], segment_);
  power_up_[power_up_count_ - 1].next = rings_[active_];

  std::swap(front_, active_);
}

}  // namespace hub75

#endif  // CONFIG_IDF_TARGET_ESP32S3
