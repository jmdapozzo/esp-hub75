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
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <soc/gdma_struct.h>
#if HUB75_EXTERNAL_FRAMEBUFFERS
#include <esp_attr.h>
#include <soc/interrupts.h>
#include <soc/lcd_cam_struct.h>
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
#include <esp_cache.h>
#else
#include <rom/cache.h>
#endif
#endif

static const char *const TAG = "Fm6373Dma";

namespace hub75 {

static constexpr uint32_t DMA_CAPS = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL;

// The large blocks: frames and colours. The configuration stays in internal RAM, because a starved
// LCD adds a stray clock (resume_lcd()): harmless in a frame, but a wrong register value lasts
// until its next turn.
#if HUB75_EXTERNAL_FRAMEBUFFERS
static constexpr uint32_t FRAME_CAPS = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;  // Older IDF: PSRAM has no MALLOC_CAP_DMA
static constexpr uint32_t COLOR_CAPS = FRAME_CAPS;
static constexpr const char *FRAME_MEMORY = "PSRAM";
#else
static constexpr uint32_t FRAME_CAPS = DMA_CAPS;
static constexpr uint32_t COLOR_CAPS = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
static constexpr const char *FRAME_MEMORY = "internal RAM";
#endif

// A flash write blocks PSRAM for about 6 us at a time. The FIFO holds 64 samples and is refilled one
// burst at a time, so with 32-byte bursts at least 48 are left: 6 us at 8 MHz. Larger bursts leave
// fewer, and 16-byte ones are too slow when the CPU also uses PSRAM.
static constexpr size_t PSRAM_BURST = 32;

// The LCD's number in the GDMA channel registers. Its name and header depend on the IDF version.
static constexpr uint32_t GDMA_LCD_PERIPHERAL = 5;

// Longer than any frame or the power-up configuration, for a DMA that is not running
static constexpr int64_t FLIP_TIMEOUT_US = 200000;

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
  Fm6373Dma::stop_transfer();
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
  if (actual_clock_hz() > 8000000) {
    ESP_LOGW(TAG, "Flash writes can cause brief flashes on the display above 8 MHz with frame buffers in PSRAM");
  }
#endif
  return true;
}

bool Fm6373Dma::init() {
  if (!validate_config() || !init_peripheral(PSRAM_BURST) || !allocate()) {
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

// Write cached data back to PSRAM, where the DMA reads it. Start and size: multiples of DMA_BURST_BYTES,
// which covers every S3 cache line size.
static void write_back(void *start, size_t bytes) {
#if HUB75_EXTERNAL_FRAMEBUFFERS
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
  const esp_err_t err = esp_cache_msync(start, bytes, 0);  // Cache to memory is the default direction
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Cache sync failed: %s", esp_err_to_name(err));
  }
#else
  if (Cache_WriteBack_Addr(reinterpret_cast<uint32_t>(start), bytes) != 0) {
    ESP_LOGW(TAG, "PSRAM cache writeback failed");
  }
#endif
#else
  (void) start;
  (void) bytes;
#endif
}

void Fm6373Dma::flush(int index, size_t first, size_t end) const {
  constexpr size_t WORD_BYTES = fm6373::WORD_BITS * sizeof(uint16_t);
  constexpr size_t MASK = fm6373::DMA_BURST_BYTES - 1;
  const size_t from = first * WORD_BYTES & ~MASK;
  const size_t to = (end * WORD_BYTES + MASK) & ~MASK;
  write_back(reinterpret_cast<uint8_t *>(frames_[index]) + from, to - from);
}

void Fm6373Dma::flush_draw(size_t first, size_t end) const {
  if (!config_.double_buffer && first < end) {
    flush(active_, first, end);
  }
}

bool Fm6373Dma::allocate() {
  const size_t prefix = fm6373::config_prefix_samples(geometry_);
  const size_t word = fm6373::word_block_samples(geometry_);
  const size_t words = fm6373::CONFIG_COUNT * word;
  const size_t suffix = fm6373::config_suffix_samples(geometry_, idle_clocks_);
  const size_t shared_bytes = (fm6373::HEADER_SAMPLES + prefix + words + suffix) * sizeof(uint16_t);
  const size_t frame_bytes = geometry_.frame_samples() * sizeof(uint16_t);
  const size_t color_bytes = geometry_.words() * 2 * 3;

  segment_ = fm6373::ring_segment_descriptors(geometry_, idle_clocks_);
  power_up_count_ = fm6373::CONFIG_COUNT * fm6373::config_descriptors(geometry_, idle_clocks_);

  const int buffers = config_.double_buffer ? 2 : 1;
  const size_t ring_bytes = fm6373::CONFIG_COUNT * segment_ * sizeof(dma_descriptor_t);
  const size_t power_up_bytes = power_up_count_ * sizeof(dma_descriptor_t);
  const size_t frame_memory = buffers * (frame_bytes + color_bytes);
  const size_t run_bytes = fm6373::source_run_count(geometry_) * sizeof(fm6373::SourceRun);
  const size_t internal = buffers * ring_bytes + shared_bytes + power_up_bytes + run_bytes;
  ESP_LOGI(TAG, "Allocating %u bytes for %d frame buffer(s) in %s and %u bytes for control data in internal RAM",
           (unsigned) frame_memory, buffers, FRAME_MEMORY, (unsigned) internal);

  shared_samples_ = static_cast<uint16_t *>(heap_caps_malloc(shared_bytes, DMA_CAPS));
  power_up_ = static_cast<dma_descriptor_t *>(heap_caps_calloc(1, power_up_bytes, DMA_CAPS));
  source_runs_ = static_cast<fm6373::SourceRun *>(heap_caps_malloc(run_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  bool ok = shared_samples_ && power_up_ && source_runs_;
  for (int i = 0; i < buffers; i++) {
    frames_[i] = static_cast<uint16_t *>(heap_caps_aligned_alloc(fm6373::DMA_BURST_BYTES, frame_bytes, FRAME_CAPS));
    colors_[i] = static_cast<uint8_t *>(heap_caps_calloc(1, color_bytes, COLOR_CAPS));
    rings_[i] = static_cast<dma_descriptor_t *>(heap_caps_calloc(1, ring_bytes, DMA_CAPS));
    ok = ok && frames_[i] && colors_[i] && rings_[i];
  }
  if (!ok) {
    ESP_LOGE(TAG, "Not enough memory (largest free block: %u bytes of %s, %u bytes of internal DMA RAM)",
             (unsigned) heap_caps_get_largest_free_block(FRAME_CAPS), FRAME_MEMORY,
             (unsigned) heap_caps_get_largest_free_block(DMA_CAPS));
    free_memory();
    return false;
  }

  uint16_t *const config = shared_samples_ + fm6373::HEADER_SAMPLES;
  const fm6373::SharedBlocks blocks = {shared_samples_, config, config + prefix, config + prefix + words, idle_clocks_};
  fm6373::build_header(blocks.header);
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

  update_source_runs();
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
  heap_caps_free(shared_samples_);
  heap_caps_free(power_up_);
  heap_caps_free(source_runs_);
  shared_samples_ = nullptr;
  power_up_ = nullptr;
  source_runs_ = nullptr;
  flip_pending_ = false;
}

#if HUB75_EXTERNAL_FRAMEBUFFERS
// Flash writes and erases block PSRAM. If that lasts long enough to empty the LCD's FIFO, the LCD
// ends the transfer, but the DMA keeps its place: starting the LCD again carries on with the next
// sample. Measured during continuous flash writes: a pause of about 3 us and one stray clock each
// time (three with the dummy phase that the first start needs), so a few LEDs can be wrong until
// the next frame. Runs from internal RAM, as the caches are off at that moment.
static void IRAM_ATTR resume_lcd(void *) {
  LCD_CAM.lc_dma_int_clr.lcd_trans_done_int_clr = 1;
  LCD_CAM.lcd_user.lcd_dummy = 0;
  LCD_CAM.lcd_user.lcd_update = 1;
  LCD_CAM.lcd_user.lcd_start = 1;
}
#endif

void Fm6373Dma::start_transfer() {
  if (!power_up_) {
    ESP_LOGE(TAG, "Not initialized");
    return;
  }
  start_engine(power_up_);
#if HUB75_EXTERNAL_FRAMEBUFFERS
  if (!resume_isr_) {
    const esp_err_t err =
        esp_intr_alloc(ETS_LCD_CAM_INTR_SOURCE, ESP_INTR_FLAG_IRAM, resume_lcd, nullptr, &resume_isr_);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "No interrupt available (%s): a flash write can stop the display", esp_err_to_name(err));
    }
  }
  LCD_CAM.lc_dma_int_ena.lcd_trans_done_int_ena = 1;
#endif
  ESP_LOGI(TAG, "DMA stream started");
}

void Fm6373Dma::stop_transfer() {
#if HUB75_EXTERNAL_FRAMEBUFFERS
  LCD_CAM.lc_dma_int_ena.lcd_trans_done_int_ena = 0;  // Or it would start again
  if (resume_isr_) {
    esp_intr_free(resume_isr_);
    resume_isr_ = nullptr;
  }
#endif
  GdmaDma::stop_transfer();
}

void Fm6373Dma::shutdown() {
  stop_transfer();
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
    fm6373::write_frame(geometry_, frames_[i], colors_[i], lut_, spread_);
    flush(i, 0, geometry_.words());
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

void Fm6373Dma::set_rotation(Hub75Rotation rotation) {
  rotation_ = rotation;
  update_source_runs();
}

void Fm6373Dma::update_source_runs() {
  if (!source_runs_) {
    return;
  }
  const uint16_t width = RotationTransform::get_rotated_width(virtual_width_, virtual_height_, rotation_);
  const uint16_t height = RotationTransform::get_rotated_height(virtual_width_, virtual_height_, rotation_);
  fm6373::build_source_runs(geometry_, source_runs_, width, height,
                            [this](uint16_t x, uint16_t y) { return map_pixel(x, y); });
}

// ============================================================================
// Drawing
// ============================================================================

HUB75_IRAM bool Fm6373Dma::clip(uint16_t x, uint16_t y, uint16_t &w, uint16_t &h) const {
  const uint16_t width = RotationTransform::get_rotated_width(virtual_width_, virtual_height_, rotation_);
  const uint16_t height = RotationTransform::get_rotated_height(virtual_width_, virtual_height_, rotation_);
  if (!frames_[active_] || w == 0 || h == 0 || x >= width || y >= height) {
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
  wait_for_flip();

  if (source_width == w && size_t{w} * h == geometry_.words() * 2) {  // The whole display
    // A separate copy of the loop for the most common format, so it does not test the format for each pixel
    const auto draw = [&](Hub75PixelFormat f, bool big) __attribute__((always_inline)) {
      return fm6373::draw_image(geometry_, source_runs_, frames_[active_], colors_[active_], lut_, spread_,
                                [&](size_t index, uint8_t *rgb) __attribute__((always_inline)) {
                                  extract_rgb888_from_format(buffer, index, f, color_order, big, rgb[0], rgb[1],
                                                             rgb[2]);
                                });
    };
    const fm6373::WordRange written = format == Hub75PixelFormat::RGB565 && !big_endian
                                          ? draw(Hub75PixelFormat::RGB565, false)
                                          : draw(format, big_endian);
    flush_draw(written.first, written.end);
    return;
  }

  size_t first = geometry_.words(), end = 0;
  for (uint16_t dy = 0; dy < h; dy++) {
    for (uint16_t dx = 0; dx < w; dx++) {
      uint8_t r = 0, g = 0, b = 0;
      extract_rgb888_from_format(buffer, dy * source_width + dx, format, color_order, big_endian, r, g, b);
      const fm6373::WordPosition pos = map_pixel(x + dx, y + dy);
      put_pixel(pos, r, g, b);
      first = std::min(first, pos.word);
      end = std::max(end, pos.word + 1);
    }
  }
  flush_draw(first, end);
}

HUB75_IRAM void Fm6373Dma::fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r, uint8_t g, uint8_t b) {
  if (!clip(x, y, w, h)) {
    return;
  }
  wait_for_flip();
  size_t first = geometry_.words(), end = 0;
  for (uint16_t dy = 0; dy < h; dy++) {
    for (uint16_t dx = 0; dx < w; dx++) {
      const fm6373::WordPosition pos = map_pixel(x + dx, y + dy);
      put_pixel(pos, r, g, b);
      first = std::min(first, pos.word);
      end = std::max(end, pos.word + 1);
    }
  }
  flush_draw(first, end);
}

void Fm6373Dma::clear() {
  uint16_t *frame = frames_[active_];
  if (!frame) {
    return;
  }
  wait_for_flip();
  for (size_t i = 0; i < geometry_.frame_samples(); i++) {
    frame[i] &= ~fm6373::ALL_RGB;
  }
  std::memset(colors_[active_], 0, geometry_.words() * 2 * 3);
  flush_draw(0, geometry_.words());
}

bool Fm6373Dma::is_front_playing() const {
  for (const auto &channel : GDMA.channel) {
    if (channel.out.peri_sel.sel == GDMA_LCD_PERIPHERAL) {
      const auto current = static_cast<uintptr_t>(channel.out.dscr_bf0);  // The descriptor being sent
      const auto ring = reinterpret_cast<uintptr_t>(rings_[front_]);
      return current >= ring && current < ring + fm6373::CONFIG_COUNT * segment_ * sizeof(dma_descriptor_t);
    }
  }
  return true;
}

// A flip takes effect at the end of the running frame. Drawing before that would show on the display.
void Fm6373Dma::wait_for_flip() {
  if (!flip_pending_) {
    return;
  }
  const int64_t deadline = esp_timer_get_time() + FLIP_TIMEOUT_US;
  while (!is_front_playing() && esp_timer_get_time() < deadline) {
    vTaskDelay(1);
  }
  flip_pending_ = false;
}

void Fm6373Dma::flip_buffer() {
  if (!rings_[1]) {
    return;
  }
  wait_for_flip();
  flush(active_, 0, geometry_.words());

  // Close the new ring before anything leads into it, then lead the running one over.
  // The DMA moves at the next frame boundary and keeps its place in the configuration list.
  fm6373::link_segments(rings_[active_], rings_[active_], segment_);
  std::atomic_thread_fence(std::memory_order_release);
  fm6373::link_segments(rings_[front_], rings_[active_], segment_);
  power_up_[power_up_count_ - 1].next = rings_[active_];

  std::swap(front_, active_);
  flip_pending_ = true;
}

}  // namespace hub75

#endif  // CONFIG_IDF_TARGET_ESP32S3
