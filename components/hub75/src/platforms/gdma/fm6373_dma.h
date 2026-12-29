// SPDX-FileCopyrightText: 2026 MacDap Inc.
// SPDX-License-Identifier: MIT
//
// @file fm6373_dma.h
// @brief ESP32-S3 backend for FM6373 S-PWM panels

#pragma once

#include "gdma_dma.h"
#include "fm6373_frame.h"
#include <esp_intr_alloc.h>

namespace hub75 {

/**
 * @brief Streams FM6373 grayscale frames through GdmaDma's LCD_CAM + GDMA setup
 *
 * GdmaDma's BCM buffers are not used: this class only shares its peripheral setup.
 */
class Fm6373Dma final : public GdmaDma {
 public:
  explicit Fm6373Dma(const Hub75Config &config);
  ~Fm6373Dma() override;

  bool init() override;
  void shutdown() override;
  void start_transfer() override;
  void stop_transfer() override;

  void set_basis_brightness(uint8_t brightness) override;
  void set_intensity(float intensity) override;
  void set_rotation(Hub75Rotation rotation) override;

  void draw_pixels(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *buffer, Hub75PixelFormat format,
                   Hub75ColorOrder color_order, bool big_endian) override;
  void clear() override;
  void fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t r, uint8_t g, uint8_t b) override;
  void flip_buffer() override;

 private:
  bool validate_config() const;
  bool allocate();
  void free_memory();

  // Double buffering: wait until the DMA has left the buffer that flip_buffer() took off the display
  void wait_for_flip();
  bool is_front_playing() const;

  // Rebuild source_runs_ for the current rotation
  void update_source_runs();

  // Make drawn words [first, end) visible to the DMA (PSRAM only)
  void flush(int index, size_t first, size_t end) const;
  // The same after a draw. With double buffering, flip_buffer() does it once for all draws.
  void flush_draw(size_t first, size_t end) const;

  // Rebuild the grayscale table and re-encode what is on display
  void apply_brightness();

  // Clip a rectangle to the rotated display. Returns false if nothing is left.
  bool clip(uint16_t x, uint16_t y, uint16_t &w, uint16_t &h) const;

  // Position of a user-facing pixel in the frame
  fm6373::WordPosition map_pixel(uint16_t x, uint16_t y) const;

  // Store a pixel's colour and write its grayscale words
  void put_pixel(fm6373::WordPosition pos, uint8_t r, uint8_t g, uint8_t b);

  const fm6373::Geometry geometry_;
  const uint16_t virtual_width_;
  const uint16_t virtual_height_;
  Hub75Rotation rotation_;
  uint8_t basis_brightness_;
  const size_t idle_clocks_;  // 10 us pause after each configuration word, as in the sequence proven on hardware
  float intensity_ = 1.0f;

  // [0] always allocated, [1] with double buffering
  uint16_t *frames_[2] = {nullptr, nullptr};
  uint8_t *colors_[2] = {nullptr, nullptr};  // 8-bit RGB per LED in shift order, to re-encode on brightness changes
  dma_descriptor_t *rings_[2] = {nullptr, nullptr};
  int front_ = 0;
  int active_ = 0;
  bool flip_pending_ = false;

  // For whole-image draws, in internal RAM
  fm6373::SourceRun *source_runs_ = nullptr;
  const fm6373::SpreadTable spread_ = fm6373::make_spread_table();

  intr_handle_t resume_isr_ = nullptr;  // PSRAM only: restarts the LCD after a flash write starved it

  uint16_t *shared_samples_ = nullptr;  // The frame header and all configuration blocks
  dma_descriptor_t *power_up_ = nullptr;
  size_t power_up_count_ = 0;
  size_t segment_ = 0;  // Descriptors per frame + configuration word
};

}  // namespace hub75
