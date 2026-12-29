// SPDX-FileCopyrightText: 2026 MacDap Inc.
// SPDX-License-Identifier: MIT

// @file fm6373.cpp
// @brief FM6373 power-up line state
//
// Unlike the other drivers, the configuration registers are not bit-banged here: they
// are part of the DMA stream (see platforms/gdma/fm6373_dma.cpp).

#include "driver_init.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <initializer_list>
#include <freertos/FreeRTOS.h>  // NOLINT(misc-header-include-cycle)
#include <freertos/task.h>

namespace hub75 {

static const char *const TAG = "FM6373";

void DriverInit::fm6373_init(const Hub75Pins &pins) {
  // Hold every line low for 100 ms so the chips see no stray commands before the stream starts
  for (int8_t pin : {pins.r1, pins.g1, pins.b1, pins.r2, pins.g2, pins.b2, pins.a, pins.b, pins.c, pins.d, pins.e,
                     pins.lat, pins.oe, pins.clk}) {
    if (pin < 0) {
      continue;
    }
    gpio_reset_pin((gpio_num_t) pin);
    gpio_set_direction((gpio_num_t) pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t) pin, 0);
  }
  vTaskDelay(pdMS_TO_TICKS(100));
  ESP_LOGI(TAG, "Lines idle; registers are configured by the DMA stream");
}

}  // namespace hub75
