/*
 * This file is part of Windburst Project
 */

#pragma once
#include <stdint.h>

// ============================================================================
// The clock and the delays the firmware code calls (millis(), micros(), delay(), delayMicroseconds()) on the ESP-IDF build, where
// the core that used to provide them is gone. Include it from port/platform.h, so that every file has them.
//   micros()   microseconds since boot, wraps after 71 minutes (esp_timer: a 64-bit counter, the low 32 bits)
//   millis()   milliseconds since boot, wraps after 49 days
//   delay()    a task delay (the task sleeps, other tasks run); with 0 it only yields
//   delayMicroseconds()   a busy wait
// Everywhere else (STM32, the PC build) the platform's own functions are used.
// ============================================================================
#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

inline uint32_t micros() { return (uint32_t)esp_timer_get_time(); }
inline uint32_t millis() { return (uint32_t)(esp_timer_get_time() / 1000); }
inline void delay(uint32_t ms) { if (ms) vTaskDelay(pdMS_TO_TICKS(ms)); else taskYIELD(); }
inline void delayMicroseconds(uint32_t us) { esp_rom_delay_us(us); }
#endif