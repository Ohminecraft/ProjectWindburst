/*
 * This file is part of Windburst Project
 */

#pragma once

// ============================================================================
// Which chip the firmware is built for. Exactly one of these is 1:
//   WB_PLATFORM_ESP32  - Arduino-ESP32 (ESP32-S3 flight controller: the boards this project started on)
//   WB_PLATFORM_STM32  - STM32duino (STM32H5 so far: docs/STM32.md)
//   WB_PLATFORM_HOST   - a PC: the tests and the simulator
// Code that differs per chip asks these, not the compilers' own macros, so that a new chip is one more line here.
// ============================================================================

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <atomic>
#include <errno.h>
#include <dirent.h>
#include <unistd.h>
#include <initializer_list>
#include <new>

#if defined(ESP_PLATFORM)
#define WB_PLATFORM_ESP32 1
#define WB_PLATFORM_STM32 0
#define WB_PLATFORM_HOST 0

#ifndef WB_SPI_ESP_DMA
  #if defined(CONFIG_IDF_TARGET_ESP32S3)
    #define WB_SPI_ESP_DMA 1
  #else
    #define WB_SPI_ESP_DMA 0
  #endif
#endif
#if WB_SPI_ESP_DMA && !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "WB_SPI_ESP_DMA: the GDMA path is written for the ESP32-S3 only"
#endif
#ifndef WB_SPI_DMA_MIN_BYTES
#define WB_SPI_DMA_MIN_BYTES 65     // a piece of at least this many bytes uses DMA. 65: only what the 64-byte buffer cannot hold - the call
                                    // blocks either way, so below that the CPU path is leaner. 17 gives Betaflight's cut-over (it polls up to 16 bytes).
#endif
#ifndef WB_SPI_DMA_BUF_BYTES
#define WB_SPI_DMA_BUF_BYTES 512    // bytes per DMA piece and direction and host (multiple of 4, at most 4092)
#endif

#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_vfs_fat.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_random.h"
#include "esp_clk_tree.h"
#include "esp_intr_alloc.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_memory_utils.h"

#include "nvs.h"
#include "nvs_flash.h"

#include "sdmmc_cmd.h"

#include "driver/gptimer.h"
#include "driver/sdspi_host.h"
#include "driver/i2s_std.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
 
#include "soc/gpio_sig_map.h"
#include "soc/rtc_cntl_reg.h"             
#include "soc/soc_caps.h"
#include "soc/gpio_struct.h"
#include "soc/rmt_struct.h"
#include "soc/gpio_periph.h"
#include "soc/io_mux_reg.h"
#include "soc/ledc_struct.h"
#include "soc/gpio_pins.h"
#include "soc/timer_group_struct.h"

#include "sys/stat.h"

#include "hal/gpio_ll.h"
#include "hal/adc_ll.h"
#include "hal/rmt_ll.h"
#include "hal/spi_ll.h"
#include "hal/ledc_ll.h"
#include "hal/gdma_ll.h"
#include "hal/timer_ll.h"
#include "hal/timg_ll.h"
#include "hal/uart_ll.h"
#include "hal/twai_ll.h"
#include "hal/twai_periph.h"
#include "hal/rmt_periph.h"
#include "hal/dma_types.h"
#include "hal/i2c_ll.h"
#include "hal/i2c_hal.h"
#include "hal/uart_periph.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"

#include "esp_private/rmt.h"
#include "esp_private/periph_ctrl.h"
#include "esp_private/gdma.h"
#include "esp_private/esp_clk_tree_common.h"

#if SOC_SDMMC_HOST_SUPPORTED
#include "driver/sdmmc_host.h"
#endif
#if CONFIG_SPIRAM
#include "esp_psram.h"
#endif
#ifdef CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif

#ifndef WB_LINK_USB_JTAG
#define WB_LINK_USB_JTAG 0                       // 1: the app link is the chip's USB Serial/JTAG port (build flag -DWB_LINK_USB_JTAG=1)
#endif
#if WB_LINK_USB_JTAG
#include "driver/usb_serial_jtag.h"
#endif
#if defined(WB_USB_OTG) && WB_USB_OTG
#include "tinyusb.h"                             // component espressif/esp_tinyusb (CONFIG_TINYUSB_CDC_ENABLED=y); tusb.h comes with it
#include "tinyusb_cdc_acm.h"
#endif

#elif defined(STM32F4xx) || defined(STM32F7xx) || defined(STM32H7xx) || defined(STM32G4xx) || defined(STM32L4xx) || defined(STM32L5xx) || defined(STM32U5xx)
#define WB_PLATFORM_ESP32 0
#define WB_PLATFORM_STM32 1
#define WB_PLATFORM_HOST 0

#if defined(STM32F4xx)
#include "stm32f4xx_hal.h"
#elif defined(STM32F7xx)
#include "stm32f7xx_hal.h"
#elif defined(STM32H7xx)
#include "stm32h7xx_hal.h"
#elif defined(STM32G4xx)
#include "stm32g4xx_hal.h"
#elif defined(STM32L4xx)
#include "stm32l4xx_hal.h"
#elif defined(STM32L5xx)
#include "stm32l5xx_hal.h"
#elif defined(STM32U5xx)
#include "stm32u5xx_hal.h"
#endif
#else
#define WB_PLATFORM_ESP32 0
#define WB_PLATFORM_STM32 0
#define WB_PLATFORM_HOST 1
#endif
// The chip by name, and the pins it has: port/chip.h
