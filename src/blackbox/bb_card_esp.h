/*
 * This file is part of Windburst Project
 */

#pragma once

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <dirent.h>
#include <unistd.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/sdspi_host.h"
#include "soc/soc_caps.h"
#if SOC_SDMMC_HOST_SUPPORTED
#include "driver/sdmmc_host.h"
#endif
#if CONFIG_SPIRAM
#include "esp_psram.h"
#endif
#include "bb_card.h"
#include "../port/clock.h"
#include "../config/hardware_config.h"

// ============================================================================
// The SD card on the ESP32 (ESP-IDF FatFs over the VFS: sdspi / sdmmc host + esp_vfs_fat), as the bb::FileStore the flight log
// writes to. Files are used through stdio (fopen / fwrite / fsync) on the mount point.
//
//   SPI mode    4 wires: CS, SCK, MOSI (card DI), MISO (card DO). Works with every card socket / breakout.
//               Uses the SECOND general-purpose SPI bus (SPI3_HOST; the first one belongs to the IMU), started here with DMA: the card
//               never shares wires with the gyro. A PMW3901 on that bus (flow_sensor.h) refuses to start while the card is on it.
//   SDMMC 1-bit 3 wires: CLK, CMD, D0 (the same three card pads as SCK, DI, DO). Faster and does not busy-wait.
//               The card needs pull-ups (10k to 3.3 V) on CMD and D0, and its DAT3 / CS pad held HIGH. ESP32-S3 / ESP32 only.
//
// Pins: HardwareConfig::getSdCardPins() (app: Pins tab, sd_cs / sd_clk / sd_cmd / sd_d0).
// Files: FAT16 / FAT32 (a 64 GB+ card must be formatted as FAT32), directory /wblog, long file names (CONFIG_FATFS_LFN_HEAP).
// Needs the components fatfs, sdmmc, esp_driver_sdspi, esp_driver_sdmmc and esp_driver_spi.
//
// SdCardTask is the writer task (see bb_card.h): core 0, lowest application priority, calls CardLog::work().
// ============================================================================
class SdFileStore : public bb::FileStore {
public:
    enum Mode : uint8_t { MODE_SPI, MODE_SDMMC_1BIT };
    void configure(uint8_t mode, uint8_t mhz) override { mode_ = mode; mhz_ = mhz < 1 ? 1 : (mhz > 40 ? 40 : mhz); }

    bool mount() override {
        unmount();
        uint8_t pin[4]; hw_.getSdCardPins(pin);
        if (pin[1] == GPIO_UNUSED || pin[2] == GPIO_UNUSED || pin[3] == GPIO_UNUSED) { why_ = "SD card pins not set (app: Pins tab, sd_clk / sd_cmd / sd_d0)"; return false; }
        esp_vfs_fat_mount_config_t mc = {};
        mc.format_if_mount_failed = false; mc.max_files = 4; mc.allocation_unit_size = 16 * 1024;
        if (mode_ == MODE_SPI) {
            if (pin[0] == GPIO_UNUSED) { why_ = "SD card CS pin not set (app: Pins tab, sd_cs)"; return false; }
            spi_bus_config_t bc = {};
            bc.mosi_io_num = pin[2]; bc.miso_io_num = pin[3]; bc.sclk_io_num = pin[1];     // (card DI = CMD pad, card DO = D0 pad)
            bc.quadwp_io_num = -1; bc.quadhd_io_num = -1;
            bc.data4_io_num = -1; bc.data5_io_num = -1; bc.data6_io_num = -1; bc.data7_io_num = -1;
            bc.max_transfer_sz = 4000;
            if (spi_bus_initialize(kSpiHost, &bc, SPI_DMA_CH_AUTO) != ESP_OK) { why_ = "the second SPI bus did not start (already used by a barometer or a flow sensor on SPI?)"; return false; }
            spi_owned_ = true;
            sdmmc_host_t host = SDSPI_HOST_DEFAULT();
            host.slot = kSpiHost; host.max_freq_khz = (int)mhz_ * 1000;
            sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
            slot.gpio_cs = (gpio_num_t)pin[0]; slot.host_id = kSpiHost;
            if (esp_vfs_fat_sdspi_mount(kSpiMount, &host, &slot, &mc, &card_) != ESP_OK) {
                card_ = nullptr; release_bus();
                why_ = "no usable SD card on SPI (card inserted? FAT32 formatted - not exFAT? wiring? lower blackbox.sd_mhz)"; return false;
            }
            mp_ = kSpiMount;
        } else {
#if SOC_SDMMC_HOST_SUPPORTED
            sdmmc_host_t host = SDMMC_HOST_DEFAULT();
            host.max_freq_khz = (int)mhz_ * 1000;
            sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
            slot.width = 1;
#if SOC_SDMMC_USE_GPIO_MATRIX
            slot.clk = (gpio_num_t)pin[1]; slot.cmd = (gpio_num_t)pin[2]; slot.d0 = (gpio_num_t)pin[3];
#endif
            if (esp_vfs_fat_sdmmc_mount(kMmcMount, &host, &slot, &mc, &card_) != ESP_OK) {
                card_ = nullptr;
                why_ = "no usable SD card on SDMMC (card inserted? FAT32 formatted - not exFAT? pull-ups on CMD / D0, DAT3 high?)"; return false;
            }
            mp_ = kMmcMount;
#else
            why_ = "this chip has no SDMMC interface: use SPI mode"; return false;
#endif
        }
        char d[48]; dir_path(d, sizeof(d));
        struct stat st;
        if (stat(d, &st) != 0 && mkdir(d, 0777) != 0 && errno != EEXIST) { why_ = "cannot create the log directory on the card (write protected?)"; unmount(); return false; }
        why_ = "";
        return true;
    }
    void unmount() override {
        close_write(); close_read();
        rd_number_ = 0;
        if (card_) { esp_vfs_fat_sdcard_unmount(mp_, card_); card_ = nullptr; }
        release_bus();
        mp_ = "";
    }
    bool alive() override {
        if (!card_) return false;
        char d[48]; dir_path(d, sizeof(d));
        struct stat st;
        return stat(d, &st) == 0 && S_ISDIR(st.st_mode);
    }
    uint64_t total_bytes() override { uint64_t t = 0, f = 0; return card_ && esp_vfs_fat_info(mp_, &t, &f) == ESP_OK ? t : 0; }
    uint64_t free_bytes() override { uint64_t t = 0, f = 0; return card_ && esp_vfs_fat_info(mp_, &t, &f) == ESP_OK ? f : 0; }
    bool list(ListFn fn, void* ctx) override {
        if (!card_) return false;
        char d[48]; dir_path(d, sizeof(d));
        DIR* dir = opendir(d);
        if (!dir) return false;
        while (struct dirent* e = readdir(dir)) {
            if (e->d_type == DT_DIR) continue;
            const uint32_t n = bb::card_file_number(e->d_name);
            if (!n) continue;
            char p[96]; snprintf(p, sizeof(p), "%s/%s", d, e->d_name);
            struct stat st;
            if (stat(p, &st) == 0) fn(ctx, n, (uint32_t)st.st_size);
        }
        closedir(dir);
        return true;
    }
    bool open_write(uint32_t number) override {
        if (!card_) return false;
        close_write(); close_read(); rd_number_ = 0;
        char p[96]; path(number, p, sizeof(p));
        wr_ = fopen(p, "wb");
        if (wr_) setvbuf(wr_, nullptr, _IONBF, 0);              // (CardLog hands over 4 kB chunks: they go to FatFs as they are)
        return wr_ != nullptr;
    }
    bool write(const uint8_t* d, uint32_t n) override { return wr_ && fwrite(d, 1, n, wr_) == n; }
    bool sync() override { return wr_ && fflush(wr_) == 0 && fsync(fileno(wr_)) == 0; }     // a dead card shows up as a short write() or a failed sync
    void close_write() override { if (wr_) { fclose(wr_); wr_ = nullptr; } }
    bool read(uint32_t number, uint32_t offset, uint8_t* buf, uint32_t n) override {
        if (!card_) return false;
        if (!rd_ || rd_number_ != number) {                       // a download reads one file from start to end: keep it open
            close_read();
            char p[96]; path(number, p, sizeof(p));
            rd_ = fopen(p, "rb"); rd_number_ = number; rd_pos_ = 0;
            if (!rd_) { rd_number_ = 0; return false; }
            setvbuf(rd_, nullptr, _IOFBF, 4096);
        }
        if (rd_pos_ != offset && fseek(rd_, (long)offset, SEEK_SET) != 0) return false;
        const size_t got = fread(buf, 1, n, rd_);
        rd_pos_ = offset + (uint32_t)got;
        return got == n;
    }
    bool remove(uint32_t number) override {
        if (!card_) return false;
        if (rd_ && rd_number_ == number) { close_read(); rd_number_ = 0; }
        char p[96]; path(number, p, sizeof(p));
        return unlink(p) == 0;
    }
    const char* name() const override { return mode_ == MODE_SPI ? "sd-spi" : "sd-mmc"; }
    const char* why() const override { return why_; }

private:
    static constexpr spi_host_device_t kSpiHost = SPI3_HOST;      // the second bus (SPI_DEVICE_1)
    static constexpr const char* kSpiMount = "/sd";
    static constexpr const char* kMmcMount = "/sdcard";

    void dir_path(char* out, size_t cap) const { snprintf(out, cap, "%s%s", mp_, bb::kCardDir); }
    void path(uint32_t number, char* out, size_t cap) const {
        const int n = snprintf(out, cap, "%s%s/", mp_, bb::kCardDir);
        bb::card_file_name(number, out + n, cap - (size_t)n);
    }
    void close_read() { if (rd_) { fclose(rd_); rd_ = nullptr; } }
    void release_bus() { if (spi_owned_) { spi_bus_free(kSpiHost); spi_owned_ = false; } }

    HardwareConfig hw_;
    sdmmc_card_t* card_ = nullptr;
    FILE* wr_ = nullptr; FILE* rd_ = nullptr;
    const char* mp_ = "";
    uint32_t rd_number_ = 0, rd_pos_ = 0;
    uint8_t mode_ = MODE_SPI, mhz_ = 20; bool spi_owned_ = false; const char* why_ = "";
};

class RtosLock : public bb::Lock {
public:
    RtosLock() { m_ = xSemaphoreCreateMutex(); }
    void lock() override { if (m_) xSemaphoreTake(m_, portMAX_DELAY); }
    void unlock() override { if (m_) xSemaphoreGive(m_); }
private:
    SemaphoreHandle_t m_ = nullptr;
};

class SdCardTask {
public:
    explicit SdCardTask(bb::CardLog& card) : card_(card) {}
    // Below the link task in importance, but on the same core 0: the flight loop on core 1 never waits for the card.
    bool start(int core = 0, int priority = 1) { return xTaskCreatePinnedToCore(&SdCardTask::entry, "wb_sd", 8192, this, priority, &handle_, core) == pdPASS; }

    // The write buffer: 512 kB of PSRAM when the module has some, otherwise 32 kB of internal RAM.
    static uint32_t give_buffer(bb::CardLog& card) {
        uint8_t* mem = nullptr; uint32_t size = 0;
#if CONFIG_SPIRAM
        if (esp_psram_get_size() > 0) { size = 512u * 1024u; mem = (uint8_t*)heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
#endif
        if (!mem) { size = 32u * 1024u; mem = (uint8_t*)heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); }
        if (!mem) size = 0;
        card.set_buffer(mem, size);
        return size;
    }

private:
    static void entry(void* self) { static_cast<SdCardTask*>(self)->run(); }
    void run() {
        for (;;) {
            if (card_.enabled() && !card_.buffer_size()) give_buffer(card_);     // the card was selected in the app after boot
            const bool busy = card_.work(millis());
            vTaskDelay(busy ? 1 : 4);
        }
    }
    bb::CardLog& card_; TaskHandle_t handle_ = nullptr;
};