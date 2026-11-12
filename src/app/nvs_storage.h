/*
 * This file is part of Windburst Project
 */

#pragma once
#include "../port/platform.h"
#include "../proto/settings_store.h"

// The settings in the ESP32's NVS (Preferences), one key per section record (proto/settings_store.h). The flight controller
// (main.cpp) and the DIY transmitter (main_tx.cpp) both keep theirs here.
#if WB_PLATFORM_ESP32
#include <nvs.h>
#include <nvs_flash.h>
class NvsStorage : public wbp::Storage {
public:
    bool begin(const char* ns = "windburst") {
        if (ok_) return true;
        esp_err_t err = nvs_flash_init();
        if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            if (nvs_flash_erase() != ESP_OK) return false;
            err = nvs_flash_init();
        }
        if (err != ESP_OK) return false;
        ok_ = (nvs_open(ns, NVS_READWRITE, &nvs_) == ESP_OK);
        return ok_;
    }

    void end() {
        if (ok_) { nvs_close(nvs_); ok_ = false; }
    }

    int read(const char* key, uint8_t* buf, size_t cap) override {
        if (!ok_) return -1;
        size_t len = 0;
        if (nvs_get_blob(nvs_, key, nullptr, &len) != ESP_OK) return -1;
        if (len == 0 || len > cap) return -1;
        if (nvs_get_blob(nvs_, key, buf, &len) != ESP_OK) return -1;
        return (int)len;
    }

    bool write(const char* key, const uint8_t* data, size_t n) override {
        if (!ok_ || n == 0 || n > 2048) return false;
        if (nvs_set_blob(nvs_, key, data, n) != ESP_OK) return false;
        return nvs_commit(nvs_) == ESP_OK;
    }

private:
    nvs_handle_t nvs_ = 0;
    bool ok_ = false;
};
#endif  // WB_PLATFORM_ESP32
