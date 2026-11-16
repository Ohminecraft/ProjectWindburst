/*
 * This file is part of Windburst Project
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include "../../app/led_logic.h"

// ============================================================================
// WS2812 / SK6812 LEDs on one data pin (pins.led), sent through the data line of an I2S transmitter at a 3.2 MHz bit clock: every
// data bit is four stream bits - 1000 for a 0 (0.31 us high), 1110 for a 1 (0.94 us high) - so the timing comes from the I2S clock,
// not from the CPU. GRB order, then 40 zero bytes (100 us low) that latch the strip. The ESP32-S3's RMT transmitters all go to
// DShot with four motors; a flight controller has no other use for I2S, and the SPI buses stay free for sensors and the SD card.
// encode() is portable (test_app); SpiStrip is the ESP32 end.
// ============================================================================
namespace led {

constexpr uint32_t kSpiHz = 3200000;
constexpr size_t kLatchBytes = 40;
inline size_t bytes_for(int n) { return (size_t)n * 12 + kLatchBytes; }

inline size_t encode(const app::Rgb* c, int n, uint8_t* out, size_t cap) {
    if (bytes_for(n) > cap) return 0;
    size_t k = 0;
    for (int i = 0; i < n; i++) {
        const uint8_t v[3] = {c[i].g, c[i].r, c[i].b};
        for (int j = 0; j < 3; j++)
            for (int b = 7; b >= 0; b -= 2) {                    // two data bits per stream byte
                const uint8_t hi = (v[j] >> b) & 1u ? 0xE0 : 0x80, lo = (v[j] >> (b - 1)) & 1u ? 0x0E : 0x08;
                out[k++] = (uint8_t)(hi | lo);
            }
    }
    for (size_t i = 0; i < kLatchBytes; i++) out[k++] = 0;
    return k;
}
// back from stream bytes to colors (the tests check the encoding with it)
inline int decode(const uint8_t* in, size_t n, app::Rgb* c, int max) {
    int leds = 0;
    for (size_t k = 0; k + 12 <= n && leds < max; k += 12) {
        uint8_t v[3] = {};
        bool any = false;
        for (int j = 0; j < 3; j++) for (int q = 0; q < 4; q++) {
            const uint8_t x = in[k + j * 4 + q]; if (x) any = true;
            const uint8_t hi = (x >> 4) == 0xE ? 1 : 0, lo = (x & 0x0F) == 0xE ? 1 : 0;
            v[j] = (uint8_t)((v[j] << 2) | (hi << 1) | lo);
        }
        if (!any) break;
        c[leds].g = v[0]; c[leds].r = v[1]; c[leds].b = v[2]; leds++;
    }
    return leds;
}

// ---- the I2S way: the same bit stream, but the I2S shifts out 32-bit words, MSB first, a left slot then a right slot (stereo, so the
// stream has no gaps): the first byte of the stream is the top byte of the first word. The stream is padded with zero bytes to whole
// stereo frames (two words). 2 slots x 32 bits per frame, so a 50 kHz "sample rate" is the 3.2 MHz bit clock.
constexpr uint32_t kI2sSampleHz = kSpiHz / 64;
constexpr size_t words_for(size_t bytes) { return ((bytes + 7) / 8) * 2; }
inline size_t pack_words(const uint8_t* in, size_t n, uint32_t* out, size_t cap_words) {
    const size_t words = words_for(n);
    if (words > cap_words) return 0;
    for (size_t w = 0; w < words; w++) {
        uint32_t v = 0;
        for (size_t q = 0; q < 4; q++) { const size_t i = w * 4 + q; v = (v << 8) | (i < n ? in[i] : 0u); }
        out[w] = v;
    }
    return words;
}
// back from the words to the byte stream (the tests): always whole words, so the padding comes back as zero bytes
inline size_t unpack_words(const uint32_t* in, size_t words, uint8_t* out, size_t cap) {
    if (words * 4 > cap) return 0;
    for (size_t w = 0; w < words; w++)
        for (size_t q = 0; q < 4; q++) out[w * 4 + q] = (uint8_t)(in[w] >> (24 - 8 * q));
    return words * 4;
}

// ---- the STM32 way (port/stm32/ws2812_stm32.h, Betaflight's ws2811 driver): the pin's timer channel at 800 kHz, a DMA writes the
// compare value of every bit (GRB, MSB first): a 1 is high for 2/3 of the 1.25 us bit (0.83 us), a 0 for 1/3 (0.42 us); after the
// last LED two rows of 0 keep the line low (the latch is the pause until the next picture, 20 ms at 50 pictures a second).
constexpr uint32_t kTimerHz = 800000;
constexpr int kRowTail = 2;
inline int rows_for(int n) { return n * 24 + kRowTail; }
inline uint32_t row_one(uint32_t period) { return (period * 2u + 1u) / 3u; }
inline uint32_t row_zero(uint32_t period) { return (period + 1u) / 3u; }
inline int timer_rows(const app::Rgb* c, int n, uint32_t period, uint32_t* out, int cap) {
    if (n < 0 || rows_for(n) > cap) return 0;
    int k = 0;
    const uint32_t one = row_one(period), zero = row_zero(period);
    for (int i = 0; i < n; i++) {
        const uint8_t v[3] = {c[i].g, c[i].r, c[i].b};
        for (int j = 0; j < 3; j++) for (int b = 7; b >= 0; b--) out[k++] = (v[j] >> b) & 1u ? one : zero;
    }
    for (int t = 0; t < kRowTail; t++) out[k++] = 0;
    return k;
}
// back from the rows to colors (the tests): -1 when a row is neither a clean 1 nor a clean 0
inline int timer_rows_read(const uint32_t* rows, int k, uint32_t period, app::Rgb* c, int max) {
    int leds = 0;
    for (int i = 0; i + 24 <= k && leds < max; i += 24) {
        if (rows[i] == 0) break;
        uint8_t v[3] = {};
        for (int j = 0; j < 3; j++) for (int b = 0; b < 8; b++) {
            const uint32_t x = rows[i + j * 8 + b];
            if (x != row_one(period) && x != row_zero(period)) return -1;
            v[j] = (uint8_t)((v[j] << 1) | (x == row_one(period) ? 1 : 0));
        }
        c[leds].g = v[0]; c[leds].r = v[1]; c[leds].b = v[2]; leds++;
    }
    return leds;
}

} // namespace led
#if WB_PLATFORM_ESP32

namespace led {
// The IDF I2S transmitter (standard mode, master, stereo, 32-bit slots) with DMA. Only the data line is routed (a WS2812 strip has
// no clock: the bits are timed by the bit clock, 4 stream bits per strip bit); BCLK, WS and MCLK are not given to any pin.
// The whole frame is put into the DMA buffers BEFORE the channel starts (preload), and the buffers hold all of it: nothing has to
// be refilled while it runs, so no interrupt or task can make a gap in the frame (a pause of 50 us inside it would latch the strip
// half way). After the frame the buffers are cleared by the driver and the channel is stopped, the line stays low (the trailing
// latch bytes are zeros), which is what the strip waits for. No interrupt runs between two pictures.
// show() sleeps on a semaphore while the DMA sends (about 1.3 ms for 32 LEDs): it does not spin, but the calling task is not free
// during that time, so call it from the LED task, not from the flight loop.
class I2sStrip {
public:
    bool begin(uint8_t pin) {
        if (tx_) return true;
        done_ = xSemaphoreCreateBinary();
        if (!done_) { why_ = "no memory for the LED strip"; return false; }

        i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);   // any free controller
        cc.dma_desc_num = kDescNum;
        cc.dma_frame_num = kDescFrames;
        cc.auto_clear_after_cb = true;                       // a buffer that has been sent is zeroed: whatever runs after the frame is low
        if (i2s_new_channel(&cc, &tx_, nullptr) != ESP_OK) { tx_ = nullptr; release_(); why_ = "no free I2S controller"; return false; }

        i2s_std_config_t sc = {};
        const i2s_std_clk_config_t clk = I2S_STD_CLK_DEFAULT_CONFIG(kI2sSampleHz);          // 50 kHz x 2 slots x 32 bits = 3.2 MHz BCLK
        const i2s_std_slot_config_t slot = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);   // no 1-bit delay
        sc.clk_cfg = clk;
        sc.slot_cfg = slot;
        sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
        sc.gpio_cfg.bclk = I2S_GPIO_UNUSED;
        sc.gpio_cfg.ws = I2S_GPIO_UNUSED;
        sc.gpio_cfg.dout = (gpio_num_t)pin;
        sc.gpio_cfg.din = I2S_GPIO_UNUSED;
        if (i2s_channel_init_std_mode(tx_, &sc) != ESP_OK) { release_(); why_ = "the LED pin could not be routed to the I2S transmitter"; return false; }

        i2s_event_callbacks_t cb = {};
        cb.on_sent = &I2sStrip::on_sent_;
        if (i2s_channel_register_event_callback(tx_, &cb, this) != ESP_OK) { release_(); why_ = "the I2S callback was refused"; return false; }
        return true;
    }
    void end() { release_(); }
    void show(const app::Rgb* c, int n) {
        if (!tx_ || n <= 0) return;
        const size_t k = encode(c, n, bytes_, sizeof(bytes_)); if (!k) return;
        const size_t words = pack_words(bytes_, k, words_, kMaxWords); if (!words) return;
        const size_t len = words * 4;
        size_t loaded = 0;
        if (i2s_channel_preload_data(tx_, words_, len, &loaded) != ESP_OK || loaded != len) { why_ = "the frame did not fit the I2S buffers"; return; }
        xSemaphoreTake(done_, 0);                            // (a give left over from a timed-out frame)
        sent_ = 0;
        need_ = (uint32_t)((len + kDescBytes - 1) / kDescBytes);   // how many DMA buffers carry this frame
        armed_ = true;
        if (i2s_channel_enable(tx_) != ESP_OK) { armed_ = false; why_ = "the I2S channel did not start"; return; }
        xSemaphoreTake(done_, pdMS_TO_TICKS(10));            // the DMA is done after ~1.3 ms; 10 ms only if something is badly wrong
        armed_ = false;
        i2s_channel_disable(tx_);
    }
    const char* why() const { return why_; }
private:
    // ISR (IRAM): counts the DMA buffers that have been sent; the one that carries the end of the frame wakes show().
    static bool IRAM_ATTR on_sent_(i2s_chan_handle_t, i2s_event_data_t*, void* ctx) {
        I2sStrip* s = static_cast<I2sStrip*>(ctx);
        BaseType_t woken = pdFALSE;
        if (s->armed_) {
            s->sent_ = s->sent_ + 1;
            if (s->sent_ >= s->need_) { s->armed_ = false; xSemaphoreGiveFromISR(s->done_, &woken); }
        }
        return woken == pdTRUE;
    }
    void release_() {
        if (tx_) { i2s_del_channel(tx_); tx_ = nullptr; }
        if (done_) { vSemaphoreDelete(done_); done_ = nullptr; }
    }

    static constexpr size_t kMaxLeds = 32;
    static constexpr size_t kMaxBytes = kMaxLeds * 12 + kLatchBytes;                 // 424
    static constexpr size_t kMaxWords = words_for(kMaxBytes);                        // 106 (53 stereo frames)
    static constexpr uint32_t kDescNum = 2;
    static constexpr uint32_t kDescFrames = (uint32_t)((kMaxWords / 2 + kDescNum - 1) / kDescNum);   // 27 frames per DMA buffer
    static constexpr size_t kDescBytes = (size_t)kDescFrames * 8;                    // a stereo 32-bit frame is 8 bytes
    static_assert(kDescNum * kDescBytes >= kMaxWords * 4, "the DMA buffers must hold a whole frame");

    i2s_chan_handle_t tx_ = nullptr;
    SemaphoreHandle_t done_ = nullptr;
    const char* why_ = nullptr;
    volatile bool armed_ = false;
    volatile uint32_t sent_ = 0, need_ = 0;
    uint8_t bytes_[kMaxBytes];
    alignas(4) uint32_t words_[kMaxWords];                   // (copied into the DMA buffers by the driver: any internal RAM will do)
};
using Strip = I2sStrip;
}
#define WB_HAS_LED_STRIP 1
#elif defined(ARDUINO) && WB_PLATFORM_STM32
#include "../../port/stm32/ws2812_stm32.h"
#define WB_HAS_LED_STRIP 1
#else
#define WB_HAS_LED_STRIP 0
#endif