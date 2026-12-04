/*
 * This file is part of Windburst Project
 */

#pragma once
#include "platform.h"

// ============================================================================
// Pins and the ADC, given the one-byte pin number of the settings (port/pin_names.h says what it means per chip).
//   apin(p)          the pin number the platform's GPIO functions take (the same number on an ESP32)
//   adc_pin_ok(p)    the pin can measure a voltage
//   adc_read_mv(p)   millivolts at the pin
// ESP32 (ESP-IDF): the ADC oneshot driver at 12 dB attenuation (about 0 .. 3.1 V), 12 bit, through the chip's calibration scheme
//        (curve fitting on the S3 / C-series, line fitting on the classic ESP32), which applies the factory calibration. The unit
//        and the channel of a pin come from the driver (adc_oneshot_io_to_channel); each is set up on its first reading.
//        ADC2 cannot be read while the Wi-Fi is on (the driver says so by failing the reading: 0 mV).
// STM32: 12-bit reading scaled by the supply voltage, which is measured against the internal reference (VREFINT, calibrated
//        in the factory) every 50th reading - a 3.3 V regulator that sits at 3.25 V is then no 1.5 % error on the battery.
// ============================================================================
namespace port {

#if WB_PLATFORM_STM32
inline uint32_t apin(uint8_t p) { return pinNametoDigitalPin((PinName)p); }
inline bool pin_exists(uint8_t p) { return p != 255 && apin(p) < NUM_DIGITAL_PINS; }
inline bool adc_pin_ok(uint8_t p) { return pin_exists(p) && pin_in_pinmap((PinName)p, PinMap_ADC); }
inline uint32_t adc_vdda_mv() {
    static uint32_t vdda = 3300; static uint8_t n = 0;
#if defined(AVREF) && defined(__LL_ADC_CALC_VREFANALOG_VOLTAGE)
    if (n++ % 50 == 0) {
        analogReadResolution(12);
        const uint32_t raw = (uint32_t)analogRead(AVREF);
        if (raw > 0) { const uint32_t v = __LL_ADC_CALC_VREFANALOG_VOLTAGE(raw, LL_ADC_RESOLUTION_12B); if (v > 2500 && v < 3700) vdda = v; }
    }
#else
    (void)n;
#endif
    return vdda;
}
inline uint32_t adc_read_mv(uint8_t p) {
    const uint32_t vdda = adc_vdda_mv();
    analogReadResolution(12);
    return (uint32_t)analogRead(apin(p)) * vdda / 4095u;
}
#elif WB_PLATFORM_ESP32
inline uint8_t apin(uint8_t p) { return p; }
inline bool pin_exists(uint8_t p) { return p != 255 && GPIO_IS_VALID_GPIO((gpio_num_t)p); }
inline bool adc_pin_ok(uint8_t p) {
    adc_unit_t u; adc_channel_t c;
    return pin_exists(p) && adc_oneshot_io_to_channel((int)p, &u, &c) == ESP_OK;
}

__attribute__((always_inline))
static inline void gpio_ll_reset_pin(gpio_dev_t *hw, uint32_t gpio_num) {
    gpio_ll_intr_disable(hw, gpio_num);
    if (GPIO_IS_VALID_OUTPUT_GPIO((gpio_num_t)gpio_num)) {
        gpio_ll_pullup_en(hw, gpio_num);
    }
    gpio_ll_pulldown_dis(hw, gpio_num);
    gpio_ll_input_disable(hw, gpio_num);
    gpio_ll_output_disable(hw, gpio_num);
}

namespace adc_detail {
constexpr int kUnits = 2, kChannels = 10;
struct State {
    adc_oneshot_unit_handle_t unit[kUnits] = {};
    adc_cali_handle_t cali[kUnits][kChannels] = {};
    bool ready[kUnits][kChannels] = {};
};
inline State& state() { static State s; return s; }
inline adc_cali_handle_t calibrate(adc_unit_t u, adc_channel_t c) {
    adc_cali_handle_t h = nullptr;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cf = {};
    cf.unit_id = u; cf.chan = c; cf.atten = ADC_ATTEN_DB_12; cf.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cf, &h) != ESP_OK) h = nullptr;
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t lf = {};
    lf.unit_id = u; lf.atten = ADC_ATTEN_DB_12; lf.bitwidth = ADC_BITWIDTH_DEFAULT;
#if CONFIG_IDF_TARGET_ESP32
    lf.default_vref = 1100;
#endif
    if (adc_cali_create_scheme_line_fitting(&lf, &h) != ESP_OK) h = nullptr;
#else
    (void)u; (void)c;
#endif
    return h;
}
}

// Millivolts at the pin (0 when the pin cannot measure, or the reading failed). Not for an interrupt or the flight loop: the first
// reading of a pin sets its channel up. One thread at a time (the sensor thread).
inline uint32_t adc_read_mv(uint8_t p) {
    using namespace adc_detail;
    adc_unit_t u; adc_channel_t c;
    if (!pin_exists(p) || adc_oneshot_io_to_channel((int)p, &u, &c) != ESP_OK) return 0;
    const int ui = (u == ADC_UNIT_2) ? 1 : 0, ci = (int)c;
    if (ci < 0 || ci >= kChannels) return 0;
    State& s = state();
    if (!s.unit[ui]) {
        adc_oneshot_unit_init_cfg_t uc = {};
        uc.unit_id = u; uc.ulp_mode = ADC_ULP_MODE_DISABLE;
        if (adc_oneshot_new_unit(&uc, &s.unit[ui]) != ESP_OK) { s.unit[ui] = nullptr; return 0; }
    }
    if (!s.ready[ui][ci]) {
        adc_oneshot_chan_cfg_t cc = {};
        cc.atten = ADC_ATTEN_DB_12; cc.bitwidth = ADC_BITWIDTH_DEFAULT;
        if (adc_oneshot_config_channel(s.unit[ui], c, &cc) != ESP_OK) return 0;
        s.cali[ui][ci] = calibrate(u, c);
        s.ready[ui][ci] = true;
    }
    int raw = 0;
    if (adc_oneshot_read(s.unit[ui], c, &raw) != ESP_OK) return 0;
    int mv = 0;
    if (s.cali[ui][ci] && adc_cali_raw_to_voltage(s.cali[ui][ci], raw, &mv) == ESP_OK) return mv > 0 ? (uint32_t)mv : 0u;
    return (uint32_t)raw * 3100u / 4095u;                       // (no calibration for this chip: the nominal full scale of 12 dB)
}
#else
// The PC test build (the stub's Arduino API).
inline uint8_t apin(uint8_t p) { return p; }
inline bool pin_exists(uint8_t p) { return p != 255; }
inline bool adc_pin_ok(uint8_t p) { return digitalPinToAnalogChannel(p) >= 0; }
inline uint32_t adc_read_mv(uint8_t p) { return (uint32_t)analogReadMilliVolts(p); }
#endif

} // namespace port

#if WB_PLATFORM_ESP32
using port::gpio_ll_reset_pin;
#endif // WB_PLATFORM_ESP32