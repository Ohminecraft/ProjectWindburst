/*
 * This file is part of Windburst Project
 */

#pragma once
#include "../config/ram_profile.h"

#include "../port/platform.h"
#include "../port/rtos.h"
#include "../port/gpio.h"
#include "../proto/wbp_server.h"
#include "link_host.h"
#include "tx_queue.h"
#include "../telemetry/mavlink.h"
#include "cli.h"
#include "../hal/motor/esc4way.h"
#if WB_PLATFORM_ESP32
#include <nvs.h>
#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include <esp_timer.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "soc/rtc_cntl_reg.h"                    // RTC_CNTL_OPTION1_REG: restart into the ROM bootloader
#include "driver/uart.h"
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
#endif

// ============================================================================
// Arduino (STM32) / ESP-IDF (ESP32) ends of the app link:
//   SerialTransport  - WBP frames over the link's stream, whichever it is: UART0, USB Serial/JTAG or native USB CDC (TinyUSB).
//                      A queue of its own in front of the port (tx_queue.h): telemetry frames that do not fit are dropped, so a
//                      closed / slow serial monitor can never stall anything, and the port is never asked to wait.
//   NvsStorage       - settings records in NVS flash (Preferences), one key per settings section.
//   LinkTask         - a FreeRTOS task (core 0, low priority) that owns the wbp::Server: reads bytes, answers requests, emits streams.
//                      The flight loop (core 1) is never touched from here; requests cross through app::Exchange.
//                      The same bytes go to app::MspLink (ESC tools: BLHeliSuite32, ESC Configurator); when one of them asks for
//                      ESC passthrough, this task runs the 4-way interface (EspEscPort below) and restarts the firmware after it.
// NOTE: an NVS write stalls flash access on both cores for a few ms. The server only saves while disarmed.
// ============================================================================
// Which port `Serial` is in this build (the board's USB settings decide), and what it carries.
#if WB_PLATFORM_STM32
#if defined(USBCON) && defined(USBD_USE_CDC)
#define WB_LINK_KIND "USB CDC"                   // the chip's own USB (STM32duino: Serial is SerialUSB)
#define WB_LINK_BYTES_PER_S 0u
#else
#define WB_LINK_KIND "UART"
#define WB_LINK_BYTES_PER_S (WB_LINK_BAUD / 10u)
#endif
#elif defined(WB_USB_OTG) && WB_USB_OTG
#define WB_LINK_KIND "native USB (TinyUSB)"     // the link is main.cpp link_stream; the USB stack is started in app_main(), under its name
#define WB_LINK_BYTES_PER_S 60000u
#define WB_LINK_NO_TX_BUFFER 1
#elif defined(ESP_PLATFORM) && WB_LINK_USB_JTAG
#define WB_LINK_KIND "USB Serial/JTAG"
#define WB_LINK_BYTES_PER_S 0u
#else
#define WB_LINK_KIND "UART0"
#define WB_LINK_BYTES_PER_S (WB_LINK_BAUD / 10u)
#endif

// The "kick" (a byte offered to a port whose transmit interrupt had stopped, after kLinkKickMs without room) is off: the IDF drivers
// re-arm their transmit interrupt on every write. The counter stays, LinkTask reports it.
#define WB_LINK_KICK 0
static constexpr uint32_t kLinkKickMs = 50;
static inline volatile uint32_t g_link_kicks = 0;               // how often the port had to be kicked (reported in the app's log)

// The clock of this file, and the byte stream the link talks to. Arduino: millis() / micros() and its Stream. ESP-IDF has neither:
// WbStream is Arduino's Stream reduced to what the link uses, with a class per port below.
#if defined(ESP_PLATFORM)
static inline uint32_t link_now_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }
static inline uint32_t link_now_us() { return (uint32_t)esp_timer_get_time(); }
class WbStream {
public:
    virtual ~WbStream() {}
    virtual int available() = 0;                             // bytes waiting (at least 1 when there is one)
    virtual int read() = 0;                                  // one byte, -1 when none
    virtual size_t write(const uint8_t* d, size_t n) = 0;    // never waits for the host; returns what was taken
    virtual int availableForWrite() = 0;
};

// UART (UART0 on the S3: GPIO43 / 44). The driver's rings are interrupt-fed; a write goes into the TX ring, so the caller asks
// availableForWrite() first (StreamPort::room()): uart_write_bytes() waits when the ring is full.
class UartStream : public WbStream {
public:
    explicit UartStream(uart_port_t n = UART_NUM_0) : n_(n) {}
    bool begin(uint32_t baud, size_t rx_buf, size_t tx_buf) {
        uart_config_t c = {};
        c.baud_rate = (int)baud; c.data_bits = UART_DATA_8_BITS; c.parity = UART_PARITY_DISABLE; c.stop_bits = UART_STOP_BITS_1;
        c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE; c.source_clk = UART_SCLK_DEFAULT;
        if (uart_driver_install(n_, (int)(rx_buf > 256 ? rx_buf : 256), (int)tx_buf, 0, nullptr, 0) != ESP_OK) return false;
        return uart_param_config(n_, &c) == ESP_OK;
    }
    void end() { uart_driver_delete(n_); }
    int available() override { size_t n = 0; return uart_get_buffered_data_len(n_, &n) == ESP_OK ? (int)n : 0; }
    int read() override { uint8_t c; return uart_read_bytes(n_, &c, 1, 0) == 1 ? (int)c : -1; }
    size_t write(const uint8_t* d, size_t n) override { const int w = n ? uart_write_bytes(n_, d, n) : 0; return w > 0 ? (size_t)w : 0; }
    int availableForWrite() override { size_t f = 0; return uart_get_tx_buffer_free_size(n_, &f) == ESP_OK ? (int)f : 0; }
private:
    uart_port_t n_;
};

#if WB_LINK_USB_JTAG
// USB Serial/JTAG (the S3's second USB port). The driver has no "bytes waiting" and no "room" call, and its write takes all of a
// buffer or none (timeout 0: never waits). So: one byte of look-ahead for available(), and at most one USB packet (64 bytes) offered
// per write while a host is connected. Every write re-arms the transmit interrupt in the driver, so no "kick" (WB_LINK_KICK) is
// needed here.
class UsbJtagStream : public WbStream {
public:
    bool begin(size_t rx_buf, size_t tx_buf) {
        usb_serial_jtag_driver_config_t c = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        c.rx_buffer_size = (uint32_t)rx_buf; c.tx_buffer_size = (uint32_t)tx_buf;
        return usb_serial_jtag_driver_install(&c) == ESP_OK;
    }
    int available() override {
        if (pend_ < 0) { uint8_t b; if (usb_serial_jtag_read_bytes(&b, 1, 0) == 1) pend_ = b; }
        return pend_ >= 0 ? 1 : 0;
    }
    int read() override { available(); const int c = pend_; pend_ = -1; return c; }
    size_t write(const uint8_t* d, size_t n) override { return n ? (size_t)usb_serial_jtag_write_bytes(d, n, 0) : 0; }
    int availableForWrite() override { return usb_serial_jtag_is_connected() ? 64 : 0; }
private:
    int pend_ = -1;
};
#endif
#else
static inline uint32_t link_now_ms() { return millis(); }
static inline uint32_t link_now_us() { return micros(); }
typedef Stream WbStream;
#endif

class StreamPort : public app::RawPort {
public:
    explicit StreamPort(WbStream& s) : s_(s) { kick_.after_ms = WB_LINK_KICK ? kLinkKickMs : 0; }
    size_t room() override {
        const uint32_t k = kick_.kicks; const size_t r = kick_.room(s_.availableForWrite(), link_now_ms());
        if (kick_.kicks != k) g_link_kicks = kick_.kicks;
        return r;
    }
    size_t put(const uint8_t* d, size_t n) override { return s_.write(d, n); }
private:
    WbStream& s_; app::StallKick kick_;
};

#if defined(WB_USB_OTG) && WB_USB_OTG
// Native USB (TinyUSB): the app opens the port with DTR and RTS off (they reset an ESP32 on its other USB ports), and some CDC
// helpers send nothing while DTR is off. TinyUSB's FIFO is written directly instead, never more than it has room for (without DTR
// the FIFO would overwrite the oldest bytes). Not mounted: no room.
class TinyUsbPort : public app::RawPort {
public:
    size_t room() override { return tud_ready() ? (size_t)tud_cdc_n_write_available(0) : 0; }
    size_t put(const uint8_t* d, size_t n) override {
        const size_t r = room(); if (n > r) n = r;
        if (!n) return 0;
        const uint32_t k = tud_cdc_n_write(0, d, (uint32_t)n); tud_cdc_n_write_flush(0);
        return k;
    }
};

#if defined(ESP_PLATFORM)
#include "soc/usb_pins.h"
#include "hal/gpio_ll.h"
#include "hal/usb_serial_jtag_ll.h"
#include "hal/clk_gate_ll.h"

// The CDC as a byte stream: reads straight from the TinyUSB FIFO, writes as TinyUsbPort does.
class TinyUsbStream : public WbStream {
public:
    int available() override { return (int)tud_cdc_n_available(0); }
    int read() override { return (int)tud_cdc_n_read_char(0); }
    size_t write(const uint8_t* d, size_t n) override { return port_.put(d, n); }
    int availableForWrite() override { return (int)port_.room(); }
private:
    TinyUsbPort port_;
};

static void hw_cdc_reset_handler(void *arg) {
  portBASE_TYPE xTaskWoken = 0;
  uint32_t usbjtag_intr_status = usb_serial_jtag_ll_get_intsts_mask();
  usb_serial_jtag_ll_clr_intsts_mask(usbjtag_intr_status);

  if (usbjtag_intr_status & USB_SERIAL_JTAG_INTR_BUS_RESET) {
    xSemaphoreGiveFromISR((SemaphoreHandle_t)arg, &xTaskWoken);
  }

  if (xTaskWoken == pdTRUE) {
    portYIELD_FROM_ISR();
  }
}

// Restart into the ROM bootloader (the "1200 baud touch": PlatformIO / esptool before an upload).
// https://github.com/espressif/arduino-esp32/blob/master/cores/esp32/esp32-hal-tinyusb.c#L590
[[noreturn]] static inline void link_restart_to_bootloader() {
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    periph_ll_reset(PERIPH_MODULE_MAX);
    periph_ll_disable_clk_set_rst(PERIPH_MODULE_MAX);
    // Switch to hardware CDC+JTAG
    CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG, (RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL | RTC_CNTL_USB_PAD_ENABLE));

    // Do not use external PHY
    CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PHY_SEL);

    // Release GPIO pins from  CDC+JTAG
    CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);

    // Force the host to re-enumerate (BUS_RESET)
    gpio_ll_output_enable(&GPIO, USBPHY_DM_NUM); gpio_ll_od_enable(&GPIO, USBPHY_DM_NUM);
    gpio_ll_output_enable(&GPIO, USBPHY_DP_NUM); gpio_ll_od_enable(&GPIO, USBPHY_DP_NUM);
    gpio_ll_set_level(&GPIO, USBPHY_DM_NUM, 0); gpio_ll_set_level(&GPIO, USBPHY_DP_NUM, 0);

    // Initialize CDC+JTAG ISR to listen for BUS_RESET
    const usb_serial_jtag_pull_override_vals_t pull_conf = {.dp_pu = 1, .dm_pu = 0, .dp_pd = 0, .dm_pd = 0};
    usb_serial_jtag_ll_phy_enable_pull_override(&pull_conf);
    usb_serial_jtag_ll_phy_disable_pull_override();
    usb_serial_jtag_ll_disable_intr_mask(USB_SERIAL_JTAG_LL_INTR_MASK);
    usb_serial_jtag_ll_clr_intsts_mask(USB_SERIAL_JTAG_LL_INTR_MASK);
    usb_serial_jtag_ll_ena_intr_mask(USB_SERIAL_JTAG_INTR_BUS_RESET);
    intr_handle_t intr_handle = NULL;
    SemaphoreHandle_t reset_sem = xSemaphoreCreateBinary();
    if (reset_sem) {
        if (esp_intr_alloc(ETS_USB_SERIAL_JTAG_INTR_SOURCE, 0, hw_cdc_reset_handler, reset_sem, &intr_handle) != ESP_OK) {
        vSemaphoreDelete(reset_sem);
        reset_sem = NULL;
        }
    }

    // Connect GPIOs to integrated CDC+JTAG
    SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);

    // Wait for BUS_RESET to give us back the semaphore
    if (reset_sem) {
        xSemaphoreTake(reset_sem, 1000 / portTICK_PERIOD_MS);
        usb_serial_jtag_ll_disable_intr_mask(USB_SERIAL_JTAG_LL_INTR_MASK);
        esp_intr_free(intr_handle);
        vSemaphoreDelete(reset_sem);
    }

    esp_restart();
}

// The USB stack under the name from the settings (esp_tinyusb): one CDC-ACM port, VID / PID / strings as given. DTR / RTS never
// restart the chip here (nothing in this stack does): ESC tools and terminals toggle them. on_1200 is called when the host opens
// the port at 1200 baud. Started from a task on core 0 and waited for: the USB interrupt belongs to the core that initialises
// TinyUSB, and core 1 is the flight core. Strings are limited to 31 characters (esp_tinyusb).
namespace link_usb_detail {
    struct Start { const char* manufacturer; const char* product; uint16_t vid, pid, fw; void (*on_1200)(); bool ok; TaskHandle_t waiter; };
    static inline Start g_start;
    static inline void (*g_on_1200)() = nullptr;
    static inline char g_manufacturer[32], g_product[32];
    static inline const char g_lang[2] = {0x09, 0x04};                       // string 0: English (US)
    static inline const char* g_strings[4] = {g_lang, g_manufacturer, g_product, nullptr};   // 3: serial number (NULL: esp_tinyusb fills in the eFuse MAC)
    static inline tusb_desc_device_t g_dev = {};
    static inline const uint8_t g_cfg[] = {
        TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN, 0, 100),
        TUD_CDC_DESCRIPTOR(0, 0, 0x81, 8, 0x02, 0x82, 64),
    };
    static inline void coding_cb(int, cdcacm_event_t* ev) {
        if (ev->type == CDC_EVENT_LINE_CODING_CHANGED && ev->line_coding_changed_data.p_line_coding->bit_rate == 1200 && g_on_1200) g_on_1200();
    }
    static inline void start_task(void*) {
        Start& s = g_start;
        tinyusb_config_t cfg = {};
        cfg.port = TINYUSB_PORT_FULL_SPEED_0;
        cfg.phy.vbus_monitor_io = -1;
        cfg.task.size = 4096; cfg.task.priority = 5; cfg.task.xCoreID = 0;   // (the component's default would put its task on core 1)
        cfg.descriptor.device = &g_dev; cfg.descriptor.string = g_strings; cfg.descriptor.string_count = 4; cfg.descriptor.full_speed_config = g_cfg;
        s.ok = tinyusb_driver_install(&cfg) == ESP_OK;
        if (s.ok) {
            tinyusb_config_cdcacm_t acm = {};
            acm.cdc_port = TINYUSB_CDC_ACM_0; acm.callback_line_coding_changed = &coding_cb;
            s.ok = tinyusb_cdcacm_init(&acm) == ESP_OK;
        }
        xTaskNotifyGive(s.waiter);
        vTaskDelete(nullptr);
    }
}
static inline bool link_usb_otg_begin(const char* manufacturer, const char* product, uint16_t vid, uint16_t pid, uint16_t fw_version, void (*on_1200)()) {
    using namespace link_usb_detail;
    snprintf(g_manufacturer, sizeof(g_manufacturer), "%s", manufacturer);
    snprintf(g_product, sizeof(g_product), "%s", product);
    g_on_1200 = on_1200;
    g_dev.bLength = sizeof(tusb_desc_device_t); g_dev.bDescriptorType = TUSB_DESC_DEVICE; g_dev.bcdUSB = 0x0200;
    g_dev.bDeviceClass = TUSB_CLASS_MISC; g_dev.bDeviceSubClass = MISC_SUBCLASS_COMMON; g_dev.bDeviceProtocol = MISC_PROTOCOL_IAD;
    g_dev.bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE; g_dev.idVendor = vid; g_dev.idProduct = pid; g_dev.bcdDevice = fw_version;
    g_dev.iManufacturer = 1; g_dev.iProduct = 2; g_dev.iSerialNumber = 3; g_dev.bNumConfigurations = 1;
    g_start = Start{manufacturer, product, vid, pid, fw_version, on_1200, false, xTaskGetCurrentTaskHandle()};
    if (xTaskCreatePinnedToCore(&start_task, "wb_usb_start", 4096, nullptr, 5, nullptr, 0) != pdPASS) return false;
    return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000)) != 0 && g_start.ok;
}
#endif
#endif

#if defined(ESP_PLATFORM)
// The stream main.cpp declares for the app link in this build.
#if WB_USB_OTG
typedef TinyUsbStream LinkStream;
#elif WB_LINK_USB_JTAG
typedef UsbJtagStream LinkStream;
#else
typedef UartStream LinkStream;
#endif
#endif

class SerialTransport : public app::QueuedTransport {
public:
    SerialTransport(WbStream& s, uint32_t bytes_per_s) : app::QueuedTransport(port_, bytes_per_s, &SerialTransport::wait_1ms, nullptr), port_(s) {}
private:
    static void wait_1ms(void*) { vTaskDelay(1); }
    StreamPort port_;
};

#include "nvs_storage.h"                     // (NvsStorage: shared with the transmitter, src/main_tx.cpp)

// The 4-way interface on the board: the PC on `Serial` (through the link's transmit queue), the ESC wires bit-banged with the GPIO
// driver. Between their bytes the wires are inputs, pulled up (inside, or by the 2k resistors of a board with motors.ext_pullup).
// lock(): a critical section - one byte on the wire takes 572 us and its bits must come 52 us apart (esc4way.h never holds it longer).
struct EscPins { uint8_t pin[8] = {}; int n = 0; bool pullup = true; };
#if WB_PLATFORM_ESP32
class EspEscPort {
public:
    static constexpr uint32_t kIdleMs = 300000;             // no byte from the PC for 5 minutes: the tool is gone, the firmware restarts
    EspEscPort(WbStream& s, app::QueuedTransport& tx, const EscPins& p) : s_(s), tx_(tx), p_(p) { last_ms_ = link_now_ms(); }
    void begin() {
        for (int i = 0; i < p_.n; i++) {
            const gpio_num_t g = (gpio_num_t)p_.pin[i];
            gpio_reset_pin(g);                                // (takes the pin from the RMT / LEDC output: plain GPIO from here on)
            esp_rom_gpio_connect_out_signal(g, SIG_GPIO_OUT_IDX, false, false);
            gpio_set_level(g, 1);
            gpio_set_direction(g, GPIO_MODE_INPUT);
            if (p_.pullup) gpio_pullup_en(g); else gpio_pullup_dis(g);
            gpio_pulldown_dis(g);
        }
    }
    int host_read() { if (s_.available() > 0) { last_ms_ = link_now_ms(); return s_.read(); } return -1; }
    void host_write(const uint8_t* d, size_t n) { tx_.write(d, n); }
    void host_flush() { for (int i = 0; i < 500 && tx_.queued(); i++) { tx_.pump(); if (tx_.queued()) vTaskDelay(1); } }
    void host_wait() { tx_.pump(); vTaskDelay(1); }
    bool host_alive() { return (uint32_t)(link_now_ms() - last_ms_) < kIdleMs; }
    void esc_input(int c) { gpio_set_direction((gpio_num_t)p_.pin[c], GPIO_MODE_INPUT); }
    void esc_output(int c) { gpio_set_direction((gpio_num_t)p_.pin[c], GPIO_MODE_INPUT_OUTPUT); }
    void esc_hi(int c) { gpio_set_level((gpio_num_t)p_.pin[c], 1); }
    void esc_lo(int c) { gpio_set_level((gpio_num_t)p_.pin[c], 0); }
    bool esc_is_hi(int c) { return gpio_get_level((gpio_num_t)p_.pin[c]) != 0; }
    uint32_t micros() { return link_now_us(); }
    void lock() { portENTER_CRITICAL(&mux_); }
    void unlock() { portEXIT_CRITICAL(&mux_); }
private:
    WbStream& s_; app::QueuedTransport& tx_; EscPins p_; uint32_t last_ms_ = 0; portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};
#else
class EspEscPort {                                          // (the name stays: one class per chip, picked at compile time)
public:
    static constexpr uint32_t kIdleMs = 300000;
    EspEscPort(WbStream& s, app::QueuedTransport& tx, const EscPins& p) : s_(s), tx_(tx), p_(p) { last_ms_ = link_now_ms(); }
    void begin() {                                            // STM32: the motor timers let go of the pins, plain GPIO from here on
        for (int i = 0; i < p_.n; i++) { pin_[i] = (PinName)p_.pin[i]; pinMode(port::apin(p_.pin[i]), p_.pullup ? INPUT_PULLUP : INPUT); }
    }
    int host_read() { if (s_.available() > 0) { last_ms_ = link_now_ms(); return s_.read(); } return -1; }
    void host_write(const uint8_t* d, size_t n) { tx_.write(d, n); }
    void host_flush() { for (int i = 0; i < 500 && tx_.queued(); i++) { tx_.pump(); if (tx_.queued()) vTaskDelay(1); } }
    void host_wait() { tx_.pump(); vTaskDelay(1); }
    bool host_alive() { return (uint32_t)(link_now_ms() - last_ms_) < kIdleMs; }
    void esc_input(int c) { pinMode(port::apin(p_.pin[c]), p_.pullup ? INPUT_PULLUP : INPUT); }
    void esc_output(int c) { pinMode(port::apin(p_.pin[c]), OUTPUT); }
    void esc_hi(int c) { digitalWriteFast(pin_[c], HIGH); }
    void esc_lo(int c) { digitalWriteFast(pin_[c], LOW); }
    bool esc_is_hi(int c) { return digitalReadFast(pin_[c]) != 0; }
    uint32_t micros() { return ::micros(); }
    void lock() { crit_.hard_lock(); }                       // (bit timing: not even the USB interrupt in between)
    void unlock() { crit_.hard_unlock(); }
private:
    WbStream& s_; app::QueuedTransport& tx_; EscPins p_; uint32_t last_ms_ = 0; PinName pin_[8] = {}; port::Critical crit_;
};
#endif

class LinkTask {
public:
    LinkTask(wbp::Server& server, WbStream& port, app::QueuedTransport& tx) : server_(server), port_(port), tx_(tx) {}
    // ESC passthrough: the MSP side, and who knows the motor pins (called once the flight side has let go of them)
    using EscPinsFn = void (*)(EscPins&);
    void set_msp(app::MspLink* m, EscPinsFn pins) { msp_ = m; pins_ = pins; }
    // The command line (cli.h): a terminal on the serial port sends '#' between two frames.
    void set_cli(app::Cli* cli) { cli_ = cli; }
    // ESC passthrough: what the session did is written here (memory a software restart leaves alone: main.cpp reads it at the next
    // boot and puts it into the boot report)
    void set_trace(esc4way::Trace* t) { trace_ = t; }

    // stack: the server keeps two ~520 byte frame buffers on the stack while answering, a log download another ~1 kB, and the
    // SD card's file system (FatFs with long file names on the stack) about 2 kB below that when a file is opened / listed / read
    bool start(int core = 0, int priority = (int)port::kPrioLink) { return port::task_create(&LinkTask::entry, "wb_link", WB_LOW_RAM ? 6144 : 14000, this, (UBaseType_t)priority, &handle_, core); }

    static void wait_1ms(void*) { vTaskDelay(1); }           // app::Exchange::WaitFn
    static uint32_t now_ms() { return link_now_ms(); }

private:
    static void entry(void* self) { static_cast<LinkTask*>(self)->run(); }
    void run() {
        uint32_t last_rx = link_now_ms(), kicks = g_link_kicks;
        for (;;) {
            if (g_link_kicks != kicks) {                          // the port was stuck and had to be kicked: say so (it shows up in the app's log once it flows)
                char line[96]; snprintf(line, sizeof(line), "link: the USB port took nothing for %lu ms and was restarted (%lu times since boot)", (unsigned long)kLinkKickMs, (unsigned long)g_link_kicks);
                kicks = g_link_kicks; server_.log(2, line);
            }
            uint8_t buf[128]; int n = 0;
            while (n < (int)sizeof(buf) && port_.available() > 0) buf[n++] = (uint8_t)port_.read();
            const uint32_t now = link_now_ms();
            if (n > 0) {
                last_rx = now;
                for (int i = 0; i < n; i++) {                       // byte by byte: a '#' between two frames opens the command line
                    if (cli_ && cli_->active()) { cli_->feed(buf[i]); continue; }
                    if (cli_ && app::Cli::opens(buf[i], server_.rx_mid_frame() || (msp_ && msp_->mid_frame()))) { cli_->enter(); continue; }
                    server_.on_byte(buf[i]);
                    if (msp_) if (const uint8_t escs = msp_->on_byte(buf[i])) passthrough(escs);     // (does not return)
                }
            }
            if (n == 0 && (uint32_t)(now - last_rx) > 20u) { server_.on_idle(); last_rx = now; }   // a half-received frame is given up after 20 ms of silence
            if (!cli_ || !cli_->active()) server_.tick(now);     // (no stream frames into a terminal)
            tx_.pump();
            vTaskDelay(1);
        }
    }
    // The 4-way interface until the PC tool says goodbye (or is silent for 5 minutes), then a restart: the motor output, its RMT
    // channels and timers start afresh - simpler and safer than handing the pins back to a running driver.
    void passthrough(uint8_t escs) {
        tx_.pump(); for (int i = 0; i < 200 && tx_.queued(); i++) { vTaskDelay(1); tx_.pump(); }     // the MSP answer goes out first
        EscPins p; if (pins_) pins_(p);
        if (p.n > (int)escs) p.n = escs;
        EspEscPort port(port_, tx_, p); port.begin();
        esc4way::Interface<EspEscPort> itf(port, p.n); itf.begin();
        if (trace_) { trace_->start(); itf.set_trace(trace_); }
        itf.run();
        port.host_flush(); vTaskDelay(50);
        port::restart();
    }
    wbp::Server& server_; WbStream& port_; app::QueuedTransport& tx_; TaskHandle_t handle_ = nullptr;
    app::MspLink* msp_ = nullptr; EscPinsFn pins_ = nullptr;
    app::Cli* cli_ = nullptr; esc4way::Trace* trace_ = nullptr;
};