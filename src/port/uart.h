/*
 * This file is part of Windburst Project
 */

#pragma once
#include "platform.h"
#include <stdint.h>

#if WB_PLATFORM_STM32
#include "pinmap.h"
#elif defined(ESP_PLATFORM)
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "soc/soc_caps.h"
#include "driver/uart.h"
#endif

// ============================================================================
// A UART of the flight controller (receiver, GPS, optical flow) with its pins chosen at run time.
//
//   port::SerialPort       ESP32: a class over the IDF UART driver (port::serial0 / serial1 / serial2, a ring buffer per direction
//                          in the driver, interrupt fed); STM32: a Uart whose instance (USART1, UART4 ...)
//                          is whatever peripheral the two pins belong to - on an STM32 a UART cannot be put on just any pin.
//   uart_begin(...)        pins, baud, frame format, inverted lines (SBUS)
//   uart_set_baud(...)     another baud on the same pins (GPS auto baud)
//   uart_read(...)         up to n bytes that are already there, never waits
//   uart_room(...)         bytes a write() takes now without waiting (telemetry fills no more than that)
//
// STM32 notes (STM32duino 3.0):
//   * the receive buffer is SERIAL_RX_BUFFER_SIZE for every port (platformio.ini sets 1024: 24 ms of CRSF at 420 kbaud);
//   * the driver needs a TX pin. A receiver wired with RX only gets a TX pin of the same UART that nothing else uses (not USB,
//     not SWD) for the start, then the transmitter is switched off and that pin is an input again;
//   * there is no error callback: uartOverflows() / uartLineErrors() stay 0 on this chip.
// ============================================================================
#if defined(ESP_PLATFORM)
// The frame formats (data bits 5 .. 8, parity N / E / O, stop bits 1 / 2): SERIAL_8N1, SERIAL_8E2 ... as numbers uart_begin() takes.
namespace port { constexpr uint32_t serial_format(int data, char parity, int stop) {
    return 0x100u | ((uint32_t)(data - 5) & 3u) | ((parity == 'E' ? 1u : parity == 'O' ? 2u : 0u) << 2) | ((stop == 2 ? 1u : 0u) << 4);
} }
constexpr uint32_t SERIAL_5N1 = port::serial_format(5, 'N', 1);
constexpr uint32_t SERIAL_5N2 = port::serial_format(5, 'N', 2);
constexpr uint32_t SERIAL_5E1 = port::serial_format(5, 'E', 1);
constexpr uint32_t SERIAL_5E2 = port::serial_format(5, 'E', 2);
constexpr uint32_t SERIAL_5O1 = port::serial_format(5, 'O', 1);
constexpr uint32_t SERIAL_5O2 = port::serial_format(5, 'O', 2);
constexpr uint32_t SERIAL_6N1 = port::serial_format(6, 'N', 1);
constexpr uint32_t SERIAL_6N2 = port::serial_format(6, 'N', 2);
constexpr uint32_t SERIAL_6E1 = port::serial_format(6, 'E', 1);
constexpr uint32_t SERIAL_6E2 = port::serial_format(6, 'E', 2);
constexpr uint32_t SERIAL_6O1 = port::serial_format(6, 'O', 1);
constexpr uint32_t SERIAL_6O2 = port::serial_format(6, 'O', 2);
constexpr uint32_t SERIAL_7N1 = port::serial_format(7, 'N', 1);
constexpr uint32_t SERIAL_7N2 = port::serial_format(7, 'N', 2);
constexpr uint32_t SERIAL_7E1 = port::serial_format(7, 'E', 1);
constexpr uint32_t SERIAL_7E2 = port::serial_format(7, 'E', 2);
constexpr uint32_t SERIAL_7O1 = port::serial_format(7, 'O', 1);
constexpr uint32_t SERIAL_7O2 = port::serial_format(7, 'O', 2);
constexpr uint32_t SERIAL_8N1 = port::serial_format(8, 'N', 1);
constexpr uint32_t SERIAL_8N2 = port::serial_format(8, 'N', 2);
constexpr uint32_t SERIAL_8E1 = port::serial_format(8, 'E', 1);
constexpr uint32_t SERIAL_8E2 = port::serial_format(8, 'E', 2);
constexpr uint32_t SERIAL_8O1 = port::serial_format(8, 'O', 1);
constexpr uint32_t SERIAL_8O2 = port::serial_format(8, 'O', 2);
#endif

namespace port {

#if defined(ESP_PLATFORM)
// One UART of the chip over the IDF driver. The methods are the ones the drivers call on a serial port: available / read / write /
// availableForWrite / flush, and the sizes of the driver's rings, set before begin(). Nothing here waits for the other side:
// read() and available() look at what is in the ring, and a write goes into the TX ring (the caller asks availableForWrite()
// first - telemetry fills no more than the room it has).
class SerialPort {
public:
    explicit SerialPort(uart_port_t n) : n_(n) {}
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    void setRxBufferSize(size_t n) { rx_buf_ = n; }               // (the driver wants more than the 128-byte FIFO: at least 256)
    void setTxBufferSize(size_t n) { tx_buf_ = n; }               // (0 would make every write wait for the wire: 256 is the least here)

    // rx / tx: the GPIO number, or -1 for "leave as it is". invert: both lines inverted (SBUS).
    bool begin(uint32_t baud, uint32_t format, int rx, int tx, bool invert) {
        end();
        uart_config_t c = {};
        c.baud_rate = (int)baud;
        c.data_bits = (uart_word_length_t)(format & 3u);
        const uint32_t par = (format >> 2) & 3u;
        c.parity = par == 1 ? UART_PARITY_EVEN : par == 2 ? UART_PARITY_ODD : UART_PARITY_DISABLE;
        c.stop_bits = ((format >> 4) & 1u) ? UART_STOP_BITS_2 : UART_STOP_BITS_1;
        c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        c.source_clk = UART_SCLK_DEFAULT;
        const int rxb = (int)(rx_buf_ > 256 ? rx_buf_ : 256), txb = (int)(tx_buf_ > 256 ? tx_buf_ : 256);
        const int evq = count_errors_ ? 64 : 0;                    // (the driver's event queue: only for a port whose errors are counted)
        events_ = nullptr; ovf_ = line_ = 0;
        if (uart_driver_install(n_, rxb, txb, evq, evq ? &events_ : nullptr, 0) != ESP_OK) return false;
        installed_ = true;
        if (uart_param_config(n_, &c) != ESP_OK || uart_set_pin(n_, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) { end(); return false; }
        uart_set_line_inverse(n_, invert ? (UART_SIGNAL_RXD_INV | UART_SIGNAL_TXD_INV) : UART_SIGNAL_INV_DISABLE);
        uart_set_rx_timeout(n_, 2);                                // the line idle for 2 symbols: what has arrived is in the ring, a frame is not held back
        if (rx_full_) uart_set_rx_full_threshold(n_, rx_full_);
        started_ = true;
        return true;
    }
    void end() {
        if (installed_) { uart_driver_delete(n_); installed_ = false; }
        started_ = false; pend_ = -1;
    }
    void updateBaudRate(uint32_t baud) { if (started_) uart_set_baudrate(n_, baud); }

    // The RX FIFO level (of the hardware's 128 bytes) at which the driver is called; the driver's own default is 120.
    void setRxFIFOFull(uint8_t n) { rx_full_ = n; if (started_ && n) uart_set_rx_full_threshold(n_, n); }

    // Counting what goes wrong on the wire: the RX ring or the FIFO overflowed (bytes lost: the reader was too late), a framing or a
    // parity error (noise, wrong baud). Switch it on BEFORE begin(); the driver reports them in an event queue that pollErrors()
    // empties - the owner of the port calls it about once a millisecond. (Off by default: a queue nobody empties only fills up.)
    void countErrors(bool on) { count_errors_ = on; }
    void pollErrors() {
        if (!events_) return;
        uart_event_t e;
        while (xQueueReceive(events_, &e, 0) == pdTRUE) {
            if (e.type == UART_FIFO_OVF || e.type == UART_BUFFER_FULL) ovf_++;
            else if (e.type == UART_FRAME_ERR || e.type == UART_PARITY_ERR) line_++;
        }
    }
    uint32_t overflows() const { return ovf_; }
    uint32_t lineErrors() const { return line_; }
    void resetErrors() { ovf_ = line_ = 0; }
    explicit operator bool() const { return started_; }

    int available() {
        size_t n = 0;
        if (started_) uart_get_buffered_data_len(n_, &n);
        return (int)n + (pend_ >= 0 ? 1 : 0);
    }
    int read() {
        if (pend_ >= 0) { const int c = pend_; pend_ = -1; return c; }
        uint8_t c;
        return started_ && uart_read_bytes(n_, &c, 1, 0) == 1 ? (int)c : -1;
    }
    int peek() {                                                   // (the driver cannot look: one byte is held here)
        if (pend_ < 0 && started_) { uint8_t c; if (uart_read_bytes(n_, &c, 1, 0) == 1) pend_ = c; }
        return pend_;
    }
    size_t read(uint8_t* buf, size_t n) {
        size_t k = 0;
        if (n && pend_ >= 0) { buf[k++] = (uint8_t)pend_; pend_ = -1; }
        if (started_ && k < n) { const int r = uart_read_bytes(n_, buf + k, (uint32_t)(n - k), 0); if (r > 0) k += (size_t)r; }
        return k;
    }
    size_t write(uint8_t b) { return write(&b, 1); }
    size_t write(const uint8_t* d, size_t n) {
        if (!started_ || !n) return 0;
        const int w = uart_write_bytes(n_, d, n);
        return w > 0 ? (size_t)w : 0u;
    }
    int availableForWrite() {
        size_t f = 0;
        return started_ && uart_get_tx_buffer_free_size(n_, &f) == ESP_OK ? (int)f : 0;
    }
    void flush() { if (started_) uart_wait_tx_done(n_, pdMS_TO_TICKS(100)); }

private:
    uart_port_t n_;
    size_t rx_buf_ = 256, tx_buf_ = 256;
    int pend_ = -1;
    bool installed_ = false, started_ = false, count_errors_ = false;
    QueueHandle_t events_ = nullptr; uint32_t ovf_ = 0, line_ = 0; uint8_t rx_full_ = 0;
};

inline SerialPort serial0(UART_NUM_0);
inline SerialPort serial1(UART_NUM_1);
#if SOC_UART_HP_NUM > 2
inline SerialPort serial2(UART_NUM_2);
#endif

inline bool uart_begin(SerialPort& u, uint32_t baud, uint32_t config, uint8_t rx, uint8_t tx, bool invert, size_t rx_buffer) {
    if (rx_buffer) u.setRxBufferSize(rx_buffer);
    return u.begin(baud, config, rx == 255 ? -1 : (int)rx, tx == 255 ? -1 : (int)tx, invert);
}
inline void uart_set_baud(SerialPort& u, uint32_t baud) { u.flush(); u.updateBaudRate(baud); }
inline size_t uart_read(SerialPort& u, uint8_t* buf, size_t n) { return u.read(buf, n); }
inline size_t uart_room(SerialPort& u) { const int r = u.availableForWrite(); return r > 0 ? (size_t)r : 0u; }
inline const char* uart_name(SerialPort&) { return ""; }

#elif !WB_PLATFORM_STM32
// The PC test build (the stub's HardwareSerial).
using SerialPort = HardwareSerial;

inline bool uart_begin(SerialPort& u, uint32_t baud, uint32_t config, uint8_t rx, uint8_t tx, bool invert, size_t rx_buffer) {
    if (rx_buffer) u.setRxBufferSize(rx_buffer);
    u.begin(baud, config, rx == 255 ? -1 : (int)rx, tx == 255 ? -1 : (int)tx, invert);
    return true;
}
inline void uart_set_baud(SerialPort& u, uint32_t baud) { u.flush(); u.updateBaudRate(baud); }
inline size_t uart_read(SerialPort& u, uint8_t* buf, size_t n) { return u.read(buf, n); }
inline size_t uart_room(SerialPort& u) { const int r = u.availableForWrite(); return r > 0 ? (size_t)r : 0u; }
inline const char* uart_name(SerialPort&) { return ""; }

#else
class SerialPort : public Uart {
public:
    SerialPort() : Uart(NC, NC) { _rx_invert = _tx_invert = _data_invert = false; }
    void set_invert(bool on) { _rx_invert = _tx_invert = on; }
    bool started = false;
    uint32_t config = SERIAL_8N1;
    bool tx_borrowed = false;                                 // TX pin only lent for the start (see above)
    PinName tx_pin = NC;
};

inline const char* uart_name(SerialPort& u) {
    if (!u.started) return "";
    const USART_TypeDef* i = u.getHandle()->Instance;
#define WB_UART_NAME(X) if (i == X) return #X;
#if defined(USART1)
    WB_UART_NAME(USART1)
#endif
#if defined(USART2)
    WB_UART_NAME(USART2)
#endif
#if defined(USART3)
    WB_UART_NAME(USART3)
#endif
#if defined(UART4)
    WB_UART_NAME(UART4)
#endif
#if defined(UART5)
    WB_UART_NAME(UART5)
#endif
#if defined(USART6)
    WB_UART_NAME(USART6)
#endif
#if defined(UART7)
    WB_UART_NAME(UART7)
#endif
#if defined(UART8)
    WB_UART_NAME(UART8)
#endif
#if defined(UART9)
    WB_UART_NAME(UART9)
#endif
#if defined(USART10)
    WB_UART_NAME(USART10)
#endif
#if defined(USART11)
    WB_UART_NAME(USART11)
#endif
#if defined(UART12)
    WB_UART_NAME(UART12)
#endif
#if defined(LPUART1)
    WB_UART_NAME(LPUART1)
#endif
#undef WB_UART_NAME
    return "UART";
}

// Who else uses a pin (FlightApp sets it from the "pins" settings): the TX pin lent to an RX-only UART must not be one of them,
// nor USB (PA11 / PA12) or SWD (PA13 / PA14).
inline bool (*g_pin_taken)(uint8_t pin) = nullptr;
inline PinName uart_free_tx(void* inst) {
    for (const PinMap* m = PinMap_UART_TX; m->pin != NC; m++) {
        if (m->peripheral != inst || (uint32_t)m->pin > 0xFF) continue;      // (ALT entries do not fit a pin byte)
        const uint8_t p = (uint8_t)m->pin;
        if (p >= 11 && p <= 14) continue;
        if (g_pin_taken && g_pin_taken(p)) continue;
        return m->pin;
    }
    return NC;
}

inline bool uart_begin(SerialPort& u, uint32_t baud, uint32_t config, uint8_t rx, uint8_t tx, bool invert, size_t /*rx_buffer: fixed size here*/) {
    if (u.started) { u.end(); u.started = false; }
    if (rx == 255) return false;
    const PinName prx = (PinName)rx;
    PinName ptx = tx == 255 ? NC : (PinName)tx;
    u.tx_borrowed = false;
    if (ptx == NC) {                                          // RX only: lend the UART's own TX pin for the start
        void* inst = pinmap_peripheral(prx, PinMap_UART_RX);
        if (!inst) return false;
        ptx = uart_free_tx(inst);
        if (ptx == NC) return false;                          // every TX pin of that UART is used by something else
        u.tx_borrowed = true;
    }
    u.setRx(prx); u.setTx(ptx); u.tx_pin = ptx;
    u.set_invert(invert);
    u.config = config;
    u.begin(baud, (uint16_t)config);
    if (!(bool)u) return false;
    if (u.tx_borrowed) {                                      // transmitter off, the lent pin back to an input
        UART_HandleTypeDef* h = u.getHandle();
        h->Instance->CR1 &= ~USART_CR1_TE;
        pinMode(pinNametoDigitalPin(ptx), INPUT);
    }
    u.started = true;
    return true;
}
inline void uart_set_baud(SerialPort& u, uint32_t baud) {
    if (!u.started) return;
    u.flush(); u.end();
    u.begin(baud, (uint16_t)u.config);
    if (u.tx_borrowed) { u.getHandle()->Instance->CR1 &= ~USART_CR1_TE; pinMode(pinNametoDigitalPin(u.tx_pin), INPUT); }
}
inline size_t uart_read(SerialPort& u, uint8_t* buf, size_t n) {
    size_t k = 0;
    while (k < n) { const int c = u.read(); if (c < 0) break; buf[k++] = (uint8_t)c; }
    return k;
}
inline size_t uart_room(SerialPort& u) { if (!u.started) return 0; const int r = u.availableForWrite(); return r > 0 ? (size_t)r : 0u; }
#endif

} // namespace port