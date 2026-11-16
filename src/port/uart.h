/*
 * This file is part of Windburst Project
 */

#pragma once
#include "platform.h"

#if WB_PLATFORM_STM32
#include "pinmap.h"
#endif

// ============================================================================
// A UART of the flight controller (receiver, GPS, optical flow) with its pins chosen at run time.
//
//   port::SerialPort       ESP32: a class over the UART registers (hal/uart_ll.h, no IDF driver; port::serial0 / serial1 / serial2,
//                          a ring buffer per direction filled / emptied by its own interrupt); STM32: a Uart whose instance (USART1, UART4 ...)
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
// One UART of the chip driven straight through the register layer (hal/uart_ll.h): no uart_driver, no event queue, no semaphores,
// no argument checks. What is left is what a UART needs anyway:
//
//   RX   the interrupt (RX FIFO at its threshold, or the line idle for 2 symbols) moves the hardware FIFO into a ring of ours;
//        read() takes from that ring. A byte is never more than "FIFO threshold" bytes or 2 symbols away from the ring.
//   TX   write() puts bytes into a ring of ours and switches the "TX FIFO empty" interrupt on; the interrupt moves the ring into
//        the FIFO and switches itself off again when the ring is empty. write() never waits: it takes what fits and returns
//        that count (uart_room() / availableForWrite() tell how much that is).
//
// Every ring has ONE writer and ONE reader (RX: ISR -> one task; TX: one task -> ISR), so the rings need no lock: the head and
// tail counters are free-running 32-bit numbers published with acquire / release. Do not call read() from two tasks, or write()
// from two tasks, on the same port. The only shared register is the interrupt-enable register (task and ISR both do
// read-modify-write on it), that one is guarded by a spinlock.
//
// begin() allocates the interrupt on the core it runs on: call it from the core that should serve this UART.
// The ISR is in IRAM and the rings are in internal RAM, so a flash write (NVS, OTA) does not stop the UART.

class SerialPort {
public:
    explicit SerialPort(uart_port_t n) : num_(n) {}
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // Ring sizes, set before begin(); rounded up to a power of two, 256 at least.
    void setRxBufferSize(size_t n) { rx_req_ = n; }
    void setTxBufferSize(size_t n) { tx_req_ = n; }

    // rx / tx: the GPIO number, or -1 for "leave as it is". invert: both lines inverted (SBUS).
    bool begin(uint32_t baud, uint32_t format, int rx, int tx, bool invert) {
        end();
        hw_ = UART_LL_GET_HW(num_);

        // 1. the rings (internal RAM: the ISR works on them)
        rx_size_ = pow2_(rx_req_);
        tx_size_ = pow2_(tx_req_);
        rx_ = (uint8_t*)heap_caps_malloc(rx_size_, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        tx_ = (uint8_t*)heap_caps_malloc(tx_size_, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!rx_ || !tx_) { end(); return false; }
        rx_head_ = rx_tail_ = tx_head_ = tx_tail_ = 0;
        ovf_ = 0; line_ = 0;

        // 2. the source clock and its frequency (APB on S3, PLL_F80M on C5 ...: UART_SCLK_DEFAULT is the right one for each chip)
        const soc_module_clk_t clk = (soc_module_clk_t)UART_SCLK_DEFAULT;
        uint32_t sclk_hz = 0;
        if (esp_clk_tree_src_get_freq_hz(clk, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &sclk_hz) != ESP_OK || sclk_hz == 0) { end(); return false; }
        sclk_hz_ = sclk_hz;

        // 3. RX held high until a pin is connected (a floating input right after the reset gives a false break), then clock + reset.
        //    The console UART keeps its own setup: resetting it would cut the log.
#if defined(GPIO_MATRIX_CONST_ONE_INPUT)
        esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, UART_PERIPH_SIGNAL(num_, SOC_UART_PERIPH_SIGNAL_RX), false);
#endif
#if defined(CONFIG_ESP_CONSOLE_UART_NUM)
        const bool do_reset = ((int)num_ != CONFIG_ESP_CONSOLE_UART_NUM);
#else
        const bool do_reset = true;
#endif
        int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));   // no lock: begin() only runs at boot, single task;
        uart_ll_enable_bus_clock(num_, true);
        if (do_reset) {
            uart_ll_reset_register(num_);
            uart_ll_sclk_enable(hw_);
        }
        uart_ll_set_sclk(hw_, clk);

        // 4. the frame: baud, data bits, parity, stop bits
        if (!uart_ll_set_baudrate(hw_, baud, sclk_hz)) { end(); return false; }       // false: that baud cannot be made from this clock
        uart_ll_set_mode_normal(hw_);
        uart_ll_set_data_bit_num(hw_, (uart_word_length_t)(format & 3u));             // (0..3 = 5..8 bits, the same numbers as the enum)
        const uint32_t par = (format >> 2) & 3u;
        uart_ll_set_parity(hw_, par == 1 ? UART_PARITY_EVEN : par == 2 ? UART_PARITY_ODD : UART_PARITY_DISABLE);
        uart_ll_set_stop_bits(hw_, ((format >> 4) & 1u) ? UART_STOP_BITS_2 : UART_STOP_BITS_1);
        uart_ll_set_tx_idle_num(hw_, 0);                           // no extra idle bits between bytes
        uart_ll_inverse_signal(hw_, invert ? (UART_SIGNAL_TXD_INV | UART_SIGNAL_RXD_INV) : UART_SIGNAL_INV_DISABLE);

        // 5. FIFO thresholds, FIFOs and interrupts cleared
        uart_ll_set_rxfifo_full_thr(hw_, rx_full_ ? rx_full_ : 120);    // 120 of 128: the driver's own default
        uart_ll_set_txfifo_empty_thr(hw_, 10);                          // the TX interrupt fires while fewer than 10 bytes are in the FIFO
        uart_ll_set_rx_tout(hw_, 2);                                    // the line idle for 2 symbols: what has arrived goes to the ring, a frame is not held back
        uart_ll_rxfifo_rst(hw_);
        uart_ll_txfifo_rst(hw_);
        uart_ll_disable_intr_mask(hw_, UART_LL_INTR_MASK);
        uart_ll_clr_intsts_mask(hw_, UART_LL_INTR_MASK);

        // 6. the pins: through the GPIO matrix, so any pin works
        if (tx >= 0 && tx < SOC_GPIO_PIN_COUNT) {
            esp_rom_gpio_pad_select_gpio(tx);
            gpio_ll_output_enable(&GPIO, tx);
            esp_rom_gpio_connect_out_signal(tx, UART_PERIPH_SIGNAL(num_, SOC_UART_PERIPH_SIGNAL_TX), false, false);
        }
        if (rx >= 0 && rx < SOC_GPIO_PIN_COUNT) {
            esp_rom_gpio_pad_select_gpio(rx);
            gpio_ll_input_enable(&GPIO, rx);
            gpio_ll_pullup_en(&GPIO, rx);
            esp_rom_gpio_connect_in_signal(rx, UART_PERIPH_SIGNAL(num_, SOC_UART_PERIPH_SIGNAL_RX), false);
        }

        // 7. the interrupt (IRAM: it also runs while the flash cache is off), then switch RX on
        if (esp_intr_alloc(uart_periph_signal[num_].irq, ESP_INTR_FLAG_IRAM, &SerialPort::isr_, this, &intr_) != ESP_OK) { end(); return false; }
        started_ = true;
        uint32_t m = UART_INTR_RXFIFO_FULL | UART_INTR_RXFIFO_TOUT;
        if (count_errors_) m |= UART_INTR_PARITY_ERR | UART_INTR_FRAM_ERR | UART_INTR_RXFIFO_OVF;
        portENTER_CRITICAL_SAFE(&mux_);
        uart_ll_ena_intr_mask(hw_, m);
        portEXIT_CRITICAL_SAFE(&mux_);
        return true;
    }

    void end() {
        if (hw_ && started_) {
            portENTER_CRITICAL_SAFE(&mux_);
            uart_ll_disable_intr_mask(hw_, UART_LL_INTR_MASK);
            portEXIT_CRITICAL_SAFE(&mux_);
        }
        started_ = false;
        if (intr_) { esp_intr_free(intr_); intr_ = nullptr; }
        if (rx_) { heap_caps_free(rx_); rx_ = nullptr; }
        if (tx_) { heap_caps_free(tx_); tx_ = nullptr; }
    }

    // Another baud on the same pins. The caller flushes first (uart_set_baud does).
    void updateBaudRate(uint32_t baud) { if (started_) uart_ll_set_baudrate(hw_, baud, sclk_hz_); }

    // The RX FIFO level (of the hardware's 128 bytes) at which the interrupt fires; default 120. Lower = more interrupts, more margin.
    void setRxFIFOFull(uint8_t n) { rx_full_ = n; if (started_ && n) uart_ll_set_rxfifo_full_thr(hw_, n); }

    // Counting what goes wrong on the wire: bytes lost (the reader was too late: ring full, or the FIFO overflowed) and framing /
    // parity errors (noise, wrong baud). The ISR counts them itself; switch it on BEFORE begin() (it adds three interrupt sources).
    // A ring-full loss is counted whether or not this is on.
    void countErrors(bool on) { count_errors_ = on; }
    void pollErrors() {}                                           // (nothing to poll any more: kept so the callers do not change)
    uint32_t overflows() const { return ovf_; }
    uint32_t lineErrors() const { return line_; }
    void resetErrors() { ovf_ = 0; line_ = 0; }
    explicit operator bool() const { return started_; }

    int available() {
        if (!started_) return 0;
        return (int)(__atomic_load_n(&rx_head_, __ATOMIC_ACQUIRE) - rx_tail_);
    }
    int read() {
        if (!started_) return -1;
        const uint32_t t = rx_tail_;
        if (__atomic_load_n(&rx_head_, __ATOMIC_ACQUIRE) == t) return -1;
        const int c = rx_[t & (rx_size_ - 1)];
        __atomic_store_n(&rx_tail_, t + 1, __ATOMIC_RELEASE);
        return c;
    }
    int peek() {                                                   // (the ring can be looked at without taking the byte)
        if (!started_) return -1;
        const uint32_t t = rx_tail_;
        if (__atomic_load_n(&rx_head_, __ATOMIC_ACQUIRE) == t) return -1;
        return rx_[t & (rx_size_ - 1)];
    }
    size_t read(uint8_t* buf, size_t n) {
        if (!started_ || !n) return 0;
        const uint32_t t = rx_tail_;
        size_t k = __atomic_load_n(&rx_head_, __ATOMIC_ACQUIRE) - t;
        if (k > n) k = n;
        if (!k) return 0;
        const size_t i = t & (rx_size_ - 1);
        const size_t first = (rx_size_ - i) < k ? (rx_size_ - i) : k;      // the ring wraps: up to two pieces
        memcpy(buf, rx_ + i, first);
        if (k > first) memcpy(buf + first, rx_, k - first);
        __atomic_store_n(&rx_tail_, t + (uint32_t)k, __ATOMIC_RELEASE);
        return k;
    }

    size_t write(uint8_t b) { return write(&b, 1); }
    size_t write(const uint8_t* d, size_t n) {
        if (!started_ || !n) return 0;
        const uint32_t h = tx_head_;
        size_t k = tx_size_ - (h - __atomic_load_n(&tx_tail_, __ATOMIC_ACQUIRE));   // room in the ring
        if (k > n) k = n;
        if (!k) return 0;                                          // full: nothing is written, nothing waits
        const size_t i = h & (tx_size_ - 1);
        const size_t first = (tx_size_ - i) < k ? (tx_size_ - i) : k;
        memcpy(tx_ + i, d, first);
        if (k > first) memcpy(tx_, d + first, k - first);
        __atomic_store_n(&tx_head_, h + (uint32_t)k, __ATOMIC_RELEASE);
        portENTER_CRITICAL_SAFE(&mux_);                            // the "TX FIFO empty" level is true right now: the ISR fires at once
        uart_ll_ena_intr_mask(hw_, UART_INTR_TXFIFO_EMPTY);
        portEXIT_CRITICAL_SAFE(&mux_);
        return k;
    }
    int availableForWrite() {
        if (!started_) return 0;
        return (int)(tx_size_ - (tx_head_ - __atomic_load_n(&tx_tail_, __ATOMIC_ACQUIRE)));
    }
    // Waits (at most 100 ms) until the ring is empty and the last bit has left the pin.
    void flush() {
        if (!started_) return;
        const int64_t t0 = esp_timer_get_time();
        while ((__atomic_load_n(&tx_tail_, __ATOMIC_ACQUIRE) != tx_head_ || !uart_ll_is_tx_idle(hw_)) && esp_timer_get_time() - t0 < 100000)
            esp_rom_delay_us(50);
    }

private:
    static size_t pow2_(size_t n) { size_t p = 256; while (p < n) p <<= 1; return p; }

    // The interrupt. Loops until no enabled source is left, as the IDF driver does.
    static void IRAM_ATTR isr_(void* arg) {
        SerialPort* s = static_cast<SerialPort*>(arg);
        uart_dev_t* const hw = s->hw_;
        uint32_t st;
        while ((st = uart_ll_get_intsts_mask(hw)) != 0) {
            // RX: FIFO -> ring. What does not fit is read out and thrown away (the FIFO must be emptied or the interrupt stays).
            if (st & (UART_INTR_RXFIFO_FULL | UART_INTR_RXFIFO_TOUT | UART_INTR_RXFIFO_OVF)) {
                uint32_t n = uart_ll_get_rxfifo_len(hw);
                const uint32_t h = s->rx_head_;
                const uint32_t room = s->rx_size_ - (h - __atomic_load_n(&s->rx_tail_, __ATOMIC_ACQUIRE));
                const uint32_t k = n < room ? n : room;
                if (k) {
                    const uint32_t i = h & (s->rx_size_ - 1);
                    const uint32_t first = (s->rx_size_ - i) < k ? (s->rx_size_ - i) : k;
                    uart_ll_read_rxfifo(hw, s->rx_ + i, first);
                    if (k > first) uart_ll_read_rxfifo(hw, s->rx_, k - first);
                    __atomic_store_n(&s->rx_head_, h + k, __ATOMIC_RELEASE);
                }
                if (n > k) {
                    uint8_t junk;
                    for (uint32_t j = k; j < n; j++) uart_ll_read_rxfifo(hw, &junk, 1);
                    s->ovf_ = s->ovf_ + 1;
                }
                if (st & UART_INTR_RXFIFO_OVF) s->ovf_ = s->ovf_ + 1;
            }
            if (st & (UART_INTR_PARITY_ERR | UART_INTR_FRAM_ERR)) s->line_ = s->line_ + 1;

            // TX: ring -> FIFO. Switched off first, switched on again only if the ring still holds something.
            if (st & UART_INTR_TXFIFO_EMPTY) {
                portENTER_CRITICAL_ISR(&s->mux_);
                uart_ll_disable_intr_mask(hw, UART_INTR_TXFIFO_EMPTY);
                portEXIT_CRITICAL_ISR(&s->mux_);
                uart_ll_clr_intsts_mask(hw, UART_INTR_TXFIFO_EMPTY);
                const uint32_t t = s->tx_tail_;
                const uint32_t have = __atomic_load_n(&s->tx_head_, __ATOMIC_ACQUIRE) - t;
                const uint32_t room = uart_ll_get_txfifo_len(hw);                  // free bytes in the hardware FIFO
                const uint32_t k = have < room ? have : room;
                if (k) {
                    const uint32_t i = t & (s->tx_size_ - 1);
                    const uint32_t first = (s->tx_size_ - i) < k ? (s->tx_size_ - i) : k;
                    uart_ll_write_txfifo(hw, s->tx_ + i, first);
                    if (k > first) uart_ll_write_txfifo(hw, s->tx_, k - first);
                    __atomic_store_n(&s->tx_tail_, t + k, __ATOMIC_RELEASE);
                }
                if (__atomic_load_n(&s->tx_head_, __ATOMIC_ACQUIRE) != s->tx_tail_) {   // more to send (or write() added something just now)
                    portENTER_CRITICAL_ISR(&s->mux_);
                    uart_ll_ena_intr_mask(hw, UART_INTR_TXFIFO_EMPTY);
                    portEXIT_CRITICAL_ISR(&s->mux_);
                }
            }
            uart_ll_clr_intsts_mask(hw, st & ~(uint32_t)UART_INTR_TXFIFO_EMPTY);
        }
    }

    uart_dev_t* hw_ = nullptr;
    uart_port_t num_;
    intr_handle_t intr_ = nullptr;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;              // guards the interrupt-enable register (read-modify-write from task and ISR)
    uint32_t sclk_hz_ = 0;
    size_t rx_req_ = 256, tx_req_ = 256, rx_size_ = 0, tx_size_ = 0;
    uint8_t *rx_ = nullptr, *tx_ = nullptr;
    uint32_t rx_head_ = 0, rx_tail_ = 0;                           // RX: the ISR moves head, read() moves tail
    uint32_t tx_head_ = 0, tx_tail_ = 0;                           // TX: write() moves head, the ISR moves tail
    volatile uint32_t ovf_ = 0, line_ = 0;
    uint8_t rx_full_ = 0;
    bool started_ = false, count_errors_ = false;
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