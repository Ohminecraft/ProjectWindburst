/*
 * This file is part of Windburst Project
 *
 * ESP-IDF 6.1 new TWAI node API implementation.
 *
 * - RX is collected in on_rx_done and copied to a FreeRTOS queue.
 * - TX frames and their payloads live in fixed slots until on_tx_done.
 * - Bus-Off recovery is requested once and completed by the driver's
 *   BUS_OFF -> ACTIVE state transition. The node is NOT re-enabled.
 */

#pragma once

#include "can_port.h"
#include "../../port/platform.h"

#if WB_PLATFORM_ESP32
#include <soc/soc_caps.h>
#endif

#if WB_PLATFORM_ESP32 && defined(SOC_TWAI_SUPPORTED) && SOC_TWAI_SUPPORTED

#define WB_HAS_TWAI 1

#include <esp_err.h>
#include <esp_twai.h>
#include <esp_twai_onchip.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string.h>

class TwaiBus : public CanPort {
public:
    static constexpr uint8_t  kTxSlots       = 5;
    static constexpr uint32_t kRxQueueDepth  = 16;
    static constexpr uint32_t kServicePeriod = 20;

    TwaiBus() = default;

    ~TwaiBus() {
        stop();
    }

    // CanPort interface
    bool start(uint8_t tx_pin, uint8_t rx_pin, uint32_t bitrate) override {
        // Allow a clean restart if start() is called more than once.
        stop();

        why_ = "";
        state_ = OFF;
        tec_ = 0;
        rec_ = 0;
        bus_offs_ = 0;
        recovering_ = false;
        check_ms_ = 0;

        twai_timing_advanced_config_t adv_timing = {};
        if (!makeTiming(bitrate, adv_timing)) {
            why_ = "unsupported TWAI bitrate";
            state_ = FAILED;
            return false;
        }

        rx_queue_ = xQueueCreate(kRxQueueDepth, sizeof(dcan::Frame));
        if (rx_queue_ == nullptr) {
            why_ = "could not allocate TWAI RX queue";
            state_ = FAILED;
            return false;
        }

        // The basic timing value is used to create the node. The advanced
        // timing below replaces it before the controller is enabled.
        twai_onchip_node_config_t node_config = {};
        node_config.io_cfg.tx = static_cast<gpio_num_t>(tx_pin);
        node_config.io_cfg.rx = static_cast<gpio_num_t>(rx_pin);
        node_config.io_cfg.quanta_clk_out = GPIO_NUM_NC;
        node_config.io_cfg.bus_off_indicator = GPIO_NUM_NC;
        node_config.clk_src = TWAI_CLK_SRC_DEFAULT;
        node_config.bit_timing.bitrate = bitrate;
        node_config.bit_timing.sp_permill = 0;
        node_config.bit_timing.ssp_permill = 0;
        node_config.tx_queue_depth = kTxSlots;
        node_config.fail_retry_cnt = -1; // Retry until success or Bus-Off.

        esp_err_t err = twai_new_node_onchip(&node_config, &node_hdl_);
        if (err != ESP_OK) {
            failStart("TWAI node creation failed");
            return false;
        }

        err = twai_node_reconfig_timing(node_hdl_, &adv_timing, nullptr);
        if (err != ESP_OK) {
            failStart("TWAI advanced timing configuration failed");
            return false;
        }

        twai_event_callbacks_t callbacks = {};
        callbacks.on_rx_done = onRxDone;
        callbacks.on_tx_done = onTxDone;

        err = twai_node_register_event_callbacks(node_hdl_, &callbacks, this);
        if (err != ESP_OK) {
            failStart("TWAI callback registration failed");
            return false;
        }

        err = twai_node_enable(node_hdl_);
        if (err != ESP_OK) {
            failStart("TWAI node enable failed");
            return false;
        }

        enabled_ = true;
        state_ = RUNNING;
        return true;
    }

    // Not part of the CanPort interface, but useful for explicit shutdown.
    void stop() {
        if (node_hdl_ != nullptr) {
            if (enabled_) {
                twai_node_disable(node_hdl_);
                enabled_ = false;
            }

            twai_node_delete(node_hdl_);
            node_hdl_ = nullptr;
        }

        if (rx_queue_ != nullptr) {
            vQueueDelete(rx_queue_);
            rx_queue_ = nullptr;
        }

        portENTER_CRITICAL(&tx_mux_);
        for (uint8_t i = 0; i < kTxSlots; ++i) {
            tx_slots_[i].used = false;
        }
        portEXIT_CRITICAL(&tx_mux_);

        recovering_ = false;
        state_ = OFF;
    }

    const char* why() const override {
        return why_;
    }

    // Non-blocking TX. Each slot owns both twai_frame_t and its payload until
    // on_tx_done tells us the driver has finished with that frame.
    bool send(const dcan::Frame& fr) override {
        if (state_ != RUNNING || node_hdl_ == nullptr || !enabled_) {
            return false;
        }
        if (fr.len > 8) {
            return false; // ESP32-S3 supports Classical CAN, not CAN FD.
        }

        TxSlot* slot = nullptr;

        portENTER_CRITICAL(&tx_mux_);
        for (uint8_t i = 0; i < kTxSlots; ++i) {
            if (!tx_slots_[i].used) {
                slot = &tx_slots_[i];
                slot->used = true;
                break;
            }
        }

        if (slot != nullptr) {
            memset(&slot->frame, 0, sizeof(slot->frame));
            memset(slot->data, 0, sizeof(slot->data));

            slot->frame.header.id = fr.id & 0x1FFFFFFFUL;
            slot->frame.header.ide = 1;
            slot->frame.header.rtr = 0;
            slot->frame.buffer = slot->data;
            slot->frame.buffer_len = fr.len;

            if (fr.len != 0) {
                memcpy(slot->data, fr.data, fr.len);
            }
        }
        portEXIT_CRITICAL(&tx_mux_);

        if (slot == nullptr) {
            return false; // All application-owned TX buffers are in flight.
        }

        const esp_err_t err = twai_node_transmit(node_hdl_, &slot->frame, 0);
        if (err != ESP_OK) {
            portENTER_CRITICAL(&tx_mux_);
            slot->used = false;
            portEXIT_CRITICAL(&tx_mux_);
            return false;
        }

        return true;
    }

    // Non-blocking RX. Frames are copied out of the ISR by onRxDone().
    bool receive(dcan::Frame& fr) override {
        if (rx_queue_ == nullptr ||
            state_ == OFF ||
            state_ == FAILED) {
            return false;
        }

        return xQueueReceive(rx_queue_, &fr, 0) == pdTRUE;
    }

    // Call periodically from a task (e.g. the main flight-control service).
    // This function never waits for bus recovery.
    void service(uint32_t now_ms) override {
        if (node_hdl_ == nullptr ||
            !enabled_ ||
            state_ == FAILED ||
            state_ == OFF) {
            return;
        }

        if (static_cast<uint32_t>(now_ms - check_ms_) < kServicePeriod) {
            return;
        }
        check_ms_ = now_ms;

        twai_node_status_t status = {};
        if (twai_node_get_info(node_hdl_, &status, nullptr) != ESP_OK) {
            return;
        }

        tec_ = (status.tx_error_count > 255)
                   ? 255
                   : static_cast<uint8_t>(status.tx_error_count);
        rec_ = (status.rx_error_count > 255)
                   ? 255
                   : static_cast<uint8_t>(status.rx_error_count);

        if (status.state == TWAI_ERROR_BUS_OFF) {
            // Count only the transition into Bus-Off, not every service tick.
            if (state_ != BUS_OFF) {
                ++bus_offs_;
            }
            state_ = BUS_OFF;

            // twai_node_recover() is called from task context, not an ISR.
            // Keep retrying only if the request itself failed.
            if (!recovering_) {
                const esp_err_t err = twai_node_recover(node_hdl_);
                if (err == ESP_OK) {
                    recovering_ = true;
                }
            }
            return;
        }

        // The new driver reports recovery as BUS_OFF -> ACTIVE. It resumes
        // transmission itself; do not call twai_node_enable() here.
        if (recovering_ || state_ == BUS_OFF) {
            recovering_ = false;
            state_ = RUNNING;
        } else {
            // WARNING and PASSIVE are still online error states.
            state_ = RUNNING;
        }
    }

    uint8_t state() const override {
        return state_;
    }

    uint8_t tec() const override {
        return tec_;
    }

    uint8_t rec() const override {
        return rec_;
    }

    uint32_t bus_offs() const override {
        return bus_offs_;
    }

private:
    struct TxSlot {
        twai_frame_t frame = {};
        uint8_t data[8] = {};
        bool used = false;
    };

    static bool makeTiming(uint32_t bitrate,
                           twai_timing_advanced_config_t& timing) {
        timing = {};

        switch (bitrate) {
            case 125000:
                timing.brp = 40;
                timing.prop_seg = 0;
                timing.tseg_1 = 11;
                timing.tseg_2 = 4;
                timing.sjw = 3;
                break;

            case 250000:
                timing.brp = 20;
                timing.prop_seg = 0;
                timing.tseg_1 = 11;
                timing.tseg_2 = 4;
                timing.sjw = 2;
                break;

            case 500000:
                timing.brp = 10;
                timing.prop_seg = 0;
                timing.tseg_1 = 11;
                timing.tseg_2 = 4;
                timing.sjw = 2;
                break;

            case 1000000:
                timing.brp = 10;
                timing.prop_seg = 0;
                timing.tseg_1 = 5;
                timing.tseg_2 = 2;
                timing.sjw = 1;
                break;

            default:
                return false;
        }

        timing.ssp_offset = 0;
        return true;
    }

    void failStart(const char* reason) {
        why_ = reason;

        if (node_hdl_ != nullptr) {
            if (enabled_) {
                twai_node_disable(node_hdl_);
                enabled_ = false;
            }
            twai_node_delete(node_hdl_);
            node_hdl_ = nullptr;
        }

        if (rx_queue_ != nullptr) {
            vQueueDelete(rx_queue_);
            rx_queue_ = nullptr;
        }

        state_ = FAILED;
    }

    static bool onRxDone(twai_node_handle_t handle,
                         const twai_rx_done_event_data_t*,
                         void* user_ctx) {
        auto* self = static_cast<TwaiBus*>(user_ctx);
        if (self == nullptr || self->rx_queue_ == nullptr) {
            return false;
        }

        uint8_t rx_buffer[8] = {};
        twai_frame_t rx_frame = {};
        rx_frame.buffer = rx_buffer;
        rx_frame.buffer_len = sizeof(rx_buffer);

        if (twai_node_receive_from_isr(handle, &rx_frame) != ESP_OK) {
            return false;
        }

        // This implementation is for DroneCAN Classical CAN extended data
        // frames only. Drop standard, remote, FD, and malformed frames.
        if (!rx_frame.header.ide ||
            rx_frame.header.rtr ||
            rx_frame.header.fdf ||
            rx_frame.header.dlc > 8) {
            return false;
        }

        dcan::Frame out = {};
        out.id = rx_frame.header.id;
        out.len = rx_frame.header.dlc;

        if (out.len != 0) {
            memcpy(out.data, rx_buffer, out.len);
        }

        BaseType_t higher_priority_task_woken = pdFALSE;
        xQueueSendFromISR(self->rx_queue_, &out,
                          &higher_priority_task_woken);

        return higher_priority_task_woken == pdTRUE;
    }

    static bool onTxDone(twai_node_handle_t,
                         const twai_tx_done_event_data_t* event,
                         void* user_ctx) {
        auto* self = static_cast<TwaiBus*>(user_ctx);
        if (self == nullptr || event == nullptr ||
            event->done_tx_frame == nullptr) {
            return false;
        }

        portENTER_CRITICAL_ISR(&self->tx_mux_);
        for (uint8_t i = 0; i < kTxSlots; ++i) {
            if (&self->tx_slots_[i].frame == event->done_tx_frame) {
                self->tx_slots_[i].used = false;
                break;
            }
        }
        portEXIT_CRITICAL_ISR(&self->tx_mux_);

        return false;
    }

    const char* why_ = "";
    uint8_t state_ = OFF;
    uint8_t tec_ = 0;
    uint8_t rec_ = 0;
    uint32_t bus_offs_ = 0;
    uint32_t check_ms_ = 0;

    bool enabled_ = false;
    bool recovering_ = false;

    twai_node_handle_t node_hdl_ = nullptr;
    QueueHandle_t rx_queue_ = nullptr;

    TxSlot tx_slots_[kTxSlots] = {};
    portMUX_TYPE tx_mux_ = portMUX_INITIALIZER_UNLOCKED;
};

#else

#define WB_HAS_TWAI 0

#endif // WB_PLATFORM_ESP32 && SOC_TWAI_SUPPORTED
