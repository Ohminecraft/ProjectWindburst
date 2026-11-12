/*
 * This file is part of Windburst Project
 */

#pragma once

#include "flow_msp.h"
#include "../serial_block.h"
#include "../../port/uart.h"

// ============================================================================
// The UART as the byte source of the MSP parsers (flow::BytePort of flow_msp.h, used by flow::MspFlow and mspdev::Port): the UART
// is read in blocks of up to 64 bytes (serial_block.h) and handed over one byte at a time; it never waits. The same class on every
// chip - port::SerialPort is the IDF UART driver on an ESP32, the Uart of STM32duino on an STM32.
// ============================================================================
namespace flow {

class UartBytePort : public BytePort {
public:
    void attach(port::SerialPort& s) { s_ = &s; in_.clear(); }
    int read() override { return s_ ? in_.get(*s_) : -1; }       // -1: nothing waiting (or no UART attached)
private:
    port::SerialPort* s_ = nullptr; SerialBlock<64> in_;
};

} // namespace flow