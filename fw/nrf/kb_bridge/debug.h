// KB Bridge nRF: debug log (build with EXTRA_FLAGS=-DKBB_DEBUG=1).
// The log goes out on the link UART at 115200 baud while the CH559 stays in update mode (plug in
// with PAIR held): it relays the UART to the computer as a USB serial port. In this build the nRF
// leaves the CH559 alone, so there is no USB keyboard: it is for the BLE side only.
#pragma once
#include <Arduino.h>

#ifndef KBB_DEBUG
#define KBB_DEBUG 0
#endif

#if KBB_DEBUG
#define DBG(...) do { Serial.printf("[%lu] ", (unsigned long)millis()); Serial.printf(__VA_ARGS__); Serial.print("\r\n"); } while (0)
#else
#define DBG(...) do {} while (0)
#endif
