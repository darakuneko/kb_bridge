// KB Bridge nRF: BLE side. One HID service for input (keyboard, consumer, system, mouse) and a
// second HID service for Vial raw HID (usage page 0xFF60), like RMK: Android only uses the first.
// Device Information Service serial = "vial:f64c2b3c:XXXXXX" so the Vial GUI finds the device.
#pragma once
#include <Arduino.h>

void ble_begin(uint8_t host);                 // host: 0 .. BLE_HOST_COUNT - 1
bool ble_started();                           // false: the SoftDevice did not start (not enough RAM for its configuration)
bool ble_connected();                         // a host is connected
bool ble_advertising();
void ble_start_advertising();
// Several hosts: each has its own BLE address ("KB Bridge 1" ... "KB Bridge 4") and its own bonds.
// The selected host's bonds are in Bluefruit's bond folder, the others are kept aside.
void ble_pause();                       // advertising off, connections closed (until ble_select_host / a forget)
void ble_select_host(uint8_t host);           // disconnect, take that host's address and bonds, advertise
void ble_forget_host();                       // clear the selected host's bonds, disconnect, advertise
void ble_forget_all();                        // the same for every host

// Report senders return false when the report did not go out (not connected, notifications not
// enabled yet, or the SoftDevice queue is full); the bridge keeps the state and sends it again.
bool ble_keyboard(uint8_t mods, const uint8_t keys[6]);
bool ble_consumer(uint16_t usage);
bool ble_system(uint8_t usage);
bool ble_mouse(uint8_t buttons, int8_t x, int8_t y, int8_t wheel, int8_t pan);
bool ble_vial_input(const uint8_t *data, uint8_t len);
uint32_t ble_connect_count();
// DIS PnP ID: the attached keyboard's ids (saved in flash when they change; hosts usually pick up a
// change on the next connection, macOS may need the device removed and paired again).

// Filled from BLE callbacks (other task), drained by loop():
bool ble_take_leds(uint8_t &leds);            // keyboard LED output report from the host
bool ble_take_vial_output(uint8_t buf[32]);   // Vial raw HID output report from the host

// ---- BLE keyboards / mice as the input (BLE_KBD_ENABLE, config.h) ---------------------------
// `slot` is 0 .. BLE_KBD_COUNT - 1: one registered device each.
bool ble_kbd_connected();                     // at least one is connected and sends reports
// A connected device: its name ("" when it gave none) and address (least significant byte first).
bool ble_kbd_info(uint8_t slot, char *name, size_t size, uint8_t addr[6]);
// A device's HID report map, once after it connected. Parse it before the next call into ble_*():
// the buffer is shared by the slots.
bool ble_take_kbd_map(uint8_t &slot, const uint8_t *&map, uint16_t &len);
// One input report: its report id (0 = none) and data without the id (up to BLE_KBD_REPORT_MAX).
bool ble_take_kbd_report(uint8_t &slot, uint8_t &id, uint8_t *data, uint8_t &len);
bool ble_kbd_output(uint8_t slot, uint8_t id, const uint8_t *data, uint8_t len);   // an output report (keyboard LEDs)
// For the LED and the bridge: 0 none, else (slot << 4) | code. Codes: 1 ready, 2 gone, 3 link is up
// (setting up), 4 not usable (no report map or no input report), 5 pairing / set-up did not
// finish in time, 6 gone before it was usable.
uint8_t ble_take_kbd_event();
void ble_kbd_forget();                        // forget every registered device (a new pairing window opens)
void ble_kbd_task();                          // call every loop: scanning, time-outs
