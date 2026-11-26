// KB Bridge: wired QMK/Vial keyboard -> BLE, nRF52832 side (AE-HY0020-DIP, Adafruit bootloader).
// Board: Adafruit Feather nRF52832 (adafruit:nrf52:feather52832). Build with fw/build.sh.
//
// Start-up: reset the CH559 and wait for its HELLO. If it does not answer or its build id differs
// from the image embedded here (ch559_image.h), flash it over its serial bootloader first. So
// updating the nRF also updates the CH559 (one DFU for the user).
#include <bluefruit.h>
#include "config.h"
#include "link.h"
#include "wake.h"
#include "bridge.h"
#include "ble.h"
#include "ui.h"
#include "remap.h"
#include "ch559_isp.h"
#include "ch559_image.h"
#include "debug.h"

static bool ch559_ok = false;
static uint32_t last_link_rx_ms;               // any frame from the CH559 (heartbeat)
static uint32_t last_ping_ms;
static uint32_t failed_since_ms, idle_since_ms, last_suspend_req_ms;
static uint8_t kb_power_cycles;
static uint32_t last_sleep_req_ms;
static bool ch559_powered = true;              // v0.7: false while switched off (no keyboard)

// ---- nRF watchdog -------------------------------------------------------------------------
// Started at the end of setup() (setup may block for seconds while it reflashes the CH559).
// Pauses while a debugger halts the CPU, keeps counting in sleep.
static void wdt_start() {
  if (NRF_WDT->RUNSTATUS) return;              // survives a soft reset: already configured
  NRF_WDT->CONFIG = (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos) | (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos);
  NRF_WDT->CRV = (uint32_t)NRF_WDT_TIMEOUT_MS * 32768UL / 1000UL;
  NRF_WDT->RREN = WDT_RREN_RR0_Msk;
  NRF_WDT->TASKS_START = 1;
}
static inline void wdt_feed() { NRF_WDT->RR[0] = WDT_RR_RR_Reload; }

static void nfc_pins_as_gpio() {
  // P0.09/P0.10 drive the LED: the NFC function must be off (UICR, once; needs a reset).
  // The build also sets CONFIG_NFCT_PINS_AS_GPIOS, which does the same in SystemInit().
  if ((NRF_UICR->NFCPINS & UICR_NFCPINS_PROTECT_Msk) == (UICR_NFCPINS_PROTECT_NFC << UICR_NFCPINS_PROTECT_Pos)) {
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen << NVMC_CONFIG_WEN_Pos;
    while (NRF_NVMC->READY == NVMC_READY_READY_Busy) {}
    NRF_UICR->NFCPINS &= ~UICR_NFCPINS_PROTECT_Msk;
    while (NRF_NVMC->READY == NVMC_READY_READY_Busy) {}
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren << NVMC_CONFIG_WEN_Pos;
    while (NRF_NVMC->READY == NVMC_READY_READY_Busy) {}
    NVIC_SystemReset();
  }
}

// Reset the CH559 and wait for HELLO on the link.
static bool ch559_restart() {
  bridge_clear_hello();
  link_begin();
  ch559_reset();
  uint32_t start = millis();
  LinkFrame f;
  while (millis() - start < CH559_HELLO_TIMEOUT_MS) {
    if (link_poll(f)) {
      bridge_handle(f);
      if (bridge_hello().valid) return true;
    }
  }
  return false;
}

static bool ch559_up_to_date() {
  const Ch559Hello &h = bridge_hello();
  return h.valid && h.proto == LINK_PROTO_VERSION && h.build_id == CH559_IMAGE_BUILD_ID;
}

static void ch559_start() {
  pinMode(PIN_CH559_PWR_OFF, OUTPUT);
  digitalWrite(PIN_CH559_PWR_OFF, LOW);            // on
  pinMode(PIN_CH559_BOOT, INPUT);                  // never hold XI in normal operation
  pinMode(PIN_CH559_RST, OUTPUT);
  digitalWrite(PIN_CH559_RST, LOW);

  // PAIR held at power-on is the update mode: the CH559 is a USB serial port for the nRF DFU.
  // Once the nRF application runs (DFU done or skipped) wait for the button to be released, so the
  // CH559 comes back in host mode after our reset.
  uint32_t t0 = millis();
  while (ui_pair_held() && millis() - t0 < 15000) {
    ui_task();
    delay(10);
  }

  // Update a CH559 that answers with another build, or a silent one (no application yet, or an
  // update of ours cut short): it is powered up with XI low to enter its bootloader.
  bool answered = ch559_restart();
  ch559_ok = answered && ch559_up_to_date();
  bool update = !ch559_ok;
  if (update && ui_vin_mv() < ISP_MIN_VIN_MV) {
    // reflashing on a sagging supply could leave the CH559 without firmware: try next boot
    ui_set_mode(LED_ERROR);
  } else if (update) {
    ui_set_mode(LED_UPDATING);
    Ch559IspResult r = ISP_OK;
    for (int attempt = 0; attempt < 2 && !ch559_ok; attempt++) {
      uint32_t until = millis() + 50;
      while (millis() < until) ui_task();
      r = ch559_isp_flash(CH559_IMAGE, CH559_IMAGE_LEN, answered);
      answered = false;                            // a second try finds the bootloader or a fresh chip
      ch559_ok = (r == ISP_OK) && ch559_restart() && ch559_up_to_date();
    }
    ui_set_mode(ch559_ok ? LED_OFF : LED_ERROR);
    if (!ch559_ok) ui_flash(true, r ? r : 9);      // green x result (ch559_isp.h), x9: wrote but no HELLO; then fast red
  } else if (!ch559_ok) {
    ui_set_mode(LED_ERROR);
  }
  if (!ch559_ok) link_begin();                     // keep listening; a later HELLO still counts
}

static uint32_t reset_reason;

void setup() {
  reset_reason = NRF_POWER->RESETREAS;
  NRF_POWER->RESETREAS = reset_reason;             // write 1 to clear
  loop_wake_init();
  nfc_pins_as_gpio();
  ui_begin();
  remap_store_load();
  remap_set_unlock_button(ui_lowi_held);
#if KBB_DEBUG
  Serial.begin(115200);                            // the CH559 stays in update mode: USB serial to the computer
  ch559_ok = true;
  DBG("KB Bridge " FW_VERSION_STR " debug build");
#else
  ch559_start();
#endif
  ble_begin(ui_host());
  DBG("ble_begin: started=%d", ble_started());
  last_link_rx_ms = last_ping_ms = millis();
  wdt_start();
}

// Heartbeat: PING every second (the CH559 answers with STATUS). A CH559 that stays silent is
// reset; the bridge has already released every key through bridge_forget_device().
static void link_health() {
  uint32_t now = millis();
  if (link_peer_asleep() || !ch559_powered) { last_link_rx_ms = last_ping_ms = now; return; }
  if (now - last_ping_ms >= LINK_PING_PERIOD_MS) {
    last_ping_ms = now;
    link_send(MSG_PING, nullptr, 0);
  }
  if (now - last_link_rx_ms >= LINK_SILENT_RESET_MS) {
    bridge_forget_device();
    ch559_reset();
    last_link_rx_ms = now;
  }
}

// Keyboard that does not enumerate (CH559 STATE_FAILED) while powered: switch VBUS_KB off and on
// a few times, like a re-plug. Counted per plug-in.
static void keyboard_recovery() {
  const Ch559Status &st = bridge_status();
  uint32_t now = millis();
  if (!st.valid) return;
  if (st.state == STATE_RUNNING) {
    kb_power_cycles = 0;
    failed_since_ms = idle_since_ms = 0;
    return;
  }
  if (st.state == STATE_IDLE) {                // nothing attached for a while = unplugged
    failed_since_ms = 0;
    if (!idle_since_ms) idle_since_ms = now;
    else if (now - idle_since_ms > 5000) kb_power_cycles = 0;
    return;
  }
  idle_since_ms = 0;
  if (st.state != STATE_FAILED || !ui_keyboard_powered()) {
    failed_since_ms = 0;
    return;
  }
  if (!failed_since_ms) failed_since_ms = now;
  if (now - failed_since_ms >= KB_FAILED_CYCLE_MS && kb_power_cycles < KB_POWER_CYCLE_MAX) {
    kb_power_cycles++;
    failed_since_ms = 0;
    ui_kb_power_cycle(KB_POWER_CYCLE_OFF_MS);
  }
}

// USB suspend after a quiet period. The CH559 resumes by itself on a remote wakeup or on host
// output (LEDs, Vial); STATUS says whether the bus is suspended, so a lost request is repeated.
static void usb_power() {
  static bool was_suspended;
  static uint32_t resumed_ms;
  if (!USB_SUSPEND_ENABLE || !bridge_keyboard_present()) return;
  const Ch559Status &st = bridge_status();
  uint32_t now = millis();
  if (was_suspended && !st.suspended) resumed_ms = now;   // woke up: count the idle time afresh
  was_suspended = st.suspended;
  if (st.suspended || bridge_pending_reports()) return;
  if (now - bridge_last_activity_ms() < USB_SUSPEND_IDLE_MS) return;
  if (now - resumed_ms < USB_SUSPEND_IDLE_MS) return;
  if (now - last_suspend_req_ms < USB_SUSPEND_RETRY_MS) return;
  last_suspend_req_ms = now;
  link_send(MSG_USB_SUSPEND, nullptr, 0);
}

// CH559 power-down while it has nothing to do: no keyboard (VBUS_KB off, so nothing can attach),
// or the keyboard's bus suspended. It wakes itself on a USB event (remote wakeup); we wake it
// before any frame (link.cpp) and when a keyboard is plugged in.
// No keyboard -> the CH559 is switched off altogether (MSG_SLEEP still covers the suspended
// keyboard, whose USB state must survive). It comes back with the keyboard's VBUS (CC detect).
static void ch559_power(bool on) {
  if (on == ch559_powered) return;
  ch559_powered = on;
  if (on) {
    digitalWrite(PIN_CH559_PWR_OFF, LOW);
    link_begin();                                  // the CH559 says HELLO when it is up
    last_link_rx_ms = last_ping_ms = millis();
  } else {
    bridge_forget_device();
    link_shutdown();                               // TX low: no feeding the unpowered CH559
    pinMode(PIN_CH559_BOOT, INPUT);
    digitalWrite(PIN_CH559_RST, LOW);
    digitalWrite(PIN_CH559_PWR_OFF, HIGH);
  }
}

static void ch559_sleep() {
  if (!CH559_SLEEP_ENABLE) return;
  if (ch559_ok) {
    if (!ch559_powered) {
      if (ui_keyboard_powered()) ch559_power(true);
      return;
    }
    const Ch559Status &st = bridge_status();
    if (!link_peer_asleep() && st.valid && st.state == STATE_IDLE && !ui_keyboard_powered()) {
      ch559_power(false);
      return;
    }
  }
  if (link_peer_asleep()) {
    if (ui_keyboard_powered() && !bridge_keyboard_present()) link_wake_peer();   // plugged in
    return;
  }
  const Ch559Status &st = bridge_status();
  uint32_t now = millis();
  bool idle = st.state == STATE_IDLE && !ui_keyboard_powered();
  bool suspended = st.state == STATE_RUNNING && st.suspended;
  if (!st.valid || !(idle || suspended) || bridge_pending_reports()) return;
  if (now - last_sleep_req_ms < CH559_SLEEP_RETRY_MS) return;
  last_sleep_req_ms = now;
  link_send(MSG_SLEEP, nullptr, 0);
  link_peer_sleeps();
}

// No BLE connection for SYSTEM_OFF_IDLE_MS: switch everything off. The wake-up is a reset, so the
// next start is a normal boot (bootloader, CH559 restart, advertising).
static void system_off_task(bool user_input) {
  static uint32_t active_ms;                       // last connection, button press or boot
  if (!SYSTEM_OFF_ENABLE) return;
  uint32_t now = millis();
  if (ble_connected() || user_input || ui_pair_held()) active_ms = now;
  if (now - active_ms < SYSTEM_OFF_IDLE_MS) return;
  ch559_power(false);
  ui_system_off_prepare();
  sd_power_system_off();
}

static void update_led() {
  static bool was_connected = false;
  bool conn = ble_connected();
  if (!ch559_ok) {
    ui_set_mode(LED_ERROR);
  } else if (conn && !was_connected) {
    ui_set_mode(LED_CONNECTED);
  } else if (!conn && ble_advertising()) {
    ui_set_mode(LED_ADVERTISING);
  } else if (!ble_started()) {
    ui_set_mode(LED_ERROR);                        // BLE did not start
  } else if (conn && !bridge_keyboard_present() && !ble_kbd_connected()) {
    ui_set_mode(LED_NO_KEYBOARD);
  } else if (ui_mode() == LED_NO_KEYBOARD || ui_mode() == LED_ERROR) {
    ui_set_mode(LED_OFF);                          // the keyboard arrived / the CH559 came back
  }
  was_connected = conn;
}

// Host switch waiting for the button presses to stop (UI_BOTH_SHORT).
static int8_t host_pending = -1;
static uint32_t host_pending_ms;

static void host_switch_task(bool now) {
  if (host_pending < 0 || (!now && millis() - host_pending_ms < HOST_SWITCH_DELAY_MS)) return;
  uint8_t host = host_pending;
  host_pending = -1;
  ble_select_host(host);                           // moves the bonds only if it changed; advertising again
  ui_set_host(host);
  ui_save_now();                                   // the bonds moved: the selection must match them
}

// A host chosen by the buttons (next host) or by a Vial custom key (that host).
static void request_host(uint8_t host) {
  if (host_pending < 0 && host == ui_host()) {     // already there: nothing to move
    ui_flash(true, host + 1);
    return;
  }
  if (host_pending < 0) ble_pause();
  host_pending = host;
  host_pending_ms = millis();
  ui_flash(true, host + 1);
}

static void keepalive_next() {                     // green x2 weak, green x3 strong, red x2 off
  switch (ui_next_keepalive()) {
    case KA_STRONG: ui_flash(true, 3); break;
    case KA_WEAK: ui_flash(true, 2); break;
    default: ui_flash(false, 2); break;
  }
}

// KBB_DEVICES: what is connected, typed as one line (no Enter: it may land in any application), e.g.
//   BLE1 Trident40 Wireless, BLE2 iClever KP08 Pro, USB none, Host 1
// Only characters that a US and a JIS layout type with the same key: a name's other characters
// are left out, and a device without a usable name shows its address instead.
static void type_devices() {
  char text[REMAP_TYPE_MAX];
  size_t n = 0;
  auto put = [&](const char *s) { while (*s && n < sizeof(text) - 1) text[n++] = *s++; };
  char num[16];
  for (uint8_t slot = 0; slot < BLE_KBD_COUNT; slot++) {
    char name[24];
    uint8_t addr[6];
    snprintf(num, sizeof(num), "BLE%u ", slot + 1);
    put(num);
    if (!ble_kbd_info(slot, name, sizeof(name), addr)) {
      put("none");
    } else {
      size_t start = n;
      for (const char *p = name; *p && n < sizeof(text) - 1; p++)
        if (isalnum((unsigned char)*p) || *p == '-' || *p == '.' || (*p == ' ' && n > start && text[n - 1] != ' ')) text[n++] = *p;
      while (n > start && text[n - 1] == ' ') n--;
      if (n == start) {
        snprintf(num, sizeof(num), "%02X%02X%02X%02X%02X%02X", addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
        put(num);
      }
    }
    put(", ");
  }
  put(bridge_keyboard_present() ? "USB connected" : "USB none");
  snprintf(num, sizeof(num), ", Host %u", ui_host() + 1);
  put(num);
  text[n] = 0;
  remap_type(text);
}

// Vial custom keys (own keymap): the same actions as the buttons.
static void custom_key_task() {
  uint8_t id;
  while (remap_take_custom(id)) {
    switch (id) {
      case KBB_HOST1: case KBB_HOST2: case KBB_HOST3: case KBB_HOST4:
        request_host(id - KBB_HOST1);
        break;
      case KBB_KEEPALIVE: keepalive_next(); break;
      case KBB_JIS_TO_US: ui_flash(true, 1); break;
      case KBB_US_TO_JIS: ui_flash(true, 2); break;
      case KBB_NO_CONV: ui_flash(false, 1); break;
      case KBB_DEVICES: type_devices(); break;
      default: break;
    }
  }
}

void loop() {
  static uint32_t busy_ms;                         // last time there was something to do
  wdt_feed();
#if !KBB_DEBUG
  LinkFrame f;
  while (link_poll(f)) {
    last_link_rx_ms = busy_ms = millis();
    bridge_handle(f);
    if (f.type == MSG_HELLO && !ch559_ok && ch559_up_to_date()) ch559_ok = true;
  }
#endif
  bridge_task(ble_connected(), ble_connect_count());
  remap_store_task();
#if !KBB_DEBUG
  link_health();
  keyboard_recovery();
  usb_power();
#endif

  uint8_t leds;
  while (ble_take_leds(leds)) bridge_host_leds(leds), busy_ms = millis();
  uint8_t vial[32];
  while (ble_take_vial_output(vial)) bridge_host_vial(vial), busy_ms = millis();
#if KBB_DEBUG
  {
    static uint32_t beat_ms;
    if (millis() - beat_ms >= 500) {
      beat_ms = millis();
      DBG("loop alive, reset reason 0x%08lX, heap free %d of %d", (unsigned long)reset_reason, dbgHeapFree(), dbgHeapTotal());
    }
  }
  while (Serial.available()) {                     // debug commands from the serial port
    int ch = Serial.read();
    if (ch == 'f') {
      DBG("forget the BLE keyboard");
      ble_kbd_forget();
    }
    if (ch == 'm') dbgMemInfo();                   // heap, stacks (the core's report)
  }
#endif
  const uint8_t *kbd_map;                          // BLE keyboards / mice
  uint16_t kbd_map_len;
  uint8_t kbd_slot;
  while (ble_take_kbd_map(kbd_slot, kbd_map, kbd_map_len)) bridge_ble_attach(kbd_slot, kbd_map, kbd_map_len);
  uint8_t kbd_id, kbd_len, kbd_data[BLE_KBD_REPORT_MAX];
  while (ble_take_kbd_report(kbd_slot, kbd_id, kbd_data, kbd_len)) {
#if KBB_DEBUG
    Serial.printf("[%lu] slot %u report id %u:", (unsigned long)millis(), kbd_slot, kbd_id);
    for (uint8_t i = 0; i < kbd_len; i++) Serial.printf(" %02X", kbd_data[i]);
    Serial.print("\r\n");
#endif
    bridge_ble_report(kbd_slot, kbd_id, kbd_data, kbd_len);
    busy_ms = millis();
  }
  ble_kbd_task();
  for (uint8_t e; (e = ble_take_kbd_event()) != 0;) {
    switch (e & 0x0F) {
      case 1: ui_flash(true, 2); break;            // ready: green x2
      case 2: bridge_ble_detach(e >> 4); ui_flash(false, 1); break;   // gone: red x1
      case 3: ui_flash(true, 1); break;            // link is up: green x1
      case 4: ui_flash(false, 2); break;           // not usable (no report map / no input report): red x2
      case 5: ui_flash(false, 3); break;           // pairing / set-up timed out: red x3
      default: break;
    }
  }
  if (bridge_pending_reports()) busy_ms = millis();

  UiEvent ev = ui_task();
  custom_key_task();
  host_switch_task(false);
  switch (ev) {
    case UI_PAIR_SHORT:
      ble_start_advertising();
      ui_flash(true, 1);
      break;
    case UI_PAIR_LONG:                               // the selected host only
      host_switch_task(true);                        // a host just picked is the selected one
      ui_flash(false, 3);
      ble_forget_host();
      break;
    case UI_BOTH_SHORT:                              // next host: green x its number (1-4)
      // The bonds move (flash writes) only once the presses stop: going round 1 -> 2 -> 3 writes
      // once, and back to where it started not at all.
      request_host(((host_pending < 0 ? ui_host() : host_pending) + 1) % BLE_HOST_COUNT);
      break;
    case UI_BOTH_LONG:                               // every host
      host_switch_task(true);
      ui_flash(false, 5);
      ble_forget_all();
      break;
    case UI_LOWI_PRESS:
      keepalive_next();
      break;
    default:
      break;
  }
#if !KBB_DEBUG
  ch559_sleep();
  link_idle_task();
#endif
  update_led();
#if !KBB_DEBUG
  system_off_task(ev != UI_NONE);
#endif
  // Busy (typing, Vial, reports to resend): 1 ms passes. Quiet for a while: 10 ms, the CPU sleeps
  // in between; the UART buffers what the CH559 sends meanwhile (1 KB, build.sh). CH559 asleep and
  // UART off: 100 ms; BLE writes and the CH559's wake byte cut the wait short (wake.h).
  uint32_t wait = millis() - busy_ms < LOOP_BUSY_HOLD_MS ? 1 : link_uart_off() ? LOOP_SLEEP_MS : LOOP_IDLE_MS;
  // a keep-alive pulse ends on time; a tap-hold key is decided on time
  loop_wait(min(wait, min(ui_ms_to_next_event(), remap_ms_to_next_event())));
}
