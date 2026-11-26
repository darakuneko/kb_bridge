// KB Bridge nRF: BLE HID (keyboard / consumer / system / mouse) + Vial raw HID service + DIS.
#include <bluefruit.h>
#include "ble.h"
#include "bridge.h"
#include "config.h"
#include "wake.h"
#include "debug.h"
#include <InternalFileSystem.h>
#include <utility/bonding.h>
using namespace Adafruit_LittleFS_Namespace;

// ---- main HID service ---------------------------------------------------------------------
enum { RID_KEYBOARD = 1, RID_CONSUMER, RID_SYSTEM, RID_MOUSE };

static const uint8_t main_report_map[] = {
  // keyboard: modifiers, reserved, 6 keys; LED output
  0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, RID_KEYBOARD,
  0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
  0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
  0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x95, 0x05, 0x75, 0x01, 0x91, 0x02,
  0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
  0x05, 0x07, 0x19, 0x00, 0x2A, 0xFF, 0x00, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x95, 0x06, 0x75, 0x08,
  0x81, 0x00,
  0xC0,
  // consumer control: one 16-bit usage
  0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, RID_CONSUMER,
  0x15, 0x00, 0x26, 0xFF, 0x03, 0x19, 0x00, 0x2A, 0xFF, 0x03, 0x95, 0x01, 0x75, 0x10, 0x81, 0x00,
  0xC0,
  // system control: one 8-bit usage (0x81 power down, 0x82 sleep, 0x83 wake up)
  0x05, 0x01, 0x09, 0x80, 0xA1, 0x01, 0x85, RID_SYSTEM,
  0x15, 0x00, 0x26, 0xB7, 0x00, 0x19, 0x00, 0x29, 0xB7, 0x95, 0x01, 0x75, 0x08, 0x81, 0x00,
  0xC0,
  // mouse: 8 buttons, X, Y, wheel, AC pan
  0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, RID_MOUSE, 0x09, 0x01, 0xA1, 0x00,
  0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x95, 0x08, 0x75, 0x01, 0x81, 0x02,
  0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03,
  0x81, 0x06,
  0x05, 0x0C, 0x0A, 0x38, 0x02, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
  0xC0, 0xC0,
};

static uint16_t input_len[] = {8, 2, 1, 5};
static uint16_t output_len[] = {1};
static BLEHidGeneric hid(4, 1, 0);
static BLEDis dis;

// DIS PnP ID = KB Bridge's own VID / PID (config.h), whatever keyboard is attached.
// Value: vendor id source (2 = USB-IF), VID, PID, version, little endian.
static BLECharacteristic pnp_chr(UUID16_CHR_PNP_ID);
static const uint8_t pnp[7] = {2, (uint8_t)USB_VID, (uint8_t)(USB_VID >> 8), (uint8_t)USB_PID,
                               (uint8_t)(USB_PID >> 8), 0, 0};

// ATT MTU: the Vial report is 32 bytes. With the default 23 (20-byte payload) Bluefruit splits a
// notification into 20 + 12 bytes, which the host drops as malformed, and the host's 32-byte
// writes become long (prepared) writes.
#define ATT_MTU             64     // enough for 32-byte reports; small to keep SoftDevice RAM low
#define VIAL_MIN_MTU        (32 + 3)

// ---- Vial raw HID service ------------------------------------------------------------------
// QMK raw HID report map (no report id): 32 bytes in, 32 bytes out.
static const uint8_t vial_report_map[] = {
  0x06, 0x60, 0xFF, 0x09, 0x61, 0xA1, 0x01,
  0x09, 0x62, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x95, 0x20, 0x75, 0x08, 0x81, 0x02,
  0x09, 0x63, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x95, 0x20, 0x75, 0x08, 0x91, 0x02,
  0xC0,
};

static uint16_t vial_conn();   // the host connection (below)

class VialHidService : public BLEService {
 public:
  VialHidService()
      : BLEService(UUID16_SVC_HUMAN_INTERFACE_DEVICE), in_(UUID16_CHR_REPORT), out_(UUID16_CHR_REPORT),
        control_(UUID16_CHR_HID_CONTROL_POINT) {}

  err_t begin() override {
    VERIFY_STATUS(BLEService::begin());

    in_.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
    in_.setPermission(SECMODE_ENC_NO_MITM, SECMODE_NO_ACCESS);
    in_.setFixedLen(32);
    in_.setReportRefDescriptor(0, 1);             // no report id, input
    VERIFY_STATUS(in_.begin());

    out_.setProperties(CHR_PROPS_READ | CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
    out_.setPermission(SECMODE_ENC_NO_MITM, SECMODE_ENC_NO_MITM);
    out_.setMaxLen(33);                           // variable length, see vial_output_report()
    out_.setReportRefDescriptor(0, 2);            // no report id, output
    out_.setWriteCallback(on_write);
    VERIFY_STATUS(out_.begin());

    BLECharacteristic map(UUID16_CHR_REPORT_MAP);
    map.setTempMemory();
    map.setProperties(CHR_PROPS_READ);
    map.setPermission(SECMODE_ENC_NO_MITM, SECMODE_NO_ACCESS);
    map.setFixedLen(sizeof(vial_report_map));
    VERIFY_STATUS(map.begin());
    map.write(vial_report_map, sizeof(vial_report_map));

    static const uint8_t info[4] = {0x11, 0x01, 0x00, 0x02};   // HID 1.11, normally connectable
    BLECharacteristic hid_info(UUID16_CHR_HID_INFORMATION);
    hid_info.setTempMemory();
    hid_info.setProperties(CHR_PROPS_READ);
    hid_info.setPermission(SECMODE_ENC_NO_MITM, SECMODE_NO_ACCESS);
    hid_info.setFixedLen(4);
    VERIFY_STATUS(hid_info.begin());
    hid_info.write(info, 4);

    control_.setProperties(CHR_PROPS_WRITE_WO_RESP);
    control_.setPermission(SECMODE_NO_ACCESS, SECMODE_ENC_NO_MITM);
    control_.setFixedLen(1);
    VERIFY_STATUS(control_.begin());
    return ERROR_NONE;
  }

  bool send(const uint8_t *data, uint8_t len) {
    BLEConnection *c = Bluefruit.Connection(vial_conn());
    if (!c || c->getMtu() < VIAL_MIN_MTU) return false;   // would go out split: never send that
    uint8_t buf[32] = {0};
    memcpy(buf, data, len > 32 ? 32 : len);
    return in_.notify(vial_conn(), buf, 32);
  }

  static QueueHandle_t queue;
  static volatile uint16_t conn_hdl;   // connection the last Vial write came from

 private:
  static void on_write(uint16_t conn, BLECharacteristic *, uint8_t *data, uint16_t len) {
    conn_hdl = conn;
    uint8_t buf[32];
    if (vial_output_report(data, len, buf) && queue) xQueueSend(queue, buf, 0);
    loop_wake();
  }

  BLECharacteristic in_, out_, control_;
};

QueueHandle_t VialHidService::queue;
volatile uint16_t VialHidService::conn_hdl = BLE_CONN_HANDLE_INVALID;
static VialHidService vial;
static QueueHandle_t led_queue;

// ---- callbacks -----------------------------------------------------------------------------
static void on_led_output(uint16_t, BLECharacteristic *, uint8_t *data, uint16_t len) {
  if (len && led_queue) xQueueSend(led_queue, data, 0);
  loop_wake();
}

static volatile uint32_t connect_count;
// The host connection. Not Bluefruit.connHandle(): that is the newest connection, which may be
// the BLE keyboard (central role).
static volatile uint16_t prph_conn = BLE_CONN_HANDLE_INVALID;

// Connection parameters: 11.25-15 ms interval (Apple's HID minimum is 11.25 ms) with a slave
// latency of 30: the bridge may skip up to 30 empty connection events while nothing happens,
// but sends a key at the very next event, so typing latency stays one interval.
// Apple: interval x (latency + 1) <= 2 s, supervision timeout 2-6 s.
#define CONN_INTERVAL_MIN   9      // x 1.25 ms
#define CONN_INTERVAL_MAX   12
#define CONN_LATENCY        30
#define CONN_TIMEOUT        400    // x 10 ms

static void on_connect(uint16_t conn) {
  prph_conn = conn;
  connect_count++;
  BLEConnection *c = Bluefruit.Connection(conn);
  if (!c) return;
  c->requestConnectionParameter(CONN_INTERVAL_MIN, CONN_LATENCY, CONN_TIMEOUT);
  if (c->getMtu() < ATT_MTU) c->requestMtuExchange(ATT_MTU);
}

static void on_disconnect(uint16_t conn, uint8_t) {
  if (conn == prph_conn) prph_conn = BLE_CONN_HANDLE_INVALID;
}

static uint16_t vial_conn() { return prph_conn; }

// ---- hosts ---------------------------------------------------------------------------------
// Host n advertises as the chip's own address with n in the low byte (host 0 keeps it unchanged,
// so the bonds made before there were several hosts stay valid) and is named "KB Bridge n+1"
// (host 0 too: older firmware called it "KB Bridge").
// Bluefruit keeps its bonds (keys and CCCDs, one file per peer) in BOND_DIR_PRPH; the bonds of the
// other hosts wait in HOSTS_DIR/<n+1> and the two folders are swapped (renamed) on a switch. One
// folder per host and not one shared: the same computer paired as two hosts gets two key sets,
// while Bluefruit names a bond file after the peer, so in one folder the second would replace the first.
#define HOSTS_DIR "/kbb_hosts"

static ble_gap_addr_t chip_addr;
static uint8_t host_sel;

static void host_dir(char *buf, uint8_t host) { sprintf(buf, HOSTS_DIR "/%u", host + 1); }

static bool kbd_addr_held();                     // the keyboard link holds the chip's address for a moment

static void host_address(uint8_t host) {
  if (kbd_addr_held()) return;                   // kbd_addr_give() sets the host's address afterwards
  ble_gap_addr_t a = chip_addr;
  a.addr[0] ^= host;
  // Fails while advertising: an advertising timeout can restart it right after stop()
  for (int i = 0; i < 5 && !Bluefruit.setAddr(&a); i++) {
    Bluefruit.Advertising.stop();
    delay(10);
  }
}

static void host_identity(uint8_t host) {
  host_address(host);
  static char name[16];
  snprintf(name, sizeof(name), DEVICE_NAME " %u", host + 1);
  Bluefruit.setName(name);
  Bluefruit.ScanResponse.clearData();
  Bluefruit.ScanResponse.addName();
}

static void kbd_scan_hold(bool hold);
static void kbd_begin();
static void kbd_forget();

// Advertising off and no host connection: nothing can change the bonds or need the address meanwhile.
static void ble_quiet() {
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.stop();
  kbd_scan_hold(true);                           // the address cannot change while scanning
  for (uint16_t c = 0; c < BLE_MAX_CONNECTION; c++) {
    BLEConnection *conn = Bluefruit.Connection(c);
    // hosts only: the BLE keyboard (central role) stays connected
    if (conn && conn->connected() && conn->getRole() == BLE_GAP_ROLE_PERIPH) conn->disconnect();
  }
  uint32_t t = millis();
  while (Bluefruit.Periph.connected() && millis() - t < 1000) delay(10);
  delay(200);   // Bluefruit saves the CCCDs of a closed connection from its callback task
  Bluefruit.Advertising.stop();
}

static void ble_resume() {
  host_address(host_sel);                        // a keyboard connection attempt may have changed it meanwhile
  kbd_scan_hold(false);
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.start(0);
}

// ---- public --------------------------------------------------------------------------------
static bool ble_ok;
bool ble_started() { return ble_ok; }

void ble_begin(uint8_t host) {
  VialHidService::queue = xQueueCreate(8, 32);
  led_queue = xQueueCreate(4, 1);

  // 7.5 ms event, 4 queued notifications: the defaults (3.75 ms, 1) carry ~35 reports/s, too few for a trackpad
  Bluefruit.configPrphConn(ATT_MTU, 6, 4, BLE_GATTC_WRITE_CMD_TX_QUEUE_SIZE_DEFAULT);
#if BLE_KBD_ENABLE
  // + the central links to the BLE keyboards / mice; their ATT MTU carries a 64-byte report
  // Shortest connection events (2.5 ms): a report is one short packet, and the radio time is shared
  // by three links.
  Bluefruit.configCentralConn(BLE_KBD_ATT_MTU, BLE_GAP_EVENT_LENGTH_MIN, BLE_GATTS_HVN_TX_QUEUE_SIZE_DEFAULT,
                              BLE_GATTC_WRITE_CMD_TX_QUEUE_SIZE_DEFAULT);
  ble_ok = Bluefruit.begin(1, BLE_KBD_COUNT);
#else
  ble_ok = Bluefruit.begin(1, 0);
#endif
  if (NRF_DCDC_ENABLE) sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);   // see config.h
  Bluefruit.setTxPower(4);
  chip_addr = Bluefruit.getAddr();
  Bluefruit.Periph.setConnectCallback(on_connect);
  Bluefruit.Periph.setDisconnectCallback(on_disconnect);
  Bluefruit.Periph.setConnInterval(CONN_INTERVAL_MIN, CONN_INTERVAL_MAX);

  // "vial:f64c2b3c:" + 6 hex digits = 20 bytes (the DIS string limit): the Vial GUI looks for the
  // magic, so it must come first (RMK does the same).
  static char serial[21];
  snprintf(serial, sizeof(serial), "vial:f64c2b3c:%06lX", (unsigned long)(NRF_FICR->DEVICEID[0] & 0xFFFFFF));
  dis.setManufacturer(MANUFACTURER_NAME);
  dis.setModel(MODEL_NAME);
  dis.setSerialNum(serial);
  dis.setFirmwareRev(FW_VERSION_STR);
  dis.begin();
  InternalFS.begin();
  pnp_chr.setProperties(CHR_PROPS_READ);                  // added to the DIS (the last service begun)
  pnp_chr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  pnp_chr.setFixedLen(7);
  pnp_chr.begin();
  pnp_chr.write(pnp, 7);

  hid.enableKeyboard(true);
  hid.enableMouse(true);
  hid.setReportLen(input_len, output_len, nullptr);
  hid.setReportMap(main_report_map, sizeof(main_report_map));
  hid.begin();
  hid.setOutputReportCallback(RID_KEYBOARD, on_led_output);

  vial.begin();


  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_KEYBOARD);
  Bluefruit.Advertising.addService(hid);
  host_sel = host < BLE_HOST_COUNT ? host : 0;
  host_identity(host_sel);                           // also the scan response (name)
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);        // 20 ms fast, 152.5 ms slow
  Bluefruit.Advertising.setFastTimeout(ADV_FAST_TIMEOUT_S);
  Bluefruit.Advertising.start(0);                    // forever
  kbd_begin();
}

bool ble_connected() { return Bluefruit.Periph.connected() > 0; }
bool ble_advertising() { return Bluefruit.Advertising.isRunning(); }

void ble_start_advertising() {
  if (!Bluefruit.Advertising.isRunning()) Bluefruit.Advertising.start(0);
}

void ble_pause() { ble_quiet(); }

void ble_select_host(uint8_t host) {
  if (host >= BLE_HOST_COUNT) return;
  ble_quiet();
  if (host != host_sel) {
    char out[24], in[24];
    host_dir(out, host_sel);
    host_dir(in, host);
    if (!InternalFS.exists(HOSTS_DIR)) InternalFS.mkdir(HOSTS_DIR);
    if (InternalFS.exists(out)) InternalFS.rmdir_r(out);
    InternalFS.rename(BOND_DIR_PRPH, out);
    if (!InternalFS.exists(in) || !InternalFS.rename(in, BOND_DIR_PRPH)) InternalFS.mkdir(BOND_DIR_PRPH);
    host_sel = host;
    host_identity(host);
  }
  ble_resume();
}

void ble_forget_host() {
  ble_quiet();
  Bluefruit.Periph.clearBonds();
  ble_resume();
}

void ble_forget_all() {
  ble_quiet();
  kbd_forget();
  Bluefruit.Periph.clearBonds();
  InternalFS.rmdir_r(HOSTS_DIR);
  ble_resume();
}

bool ble_keyboard(uint8_t mods, const uint8_t keys[6]) {
  if (!ble_connected()) return false;
  uint8_t r[8] = {mods, 0, keys[0], keys[1], keys[2], keys[3], keys[4], keys[5]};
  if (hid.isBootMode()) return hid.bootKeyboardReport(prph_conn, r, 8);
  return hid.inputReport(prph_conn, RID_KEYBOARD, r, 8);
}

bool ble_consumer(uint16_t usage) {
  if (!ble_connected()) return false;
  if (hid.isBootMode()) return true;               // no consumer page in boot protocol: drop
  uint8_t r[2] = {(uint8_t)usage, (uint8_t)(usage >> 8)};
  return hid.inputReport(prph_conn, RID_CONSUMER, r, 2);
}

bool ble_system(uint8_t usage) {
  if (!ble_connected()) return false;
  if (hid.isBootMode()) return true;
  return hid.inputReport(prph_conn, RID_SYSTEM, &usage, 1);
}

bool ble_mouse(uint8_t buttons, int8_t x, int8_t y, int8_t wheel, int8_t pan) {
  if (!ble_connected()) return false;
  uint8_t r[5] = {buttons, (uint8_t)x, (uint8_t)y, (uint8_t)wheel, (uint8_t)pan};
  if (hid.isBootMode()) return hid.bootMouseReport(prph_conn, r, 5);
  return hid.inputReport(prph_conn, RID_MOUSE, r, 5);
}

bool ble_vial_input(const uint8_t *data, uint8_t len) {
  return ble_connected() && vial.send(data, len);
}

uint32_t ble_connect_count() { return connect_count; }

bool ble_take_leds(uint8_t &leds) { return led_queue && xQueueReceive(led_queue, &leds, 0) == pdTRUE; }

// While Vial is talking, listen at every connection event. With slave latency the host's writes
// arrive bunched (up to (latency + 1) x interval late), and Vial's unlock poll restarts its count
// when two polls reach the keyboard less than 100 ms apart; everything else is just slow.
static void set_latency_off(uint16_t conn, bool off) {
  ble_opt_t opt = {};
  opt.gap_opt.slave_latency_disable.conn_handle = conn;
  opt.gap_opt.slave_latency_disable.disable = off;
  sd_ble_opt_set(BLE_GAP_OPT_SLAVE_LATENCY_DISABLE, &opt);
}

bool ble_take_vial_output(uint8_t buf[32]) {
  static uint16_t off_conn = BLE_CONN_HANDLE_INVALID;
  static uint32_t last_ms;
  bool got = VialHidService::queue && xQueueReceive(VialHidService::queue, buf, 0) == pdTRUE;
  if (got) {
    last_ms = millis();
    uint16_t conn = VialHidService::conn_hdl;
    if (conn != off_conn) {
      if (off_conn != BLE_CONN_HANDLE_INVALID) set_latency_off(off_conn, false);
      set_latency_off(conn, true);
      off_conn = conn;
    }
  } else if (off_conn != BLE_CONN_HANDLE_INVALID && millis() - last_ms > VIAL_LATENCY_OFF_MS) {
    set_latency_off(off_conn, false);   // fails harmlessly if that connection is gone
    off_conn = BLE_CONN_HANDLE_INVALID;
  }
  return got;
}

// ---- BLE keyboards / mice as the input (see config.h) ---------------------------------------
// HID over GATT, report protocol: a device's report map is read and handed to the bridge, which
// parses it with the same parser as a USB report descriptor; every input report notification
// then goes the same way as a USB report (keys, media keys, mouse).
#if BLE_KBD_ENABLE
#define KBD_FILE_OLD "/kbb_kbd"                 // 0.6.0 prototypes: one device, address type + address
#define KBD_FILE     "/kbb_kbds"                // newest slot, then per slot: registered, address type, address
#define KBD_NAME_MAX 24                         // a device's name, cut to this (with the 0)
#define KBD_MAX_REPORTS 8                       // Report characteristics per device (RAM: each costs ~100 bytes)
#define KBD_MAP_MAX     600

struct Kbd {
  BLEClientService svc;
  BLEClientCharacteristic map;
  BLEClientCharacteristic rep[KBD_MAX_REPORTS];
  BLEClientCharacteristic tmp;                  // reads a descriptor by handle
  uint8_t rep_id[KBD_MAX_REPORTS], rep_type[KBD_MAX_REPORTS];   // Report Reference
  uint16_t rep_cccd[KBD_MAX_REPORTS];           // handle of its Client Characteristic Configuration (0 = none)
  volatile uint16_t map_len;
  volatile bool map_new;                        // a freshly read map waits for the loop
  volatile uint16_t conn;
  volatile bool ready;                          // notifications enabled, reports flow
  volatile uint32_t conn_ms, retry_ms;
  ble_gap_addr_t addr;
  volatile bool saved;
  // Connection parameters. A keyboard asks for a slave latency soon after it connects (it then
  // listens only now and then), and with that every request of ours is answered late: later than
  // the library waits (0.1 s), so reads fail and writes pile up. While the bridge sets a keyboard
  // up it therefore keeps the latency at 0 and gives the keyboard what it asked for afterwards.
  ble_gap_conn_params_t want;
  volatile bool want_valid, settled;
  char name[KBD_NAME_MAX];                       // its GAP device name ("" if it gave none), for KBB_DEVICES

  Kbd() : svc(UUID16_SVC_HUMAN_INTERFACE_DEVICE), map(UUID16_CHR_REPORT_MAP), conn(BLE_CONN_HANDLE_INVALID) {}
};
static Kbd kbds[BLE_KBD_COUNT];
static uint8_t kbd_newest;                      // the slot registered last (the other one is replaced first)

struct KbdReport {                              // one input report notification
  uint8_t slot, id, len;
  uint8_t data[BLE_KBD_REPORT_MAX];
};
static QueueHandle_t kbd_queue, kbd_evt_queue;
static volatile bool kbd_hold;                  // no scanning (host switch in progress)
static volatile bool kbd_own_addr;              // our address is the chip's for a keyboard link (see kbd_addr_take)
static volatile uint32_t kbd_connecting_ms;     // a connection attempt is under way (0 = none)
static volatile uint8_t kbd_connecting_slot;    // ... for this slot
static volatile uint32_t kbd_new_retry_ms;      // a device that is not registered just failed: leave new ones alone until then
static uint32_t kbd_boot_ms;
static volatile uint32_t kbd_lost_ms;           // when a keyboard link went down (fast scanning restarts)
static bool kbd_scan_slow;
// One buffer for the report map of whichever device is being set up (RAM is short: two links,
// 64-byte reports): the loop parses it right away (ble_take_kbd_map()), then it is free again.
static uint8_t kbd_map_buf[KBD_MAP_MAX];

static uint8_t kbd_index(const Kbd &k) { return (uint8_t)(&k - kbds); }

static Kbd *kbd_by_conn(uint16_t conn) {
  if (conn == BLE_CONN_HANDLE_INVALID) return nullptr;
  for (auto &k : kbds)
    if (k.conn == conn) return &k;
  return nullptr;
}

static bool same_addr(const ble_gap_addr_t &a, const ble_gap_addr_t &b) {
  return a.addr_type == b.addr_type && memcmp(a.addr, b.addr, 6) == 0;
}

static void kbd_event(const Kbd &k, uint8_t code) {
  uint8_t e = (uint8_t)((kbd_index(k) << 4) | code);
  if (kbd_evt_queue) xQueueSend(kbd_evt_queue, &e, 0);
  loop_wake();
}

static bool kbd_pair_window() { return millis() - kbd_boot_ms < BLE_KBD_PAIR_WINDOW_MS; }
static bool kbd_any_saved() {
  for (auto &k : kbds)
    if (k.saved) return true;
  return false;
}
// A link is up but not usable yet: one at a time (the address, the discovery state are shared).
static bool kbd_setting_up() {
  for (auto &k : kbds)
    if ((k.conn != BLE_CONN_HANDLE_INVALID && !k.ready) || k.map_new) return true;
  return false;
}

static void kbd_save() {
  uint8_t d[1 + 8 * BLE_KBD_COUNT] = {kbd_newest};
  for (int i = 0; i < BLE_KBD_COUNT; i++) {
    d[1 + 8 * i] = kbds[i].saved;
    d[2 + 8 * i] = kbds[i].addr.addr_type;
    memcpy(d + 3 + 8 * i, kbds[i].addr.addr, 6);
  }
  File f(InternalFS);
  InternalFS.remove(KBD_FILE);
  if (f.open(KBD_FILE, FILE_O_WRITE)) {
    f.write(d, sizeof(d));
    f.close();
  }
}

static void kbd_load() {
  File f(InternalFS);
  uint8_t d[1 + 8 * BLE_KBD_COUNT];
  if (f.open(KBD_FILE, FILE_O_READ)) {
    if (f.read(d, sizeof(d)) == (int)sizeof(d)) {
      kbd_newest = d[0] < BLE_KBD_COUNT ? d[0] : 0;
      for (int i = 0; i < BLE_KBD_COUNT; i++) {
        kbds[i].saved = d[1 + 8 * i] == 1;
        kbds[i].addr.addr_type = d[2 + 8 * i];
        memcpy(kbds[i].addr.addr, d + 3 + 8 * i, 6);
      }
    }
    f.close();
    return;
  }
  uint8_t o[7];                                 // a device registered by an earlier build
  if (f.open(KBD_FILE_OLD, FILE_O_READ)) {
    if (f.read(o, 7) == 7) {
      kbds[0].addr.addr_type = o[0];
      memcpy(kbds[0].addr.addr, o + 1, 6);
      kbds[0].saved = true;
    }
    f.close();
  }
}

// Bonds of devices that are no longer registered: every new pairing leaves one file, and a
// keyboard that pairs under a new address each time (IC-KP08) would fill the file system.
static void kbd_prune_bonds() {
  char keep[BLE_KBD_COUNT][13];
  for (int i = 0; i < BLE_KBD_COUNT; i++) {
    const uint8_t *a = kbds[i].addr.addr;
    if (kbds[i].saved) snprintf(keep[i], sizeof(keep[i]), "%02X%02X%02X%02X%02X%02X", a[0], a[1], a[2], a[3], a[4], a[5]);
    else keep[i][0] = 0;
  }
  char stale[8][13];
  int n = 0;
  {
    File dir(BOND_DIR_CNTR, FILE_O_READ, InternalFS);
    File file(InternalFS);
    while (n < 8 && (file = dir.openNextFile(FILE_O_READ))) {
      bool wanted = file.isDirectory();
      for (int i = 0; i < BLE_KBD_COUNT; i++)
        if (keep[i][0] && strcmp(file.name(), keep[i]) == 0) wanted = true;
      if (!wanted && strlen(file.name()) == 12) strcpy(stale[n++], file.name());
      file.close();
    }
    dir.close();
  }
  for (int i = 0; i < n; i++) {
    char path[sizeof(BOND_DIR_CNTR) + 14];
    snprintf(path, sizeof(path), BOND_DIR_CNTR "/%s", stale[i]);
    InternalFS.remove(path);
    DBG("removed the bond %s", stale[i]);
  }
}

// Limited or general discoverable: what a keyboard in pairing mode advertises.
static bool kbd_discoverable(ble_gap_evt_adv_report_t *rep) {
  uint8_t flags = 0;
  if (Bluefruit.Scanner.parseReportByType(rep, BLE_GAP_AD_TYPE_FLAGS, &flags, 1) != 1) return false;
  return flags & (BLE_GAP_ADV_FLAG_LE_LIMITED_DISC_MODE | BLE_GAP_ADV_FLAG_LE_GENERAL_DISC_MODE);
}

static bool set_addr(ble_gap_addr_t a) {
  for (int i = 0; i < 5; i++) {
    if (Bluefruit.setAddr(&a)) return true;
    delay(5);
  }
  return false;
}

// A keyboard knows the bridge by one address, whichever host is selected: the chip's own (which
// is also host 1's). Each other host has its own address, and the SoftDevice has only one at a
// time, so for the moment the bridge connects to a keyboard (and pairs or encrypts) it takes the
// chip's address: advertising to hosts stops meanwhile, a host that is connected stays connected.
static void kbd_addr_take() {
  if (host_sel == 0 || kbd_own_addr) return;
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.stop();
  kbd_own_addr = set_addr(chip_addr);
  DBG("address: chip's for the keyboard -> %d", (int)kbd_own_addr);
}

static void kbd_addr_give() {
  if (!kbd_own_addr) return;
  kbd_own_addr = false;
  if (kbd_hold) return;                          // a host switch is under way: ble_resume() sets it
  ble_gap_addr_t a = chip_addr;
  a.addr[0] ^= host_sel;
  bool ok = set_addr(a);
  DBG("address: host %u's again -> %d", host_sel + 1, (int)ok);
  Bluefruit.Advertising.restartOnDisconnect(true);
  if (!Bluefruit.Periph.connected()) Bluefruit.Advertising.start(0);
}

static void kbd_ble_evt(ble_evt_t *evt) {
  uint16_t id = evt->header.evt_id;
  if (id != BLE_GAP_EVT_CONN_PARAM_UPDATE_REQUEST && id != BLE_GAP_EVT_CONN_PARAM_UPDATE) return;
  uint16_t conn = evt->evt.gap_evt.conn_handle;
  BLEConnection *c = Bluefruit.Connection(conn);
  if (!c || c->getRole() != BLE_GAP_ROLE_CENTRAL) return;
  Kbd *k = kbd_by_conn(conn);
  if (!k) k = &kbds[kbd_connecting_slot];        // the event can come before kbd_connect_cb() ran
  if (id == BLE_GAP_EVT_CONN_PARAM_UPDATE_REQUEST) {
    k->want = evt->evt.gap_evt.params.conn_param_update_request.conn_params;
    k->want.max_conn_interval = k->want.min_conn_interval;
    k->settled = false;
    k->want_valid = true;
    return;
  }
  ble_gap_conn_params_t p = evt->evt.gap_evt.params.conn_param_update.conn_params;
  if (p.slave_latency == 0 || k->ready) {
    k->settled = true;
  } else {                                       // still setting up: no latency yet
    p.min_conn_interval = p.max_conn_interval;
    p.slave_latency = 0;
    sd_ble_gap_conn_param_update(conn, &p);
  }
}

// A read that the library gave up on (0.1 s) is still under way in the SoftDevice: try again until
// it is through.
static uint16_t kbd_read(BLEClientCharacteristic &chr, void *buf, uint16_t size) {
  for (int i = 0; i < 20; i++) {
    uint16_t n = chr.read(buf, size);
    if (n) return n;
    delay(150);
  }
  return 0;
}

// A write request by handle (a descriptor). The answer is not waited for: the SoftDevice takes the
// next request only once this one is answered, so NRF_ERROR_BUSY tells when to try again.
static bool kbd_write_req(uint16_t conn, uint16_t handle, const uint8_t *data, uint16_t len) {
  ble_gattc_write_params_t p = {};
  p.write_op = BLE_GATT_OP_WRITE_REQ;
  p.handle = handle;
  p.len = len;
  p.p_value = data;
  for (int i = 0; i < 150; i++) {
    uint32_t err = sd_ble_gattc_write(conn, &p);
    if (err == NRF_SUCCESS) return true;
    if (err != NRF_ERROR_BUSY) return false;
    delay(20);
  }
  return false;
}

static void kbd_notify_cb(BLEClientCharacteristic *chr, uint8_t *data, uint16_t len) {
  for (auto &k : kbds) {
    int i = chr - k.rep;
    if (chr < k.rep || i >= KBD_MAX_REPORTS) continue;
    KbdReport r;
    r.slot = kbd_index(k);
    r.id = k.rep_id[i];
    r.len = len > BLE_KBD_REPORT_MAX ? BLE_KBD_REPORT_MAX : len;
    memcpy(r.data, data, r.len);
    if (kbd_queue) xQueueSend(kbd_queue, &r, 0);
    loop_wake();
    return;
  }
}

// Every advertisement around comes here. A registered device that is not connected: always.
// Else, in the pairing window after power-on, a HID device nearby (nothing registered yet) or one
// right next to the bridge in pairing mode: it takes a free slot, or with none free the slot of a
// registered device that is not connected (the older one first).
static void kbd_scan_cb(ble_gap_evt_adv_report_t *rep) {
  // A connection attempt is under way: this report was queued before the scanner stopped.
  if (kbd_connecting_ms) return;
  int slot = -1;
  bool is_saved = false;
  uint32_t now = millis();
  for (int i = 0; i < BLE_KBD_COUNT; i++) {
    if (!kbds[i].saved || !same_addr(rep->peer_addr, kbds[i].addr)) continue;
    is_saved = true;                             // (if it is connected, this is somebody using its address: ignore)
    if (kbds[i].conn == BLE_CONN_HANDLE_INVALID && !(kbds[i].retry_ms && (int32_t)(now - kbds[i].retry_ms) < 0)) slot = i;
  }
  if (!is_saved && kbd_pair_window() && !(kbd_new_retry_ms && (int32_t)(now - kbd_new_retry_ms) < 0) &&
      Bluefruit.Scanner.checkReportForUuid(rep, UUID16_SVC_HUMAN_INTERFACE_DEVICE) &&
      (kbd_any_saved() ? rep->rssi >= BLE_KBD_REPLACE_RSSI && kbd_discoverable(rep) : rep->rssi >= BLE_KBD_PAIR_RSSI)) {
    for (int i = 0; i < BLE_KBD_COUNT && slot < 0; i++)
      if (!kbds[i].saved && kbds[i].conn == BLE_CONN_HANDLE_INVALID) slot = i;       // a free slot
    for (int n = 1; n <= BLE_KBD_COUNT && slot < 0; n++) {                            // else the oldest one not connected
      int i = (kbd_newest + n) % BLE_KBD_COUNT;
      if (kbds[i].conn == BLE_CONN_HANDLE_INVALID) slot = i;
    }
  }
  if (slot >= 0 && !kbd_hold && !kbd_setting_up() && rep->type.connectable) {
    const uint8_t *a = rep->peer_addr.addr;
    DBG("connect to %02X:%02X:%02X:%02X:%02X:%02X rssi %d slot %d saved %d", a[5], a[4], a[3], a[2], a[1], a[0], rep->rssi, slot,
        (int)is_saved);
    ble_gap_addr_t peer = rep->peer_addr;
    kbd_connecting_slot = slot;
    kbd_connecting_ms = millis() | 1;            // first: ble_kbd_task() must not start the scanner again meanwhile
    Bluefruit.Scanner.stop();                    // the address cannot change while scanning
    kbd_addr_take();
    if (Bluefruit.Central.connect(&peer)) return;
    DBG("connect() failed");
    kbd_connecting_ms = 0;
    kbd_addr_give();
    return;                                      // ble_kbd_task() starts the scanner again
  }
  Bluefruit.Scanner.resume();                    // the scanner pauses after every report
}

static void kbd_fail(Kbd &k, uint8_t code) {
  BLEConnection *c = Bluefruit.Connection(k.conn);
  if (!c || !c->connected()) return;             // the link is already gone (it never came up: 0x3E): just try again
  uint32_t until = (millis() + BLE_KBD_RETRY_MS) | 1;
  if (k.saved && same_addr(c->getPeerAddr(), k.addr)) k.retry_ms = until;
  else kbd_new_retry_ms = until;
  kbd_event(k, code);
  c->disconnect();
}

// The descriptors of a Report characteristic: its Report Reference (report id, type) and the handle
// of its Client Characteristic Configuration (0 when it has none).
static bool kbd_report_ref(Kbd &k, uint16_t value_handle, uint16_t end_handle, uint8_t &id, uint8_t &type, uint16_t &cccd) {
  cccd = 0;
  if (value_handle >= end_handle) return false;
  enum { MAX_DESC = 8 };
  uint16_t size = sizeof(ble_gattc_evt_desc_disc_rsp_t) + (MAX_DESC - 1) * sizeof(ble_gattc_desc_t);
  ble_gattc_evt_desc_disc_rsp_t *rsp = (ble_gattc_evt_desc_disc_rsp_t *)rtos_malloc(size);
  if (!rsp) return false;
  ble_gattc_handle_range_t range = {(uint16_t)(value_handle + 1), end_handle};
  uint16_t n = 0;
  for (int i = 0; i < 4 && !n; i++) {
    memset(rsp, 0, size);
    n = Bluefruit.Discovery._discoverDescriptor(k.conn, rsp, size, range);
  }
  uint16_t handle = 0;
  for (uint16_t i = 0; i < n && i < MAX_DESC; i++) {
    uint16_t u = rsp->descs[i].uuid.uuid;
    if (u == BLE_UUID_CHARACTERISTIC) break;     // the next characteristic starts here
    if (u == BLE_UUID_DESCRIPTOR_CLIENT_CHAR_CONFIG && !cccd) cccd = rsp->descs[i].handle;
    if (u == UUID16_REPORT_REF_DESCR && !handle) handle = rsp->descs[i].handle;
  }
  rtos_free(rsp);
  if (!handle) return false;
  ble_gattc_char_t c = {};
  c.handle_value = handle;
  c.char_props.read = 1;
  k.tmp._assign(&c);
  uint8_t ref[2] = {0, 0};
  bool ok = kbd_read(k.tmp, ref, 2) == 2;
  c.handle_value = BLE_GATT_HANDLE_INVALID;
  k.tmp._assign(&c);
  id = ref[0];
  type = ref[1];
  return ok;
}

// The link is encrypted: read what the device sends (report map, report ids), switch the reports on.
static void kbd_setup(Kbd &k) {
  if (k.ready) return;
  uint16_t conn = k.conn;
  BLEConnection *c = Bluefruit.Connection(conn);
  // The keyboard's own connection parameter request usually comes right after it connected: let
  // that pass (kbd_ble_evt() brings the latency back to 0) before the reads start.
  while (!k.want_valid && millis() - k.conn_ms < 1000) delay(20);
  for (uint32_t t = millis(); k.want_valid && !k.settled && millis() - t < 5000;) delay(20);
  // A bigger ATT MTU for reports longer than 20 bytes (the keyboard may refuse: then 20 it is).
  if (c && c->getMtu() < BLE_KBD_ATT_MTU && c->requestMtuExchange(BLE_KBD_ATT_MTU)) {
    for (uint32_t t = millis(); c->getMtu() <= 23 && millis() - t < 1000;) delay(20);
  }
  DBG("slot %u: parameters asked %d settled %d, MTU %u", kbd_index(k), (int)k.want_valid, (int)k.settled, c ? c->getMtu() : 0);
  uint16_t end = Bluefruit.Discovery.getHandleRange().end_handle;
  uint8_t inputs = 0;
  for (int i = 0; i < KBD_MAX_REPORTS; i++) {
    k.rep_id[i] = 0;
    k.rep_type[i] = 0;
    k.rep_cccd[i] = 0;
    if (!k.rep[i].discovered()) continue;
    // up to the next Report characteristic we know of, else the end of the service
    uint16_t stop = end;
    for (int j = 0; j < KBD_MAX_REPORTS; j++)
      if (k.rep[j].discovered() && k.rep[j].valueHandle() > k.rep[i].valueHandle() && k.rep[j].valueHandle() - 2 < stop)
        stop = k.rep[j].valueHandle() - 2;
    bool ok = kbd_report_ref(k, k.rep[i].valueHandle(), stop, k.rep_id[i], k.rep_type[i], k.rep_cccd[i]);
    DBG("report %d: handle %u ref %d id %u type %u cccd %u props 0x%02X", i, k.rep[i].valueHandle(), (int)ok, k.rep_id[i],
        k.rep_type[i], k.rep_cccd[i], k.rep[i].properties());
    if (!ok) k.rep_type[i] = 0;
  }
  // The loop still has the previous device's map to take: wait for it (it takes it within a pass).
  for (uint32_t t = millis(); millis() - t < 1000;) {
    bool pending = false;
    for (auto &o : kbds) pending |= o.map_new;
    if (!pending) break;
    delay(5);
  }
  // The map is read in pieces: read it until two readings agree (length and checksum), so a piece
  // answered late (and taken for the next one) cannot go unnoticed.
  uint16_t n = 0, last_len = 0;
  uint32_t last_sum = 0;
  for (int i = 0; i < 6 && !n; i++) {
    uint16_t len = kbd_read(k.map, kbd_map_buf, KBD_MAP_MAX);
    uint32_t sum = 2166136261u;                  // FNV-1a
    for (uint16_t j = 0; j < len; j++) sum = (sum ^ kbd_map_buf[j]) * 16777619u;
    if (len && len == last_len && sum == last_sum) n = len;
    else if (i) DBG("report map: readings differ (%u, %u)", last_len, len);
    last_len = len;
    last_sum = sum;
  }
  DBG("report map: %u bytes", n);
  if (!n) {
    kbd_fail(k, 4);
    return;
  }
  // Its name, for the key that types what is connected (before the writes below: one request at a time).
  k.name[0] = 0;
  for (int i = 0; c && i < 3 && !k.name[0] && k.conn == conn; i++) {
    char buf[KBD_NAME_MAX] = {};
    uint16_t len = c->getPeerName(buf, sizeof(buf) - 1);
    if (len) { buf[len < sizeof(buf) ? len : sizeof(buf) - 1] = 0; memcpy(k.name, buf, sizeof(k.name)); }
    else delay(150);
  }
  DBG("name: '%s'", k.name);
  // Report protocol is what a HID device starts every connection in: nothing to switch.
  static const uint8_t notify_on[2] = {1, 0};
  for (int i = 0; i < KBD_MAX_REPORTS; i++) {
    if (k.rep_type[i] != 1 || !k.rep[i].discovered() || !k.rep_cccd[i]) continue;   // 1 = input
    bool en = kbd_write_req(conn, k.rep_cccd[i], notify_on, 2);
    DBG("report %d (id %u): notify %d", i, k.rep_id[i], (int)en);
    if (en) inputs++;
  }
  if (!inputs) {
    kbd_fail(k, 4);
    return;
  }
  ble_gap_addr_t peer = c ? c->getPeerAddr() : k.addr;
  if (c && (!k.saved || !same_addr(peer, k.addr))) {     // registered (or replaced): from now on this device
    for (auto &o : kbds)
      if (&o != &k && o.saved && same_addr(o.addr, peer)) o.saved = false;
    k.addr = peer;
    k.saved = true;
    kbd_newest = kbd_index(k);
    kbd_save();
    kbd_prune_bonds();                           // the bond of the device it replaced
  }
  k.map_len = n;
  k.map_new = true;
  k.ready = true;
  k.retry_ms = 0;
  if (k.want_valid) sd_ble_gap_conn_param_update(conn, &k.want);   // now the keyboard may save power
  kbd_addr_give();
  kbd_event(k, 1);
}

static void kbd_connect_cb(uint16_t conn) {
  BLEConnection *peer = Bluefruit.Connection(conn);
  uint8_t slot = kbd_connecting_slot < BLE_KBD_COUNT ? kbd_connecting_slot : 0;
  // a registered device always goes to its own slot, whatever the attempt was started for
  for (uint8_t i = 0; peer && i < BLE_KBD_COUNT; i++)
    if (kbds[i].saved && kbds[i].conn == BLE_CONN_HANDLE_INVALID && same_addr(peer->getPeerAddr(), kbds[i].addr)) slot = i;
  Kbd &k = kbds[slot];
  kbd_connecting_ms = 0;
  k.ready = false;
  k.conn = conn;
  k.conn_ms = millis();
  kbd_event(k, 3);
  BLEConnection *c = Bluefruit.Connection(conn);
  bool found = c && k.svc.discover(conn);
  uint8_t chars = 0;
  if (found) {
    BLEClientCharacteristic *list[1 + KBD_MAX_REPORTS] = {&k.map};
    for (int i = 0; i < KBD_MAX_REPORTS; i++) list[1 + i] = &k.rep[i];
    chars = Bluefruit.Discovery.discoverCharacteristic(conn, list, 1 + KBD_MAX_REPORTS);
  }
  DBG("slot %u link up conn %u: HID service %d, %u characteristics, map %d, bonded %d, secured %d", kbd_index(k), conn, (int)found,
      chars, (int)k.map.discovered(), c ? c->bonded() : -1, c ? c->secured() : -1);
  if (!found || !k.map.discovered()) {
    kbd_fail(k, 4);
    return;
  }
  // A device we are bonded with: Bluefruit already started the encryption (kbd_secured_cb
  // follows). A new one: pair (Just Works, no passkey) and bond.
  if (c->secured()) kbd_setup(k);
  else if (!c->bonded()) c->requestPairing();
}

static void kbd_secured_cb(uint16_t conn) {
  BLEConnection *c = Bluefruit.Connection(conn);
  Kbd *k = kbd_by_conn(conn);
  DBG("secured cb conn %u role %d secured %d", conn, c ? c->getRole() : -1, c ? c->secured() : -1);
  if (!c || !k || c->getRole() != BLE_GAP_ROLE_CENTRAL) return;
  if (c->secured() && k->map.discovered()) kbd_setup(*k);
}

static void kbd_disconnect_cb(uint16_t conn, uint8_t reason) {
  DBG("central disconnect conn %u reason 0x%02X", conn, reason);
  Kbd *k = kbd_by_conn(conn);
  if (!k) return;
  bool was_ready = k->ready;
  k->conn = BLE_CONN_HANDLE_INVALID;
  k->ready = false;
  k->want_valid = k->settled = false;
  kbd_lost_ms = millis();
  if (!kbd_setting_up()) kbd_addr_give();
  kbd_event(*k, was_ready ? 2 : 6);             // 6: gone before it was usable
}

static void kbd_scan_hold(bool hold) {
  kbd_hold = hold;
  if (hold && Bluefruit.Scanner.isRunning()) Bluefruit.Scanner.stop();
}

static void kbd_begin() {
  kbd_queue = xQueueCreate(8, sizeof(KbdReport));
  kbd_evt_queue = xQueueCreate(8, 1);
  kbd_boot_ms = millis();
  kbd_load();
  kbd_prune_bonds();
  for (auto &k : kbds) {
    DBG("slot %u: registered %d  %02X:%02X:%02X:%02X:%02X:%02X type %u", kbd_index(k), (int)k.saved, k.addr.addr[5], k.addr.addr[4],
        k.addr.addr[3], k.addr.addr[2], k.addr.addr[1], k.addr.addr[0], k.addr.addr_type);
    k.svc.begin();
    k.map.begin(&k.svc);
    for (int i = 0; i < KBD_MAX_REPORTS; i++) {
      k.rep[i].uuid = BLEUuid((uint16_t)UUID16_CHR_REPORT);
      k.rep[i].begin(&k.svc);
      k.rep[i].setNotifyCallback(kbd_notify_cb);
    }
    k.tmp.begin(&k.svc);
  }
  Bluefruit.Central.setConnectCallback(kbd_connect_cb);
  Bluefruit.Central.setDisconnectCallback(kbd_disconnect_cb);
  // 15 ms: with 7.5 ms two keyboard links and the host link do not fit side by side, and new
  // connections then often fail to come up (reason 0x3E). The device may ask for its own.
  Bluefruit.Central.setConnInterval(12, 12);
  Bluefruit.Security.setSecuredCallback(kbd_secured_cb);
  Bluefruit.setEventCallback(kbd_ble_evt);
  Bluefruit.Scanner.setRxCallback(kbd_scan_cb);
  Bluefruit.Scanner.restartOnDisconnect(false);  // ble_kbd_task() decides
  Bluefruit.Scanner.setInterval(BLE_KBD_SCAN_FAST);
  Bluefruit.Scanner.useActiveScan(false);
}

static void kbd_forget() {
  for (auto &k : kbds) {
    BLEConnection *c = Bluefruit.Connection(k.conn);
    if (c && c->connected()) c->disconnect();
  }
  uint32_t t = millis();
  while (Bluefruit.Central.connected() && millis() - t < 1000) delay(10);
  Bluefruit.Central.clearBonds();
  InternalFS.remove(KBD_FILE);
  InternalFS.remove(KBD_FILE_OLD);
  for (auto &k : kbds) {
    k.saved = false;
    k.retry_ms = 0;
  }
  kbd_new_retry_ms = 0;
  kbd_boot_ms = millis();                        // a new pairing window
}

bool ble_kbd_connected() {
  for (auto &k : kbds)
    if (k.ready) return true;
  return false;
}
bool ble_kbd_info(uint8_t slot, char *name, size_t size, uint8_t addr[6]) {
  if (slot >= BLE_KBD_COUNT || !kbds[slot].ready || !size) return false;
  strncpy(name, kbds[slot].name, size - 1);
  name[size - 1] = 0;
  memcpy(addr, kbds[slot].addr.addr, 6);
  return true;
}
void ble_kbd_forget() {
  kbd_scan_hold(true);
  kbd_forget();
  kbd_scan_hold(false);
}

bool ble_take_kbd_map(uint8_t &slot, const uint8_t *&map, uint16_t &len) {
  for (auto &k : kbds) {
    if (!k.map_new) continue;
    k.map_new = false;
    slot = kbd_index(k);
    map = kbd_map_buf;
    len = k.map_len;
    return true;
  }
  return false;
}

bool ble_take_kbd_report(uint8_t &slot, uint8_t &id, uint8_t *data, uint8_t &len) {
  KbdReport r;
  if (!kbd_queue || xQueueReceive(kbd_queue, &r, 0) != pdTRUE) return false;
  slot = r.slot;
  id = r.id;
  len = r.len;
  memcpy(data, r.data, r.len);
  return true;
}

bool ble_kbd_output(uint8_t slot, uint8_t id, const uint8_t *data, uint8_t len) {
  if (slot >= BLE_KBD_COUNT || !kbds[slot].ready) return false;
  Kbd &k = kbds[slot];
  for (int i = 0; i < KBD_MAX_REPORTS; i++) {
    if (k.rep_type[i] != 2 || k.rep_id[i] != id || !k.rep[i].discovered()) continue;   // 2 = output
    return k.rep[i].write(data, len) == len;     // write without response
  }
  return false;
}

uint8_t ble_take_kbd_event() {
  uint8_t e = 0;
  if (kbd_evt_queue) xQueueReceive(kbd_evt_queue, &e, 0);
  return e;
}

void ble_kbd_task() {
  if (!ble_ok) return;
  uint32_t now = millis();
  bool missing = false;                          // a registered device is not connected
  bool room = false;                             // a slot has no connection
  for (auto &k : kbds) {
    if (k.conn == BLE_CONN_HANDLE_INVALID) {
      room = true;
      if (k.saved) missing = true;
    } else if (!k.ready && now - k.conn_ms > BLE_KBD_SETUP_TIMEOUT_MS) {
      // connected but still not usable: pairing refused, a stale bond
      DBG("slot %u: set-up timed out", kbd_index(k));
      k.conn_ms = now;
      kbd_fail(k, 5);
    }
  }
  if (kbd_setting_up()) return;                  // one at a time
  if (kbd_connecting_ms && now - kbd_connecting_ms > 5000) {   // it stopped advertising meanwhile
    sd_ble_gap_connect_cancel();
    kbd_connecting_ms = 0;
    kbd_addr_give();
  }
  bool want = !kbd_hold && (missing || (room && kbd_pair_window()));
  // fast in the pairing window and right after a keyboard left, slow otherwise
  bool slow = !kbd_pair_window() && now - kbd_lost_ms > BLE_KBD_SCAN_FAST_MS;
  if (slow != kbd_scan_slow && !kbd_connecting_ms) {
    kbd_scan_slow = slow;
    if (Bluefruit.Scanner.isRunning()) Bluefruit.Scanner.stop();   // started again below with the new timing
    if (slow) Bluefruit.Scanner.setInterval(BLE_KBD_SCAN_SLOW);
    else Bluefruit.Scanner.setInterval(BLE_KBD_SCAN_FAST);
  }
  if (want && !kbd_connecting_ms && !Bluefruit.Scanner.isRunning()) {
    bool ok = Bluefruit.Scanner.start(0);
    DBG("scanner start -> %d (slow %d)", ok, (int)kbd_scan_slow);
  } else if (!want && Bluefruit.Scanner.isRunning() && !kbd_connecting_ms) {
    Bluefruit.Scanner.stop();
  }
}
static bool kbd_addr_held() { return kbd_own_addr; }
#else
static bool kbd_addr_held() { return false; }
static void kbd_scan_hold(bool) {}
static void kbd_begin() {}
static void kbd_forget() {}
bool ble_kbd_connected() { return false; }
bool ble_kbd_info(uint8_t, char *, size_t, uint8_t[6]) { return false; }
void ble_kbd_forget() {}
bool ble_take_kbd_map(uint8_t &, const uint8_t *&, uint16_t &) { return false; }
bool ble_take_kbd_report(uint8_t &, uint8_t &, uint8_t *, uint8_t &) { return false; }
bool ble_kbd_output(uint8_t, uint8_t, const uint8_t *, uint8_t) { return false; }
uint8_t ble_take_kbd_event() { return 0; }
void ble_kbd_task() {}
#endif
