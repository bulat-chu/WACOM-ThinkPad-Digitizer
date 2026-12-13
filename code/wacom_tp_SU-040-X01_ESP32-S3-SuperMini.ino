// =============================================================================
//  WACOM IV → USB HID Digitizer for ESP32-S3 SuperMini
//  Panel: WACOM DIGITIZER UNIT SU-040-X01 (ThinkPad X60/X61 Tablet)
//
//  SLEEP / WAKE:
//  - On USB suspend/disconnect: '0' is sent to the panel and SLEEP is asserted;
//    incoming data is ignored and no HID reports are sent.
//  - On resume/mount: SLEEP is released, RESET is pulsed, '1' is sent to the
//    panel and the pen state is reset.
//  - After resume the USB connection is toggled (tud_disconnect/tud_connect),
//    which forces the host to re-enumerate the device (similar to usbreset).
// =============================================================================
//
//  WIRING:
//  ┌─────────────────────┬────────────────────────────────────────────────────────┐
//  │  SU5E-12W13AS-X07   │ ESP32-S3 SuperMini                                     │
//  ├─────────────────────┼────────────────────────────────────────────────────────┤
//  │ TX                  │ GPIO4  (RX1)                                           │
//  │ RX                  │ GPIO5  (TX1)                                           │
//  │ GND                 │ GND                                                    │
//  │ VCC (3.3V)          │ 3V3                                                    │
//  │ RESET               │ GPIO6 (normally tied to GND).                          │
//  │                     │ OR connect to GND through a 4.7–10 kΩ resistor if      │
//  │                     │ GPIO6 is not connected                                 │
//  │                     │                                                        │
//  │ SLEEP               │ GPIO7                                                  │
//  │ PROXIMITY           │ GPIO8 (optional)                                       │
//  └─────────────────────┴────────────────────────────────────────────────────────┘
//
//  ARDUINO IDE SETTINGS:
//  - USB Mode:         "USB-OTG (TinyUSB)"
//  - USB CDC On Boot:  "Disabled"
//  - CPU Frequency:    40 MHz
//  - Board:            "ESP32S3 Dev Module"; "esp32" by Espressif Systems v3.3.12
//  - The Adafruit TinyUSB Library is NOT required
// =============================================================================

#include "USB.h"
#include "USBHID.h"
#include "WiFi.h"   // only to disable the radio explicitly; WiFi is not used
#include "tusb.h"   // tud_hid_n_ready / tud_hid_n_report / tud_mounted / tud_suspended / tud_connect

// --- UART pins ---
#define UART_RX_PIN     4
#define UART_TX_PIN     5

// --- Panel control pins ---
#define PANEL_RES_PIN         6      // RESET
#define PANEL_SLP_PIN         7      // SLEEP
#define PANEL_PDCT_PIN        8      // PROXIMITY (panel output), -1 = unused

// Signal polarities; VERIFY on hardware
#define PANEL_SLP_SLEEP_LVL   HIGH   // SLEEP level that puts the panel to sleep
#define PANEL_RES_ACTIVE_LVL  LOW    // RESET level that holds the panel in reset
#define PANEL_WAKE_MS         100    // delay after wake/reset

// --- ESP32 power saving while asleep ---
#define WORK_CPU_MHZ    40   // same as the IDE setting
#define SLEEP_CPU_MHZ   0    // 0 = do not change the frequency while asleep
#define SLEEP_LOOP_MS   50   // polling interval while asleep

// --- Wacom IV protocol ---
#define WACOM4_BAUD       19200
#define WACOM4_PACKET_LEN 7
#define WACOM4_CMD_START  '1'
#define WACOM4_CMD_STOP   '0'
#define PANEL_STOP_MS     50     // delay between sending '0' and asserting SLEEP

// --- Restart if a report cannot be sent for this long while USB is active ---
#define STUCK_TIMEOUT_MS  5000

// --- USB reconnect after resume ---
#define RESUME_SETTLE_MS  500   // let the host finish waking up
#define RECONNECT_MS      300   // USB disconnect duration

// --- Coordinate limits (must match the descriptor below) ---
#define MAX_X        6144
#define MAX_Y        4608
#define MAX_PRESSURE 255   // 7 pressure bits + 1 bit from byte 6

// =============================================================================
//  HID REPORT DESCRIPTOR — Digitizer / Stylus
//
//  Byte 0:
//    bit0 = Tip
//    bit1 = Side Button 1
//    bit2 = Side Button 2 / Eraser
//    bit3 = Invert           (pen flipped; eraser in range)
//    bit4 = In Range         (proximity)
//    bit5 = Tablet Pick (reserved)
//    bit6-7 = padding
//  Byte 1-2: X (uint16 LE)
//  Byte 3-4: Y (uint16 LE)
//  Byte 5:   Pressure (uint8, 0–255)
// =============================================================================
static const uint8_t hid_descriptor[] = {
  0x05, 0x0D,
  0x09, 0x01,
  0xA1, 0x01,
    0x09, 0x20,
    0xA1, 0x00,
      // Buttons: 6 bits + 2 padding bits
      0x09, 0x42,  // Tip Switch
      0x09, 0x44,  // Barrel Switch
      0x09, 0x45,  // Eraser
      0x09, 0x3C,  // Invert
      0x09, 0x32,  // In Range
      0x09, 0x46,  // Tablet Pick (Barrel Switch 2, reserved)
      0x15, 0x00,
      0x25, 0x01,
      0x75, 0x01,
      0x95, 0x06,
      0x81, 0x02,
      0x95, 0x02,  // padding
      0x81, 0x03,
      // X
      0x05, 0x01,
      0x09, 0x30,
      0x15, 0x00,
      0x27, 0x00, 0x18, 0x00, 0x00,  // max 6144
      0x47, 0x00, 0x18, 0x00, 0x00,
      0x55, 0x0D,
      0x65, 0x11,
      0x75, 0x10,
      0x95, 0x01,
      0x81, 0x02,
      // Y
      0x09, 0x31,
      0x15, 0x00,
      0x27, 0x00, 0x12, 0x00, 0x00,  // max 4608
      0x47, 0x00, 0x12, 0x00, 0x00,
      0x75, 0x10,
      0x95, 0x01,
      0x81, 0x02,
      // Pressure (0–255, 8 bits)
      0x05, 0x0D,
      0x09, 0x30,
      0x15, 0x00,
      0x26, 0xFF, 0x00,
      0x46, 0xFF, 0x00,
      0x75, 0x08,
      0x95, 0x01,
      0x81, 0x02,
    0xC0,
  0xC0
};

// Matches the HID descriptor
struct __attribute__((packed)) PenReport {
  uint8_t  buttons;
  uint16_t x;
  uint16_t y;
  uint8_t  pressure;
};

struct PenState {
  bool     proximity;
  bool     is_eraser;
  bool     tip;
  bool     side_button;
  uint16_t x, y;
  uint8_t  pressure;
};

// =============================================================================
//  HID device
//  Reports go straight through TinyUSB (tud_hid_n_report) instead of
//  USBHID::SendReport(), whose internal semaphore can stay locked forever if
//  USB suspends during a transfer.
// =============================================================================
class WacomHID : public USBHIDDevice {
public:
  WacomHID() {}

  void begin() {
    hid.addDevice(this, sizeof(hid_descriptor));
  }

  uint16_t _onGetDescriptor(uint8_t* dst) {
    memcpy(dst, hid_descriptor, sizeof(hid_descriptor));
    return sizeof(hid_descriptor);
  }

  // true if the report was accepted by the USB stack
  bool sendReport(const PenReport* report) {
    if (!tud_hid_n_ready(0)) return false;   // not mounted / suspended / endpoint busy
    return tud_hid_n_report(0, 0, report, sizeof(PenReport));
  }

  USBHID hid;
};

WacomHID wacom;
PenReport pen_report = {};
bool     report_pending   = false;   // latest state not yet sent
uint32_t pending_since_ms = 0;

// Tool is latched when the pen first enters proximity
#define TOOL_NONE   0
#define TOOL_PEN    1
#define TOOL_ERASER 2
uint8_t active_tool = TOOL_NONE;

uint8_t buf[WACOM4_PACKET_LEN * 2];
uint8_t buf_len = 0;

// =============================================================================
//  Sleep / wake-up
// =============================================================================
volatile bool usb_want_awake = true;    // set by USB events
volatile bool usb_resumed    = false;   // set on RESUME only, not on STARTED
bool panel_awake  = false;              // actual panel state

static void usbEventCallback(void* arg, esp_event_base_t base, int32_t id, void* data) {
  if (base != ARDUINO_USB_EVENTS) return;
  switch (id) {
    case ARDUINO_USB_SUSPEND_EVENT:
    case ARDUINO_USB_STOPPED_EVENT:    // bus reset / cable unplugged
      usb_want_awake = false;
      break;
    case ARDUINO_USB_RESUME_EVENT:
      usb_want_awake = true;
      usb_resumed    = true;           // request re-enumeration
      break;
    case ARDUINO_USB_STARTED_EVENT:
      usb_want_awake = true;
      break;
    default:
      break;
  }
}

static void reset_pen_state() {
  active_tool         = TOOL_NONE;
  pen_report.buttons  = 0;
  pen_report.pressure = 0;
}

static void drain_uart() {
  while (Serial1.available()) Serial1.read();
}

static void panel_sleep() {
  Serial1.write(WACOM4_CMD_STOP);
  Serial1.flush();                 // wait until the byte is actually sent
  delay(PANEL_STOP_MS);            // let the panel process the command
  digitalWrite(PANEL_SLP_PIN, PANEL_SLP_SLEEP_LVL);
  drain_uart();
  buf_len = 0;
  reset_pen_state();
  report_pending = false;          // host is asleep, nowhere to send
  panel_awake = false;
#if SLEEP_CPU_MHZ > 0
  setCpuFrequencyMhz(SLEEP_CPU_MHZ);   // last step
#endif
}

static void panel_wake() {
#if SLEEP_CPU_MHZ > 0
  setCpuFrequencyMhz(WORK_CPU_MHZ);    // first step
#endif
  digitalWrite(PANEL_SLP_PIN, !PANEL_SLP_SLEEP_LVL);

  // short hardware reset
  digitalWrite(PANEL_RES_PIN, PANEL_RES_ACTIVE_LVL);
  delay(5);
  digitalWrite(PANEL_RES_PIN, !PANEL_RES_ACTIVE_LVL);
  delay(PANEL_WAKE_MS);

  drain_uart();
  buf_len = 0;
  reset_pen_state();
  Serial1.write(WACOM4_CMD_START);
  Serial1.flush();
  panel_awake = true;

  // tell the host the current state (pen out of range, buttons released)
  report_pending = true;
  pending_since_ms = millis();
}

static void try_send() {
  if (!report_pending) return;
  if (wacom.sendReport(&pen_report)) {
    report_pending = false;
  }
}

// =============================================================================
//  Parse a 7-byte Wacom IV pen packet
// =============================================================================
PenState parse_wacom4(uint8_t* pkt) {
  PenState s;
  s.proximity   = pkt[0] & 0x20;
  s.is_eraser   = pkt[0] & 0x04;
  s.side_button = pkt[0] & 0x02;
  s.tip         = pkt[0] & 0x01;

  s.x = ((uint16_t)(pkt[1] & 0x7F) << 7) | (pkt[2] & 0x7F);
  s.y = ((uint16_t)(pkt[3] & 0x7F) << 7) | (pkt[4] & 0x7F);

  uint8_t pressure = ((pkt[6] & 0x01) << 7) | (pkt[5] & 0x7F);
  s.pressure = pressure;

  return s;
}

// =============================================================================
//  SETUP
// =============================================================================
void setup() {
  // Radios are unused; disable them to save power
  WiFi.mode(WIFI_OFF);
  btStop();

  // Panel control lines to their operating state
  pinMode(PANEL_RES_PIN, OUTPUT);
  digitalWrite(PANEL_RES_PIN, !PANEL_RES_ACTIVE_LVL);
  pinMode(PANEL_SLP_PIN, OUTPUT);
  digitalWrite(PANEL_SLP_PIN, !PANEL_SLP_SLEEP_LVL);
#if PANEL_PDCT_PIN >= 0
  pinMode(PANEL_PDCT_PIN, INPUT);
#endif

  // USB HID
  USB.onEvent(usbEventCallback);
  USB.productName("DIGITIZER UNIT SU-040-X01");
  USB.manufacturerName("WACOM");
  wacom.begin();
  wacom.hid.begin();
  USB.begin();

  delay(1000);

  Serial1.setRxBufferSize(256);
  Serial1.begin(WACOM4_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(100);

  panel_wake();
}

// =============================================================================
//  LOOP
// =============================================================================
void loop() {
  bool want = usb_want_awake;
  if (want && !panel_awake)      panel_wake();
  else if (!want && panel_awake) panel_sleep();

  // After resume: force re-enumeration (similar to usbreset)
  if (usb_resumed) {
    usb_resumed = false;
    delay(RESUME_SETTLE_MS);
    tud_disconnect();
    delay(RECONNECT_MS);
    tud_connect();
  }

  if (!panel_awake) {
    drain_uart();
    delay(SLEEP_LOOP_MS);
    return;
  }

  while (Serial1.available()) {
    uint8_t b = Serial1.read();

    // Sync: the first byte of a packet has bit 7 set
    if (buf_len == 0 && !(b & 0x80)) continue;

    buf[buf_len++] = b;

    if (buf_len >= WACOM4_PACKET_LEN) {
      PenState pen = parse_wacom4(buf);
      buf_len = 0;

      if (pen.proximity) {
        if (active_tool == TOOL_NONE) {
          active_tool = pen.is_eraser ? TOOL_ERASER : TOOL_PEN;
        }

        pen_report.x        = pen.x;
        pen_report.y        = pen.y;
        pen_report.pressure = pen.pressure;

        uint8_t btns = (1 << 4);  // In Range

        if (active_tool == TOOL_ERASER) {
          btns |= (1 << 3);  // Invert
          btns |= (1 << 2);  // Eraser
          if (pen.pressure > 0) btns |= (1 << 0);  // Tip, derived from pressure
        } else {
          if (pen.tip)         btns |= (1 << 0);  // Tip Switch
          if (pen.side_button) btns |= (1 << 1);  // Barrel Switch
        }

        pen_report.buttons = btns;

      } else {
        // Pen left proximity
        active_tool         = TOOL_NONE;
        pen_report.buttons  = 0;
        pen_report.pressure = 0;
      }

      if (!report_pending) pending_since_ms = millis();
      report_pending = true;
      try_send();
    }
  }

  // Retry if the endpoint was busy
  try_send();

  // Failsafe: USB is active but reports are not going out
  if (report_pending && tud_mounted() && !tud_suspended() &&
      (millis() - pending_since_ms) > STUCK_TIMEOUT_MS) {
    ESP.restart();
  }
}
