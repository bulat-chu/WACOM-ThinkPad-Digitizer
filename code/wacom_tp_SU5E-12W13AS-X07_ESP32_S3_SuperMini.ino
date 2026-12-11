// =============================================================================
//  WACOM/ISDV4 → USB HID Digitizer for ESP32-S3 SuperMini
//  Panel: WACOM DIGITIZER UNIT SU5E-12W13AS-X07 (ThinkPad X200/X201 Tablet)
//
//  IMPORTANT: This uses the ISDV4 protocol (embedded Tablet PC digitizer).
//  The pen packet is 9 bytes long (bytes 7/8 contain X/Y tilt; this
//  panel does not support tilt, so these values are always 0). The lower X and Y bits are not
//  stored entirely in byte2/byte4: these bytes contain only bits [6:2],
//  while the lower 2 bits of X and Y are stored in byte6 (see parse_wacom4).
//  Protocol reference: https://github.com/linuxwacom/input-wacom/wiki/For-Developers:-ISDV4-Protocol
//
//  SLEEP / WAKE:
//  - On USB suspend/disconnect: '0' is sent to the panel and SLEEP is asserted,
//    incoming data is ignored, and no HID reports are sent.
//  - On resume/mount: SLEEP is deasserted, RESET is pulsed, and '1' is sent to the panel;
//    the pen state is reset.
//  - After resume, the USB connection is toggled (tud_disconnect/tud_connect), which
//    forces the host to enumerate the device again (similar to usbreset).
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
//  - Board:            "ESP32S3 Dev Module"; install "esp32" by Espressif Systems v3.3.12 via Boards Manager
//  - The Adafruit TinyUSB Library is NOT required
// =============================================================================

#include "USB.h"
#include "USBHID.h"
#include "WiFi.h"   // included only to explicitly disable the radio; WiFi is not used
#include "tusb.h"   // tud_hid_n_ready / tud_hid_n_report / tud_mounted / tud_suspended / tud_connect

// --- UART pins ---
#define UART_RX_PIN     4
#define UART_TX_PIN     5

// --- Panel control lines ---
#define PANEL_RES_PIN         6      // RESET
#define PANEL_SLP_PIN         7      // SLEEP
#define PANEL_PDCT_PIN        8      // PROXIMITY (выход панели), -1 = не использовать

// Signal polarities are based on the SU-040-X01; VERIFY on hardware
#define PANEL_SLP_SLEEP_LVL   HIGH   // SLEEP level that puts the panel to sleep
#define PANEL_RES_ACTIVE_LVL  LOW    // RESET level that holds the panel in reset
#define PANEL_WAKE_MS         100    // delay after waking/reset

// --- ESP32 power saving while asleep ---
#define WORK_CPU_MHZ    40   // operating frequency (same as in IDE settings)
#define SLEEP_CPU_MHZ   0    // frequency while asleep; 0 = do not change
#define SLEEP_LOOP_MS   50   // sleep-state polling interval

// --- ISDV4 protocol ---
#define WACOM4_BAUD       19200
#define WACOM4_PACKET_LEN 9   // 9 bytes (bytes 7/8 contain unused X/Y tilt values)
#define WACOM4_CMD_START  '1'
#define WACOM4_CMD_STOP   '0'
#define PANEL_STOP_MS     50     // delay between sending '0' and asserting SLEEP

// --- Restart if a report cannot be sent for this long while USB is active ---
#define STUCK_TIMEOUT_MS  5000

// --- Toggle USB connection after wake-up ---
#define RESUME_SETTLE_MS  500   // wait for the host to wake up
#define RECONNECT_MS      300   // USB disconnect duration

// --- Coordinate limits (single source of truth; the descriptor uses these values) ---
#define MAX_X        6576
#define MAX_Y        4128
#define MAX_PRESSURE 255

// Split a value into bytes for the HID descriptor (little-endian)
#define LO8(v) ((v) & 0xFF)
#define HI8(v) (((v) >> 8) & 0xFF)

// =============================================================================
//  HID REPORT DESCRIPTOR — Digitizer / Stylus
//
//  Byte 0:
//    bit0 = Tip
//    bit1 = Side Button 1
//    bit2 = Side Button 2 / Eraser
//    bit3 = Invert           (pen is flipped; eraser is in range)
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
    0x95, 0x02,  // padding to complete the byte
    0x81, 0x03,
    0x05, 0x01,
    0x09, 0x30,
    0x15, 0x00,
    0x26, LO8(MAX_X), HI8(MAX_X),   // Logical Max
    0x46, LO8(MAX_X), HI8(MAX_X),   // Physical Max
    0x55, 0x0D,
    0x65, 0x11,
    0x75, 0x10,
    0x95, 0x01,
    0x81, 0x02,
    0x09, 0x31,
    0x15, 0x00,
    0x26, LO8(MAX_Y), HI8(MAX_Y),   // Logical Max
    0x46, LO8(MAX_Y), HI8(MAX_Y),   // Physical Max
    0x75, 0x10,
    0x95, 0x01,
    0x81, 0x02,
    // Pressure (0–255, 8 bits)
    0x05, 0x0D,
    0x09, 0x30,
    0x15, 0x00,
    0x26, LO8(MAX_PRESSURE), HI8(MAX_PRESSURE),
    0x46, LO8(MAX_PRESSURE), HI8(MAX_PRESSURE),
    0x75, 0x08,
    0x95, 0x01,
    0x81, 0x02,
    0xC0,
    0xC0
};

// Report structure — matches the HID descriptor
struct __attribute__((packed)) PenReport {
    uint8_t  buttons;
    uint16_t x;
    uint16_t y;
    uint8_t  pressure;
};

// Parsed ISDV4 packet data
struct PenState {
    bool     proximity;
    bool     is_eraser;
    bool     tip;
    bool     side_button;
    uint16_t x, y;
    uint16_t pressure;
};

// =============================================================================
//  HID устройство
//  Reports are sent directly through TinyUSB (tud_hid_n_report), not through
//  USBHID::SendReport(), which uses an internal semaphore that can remain
//  locked forever if USB goes to sleep during transmission.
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

    // true — the report was accepted by the USB stack
    bool sendReport(const PenReport* report) {
        if (!tud_hid_n_ready(0)) return false;   // not connected / suspended / endpoint busy
        return tud_hid_n_report(0, 0, report, sizeof(PenReport));
    }

    USBHID hid;
};

WacomHID wacom;
PenReport pen_report = {};
bool     report_pending   = false;   // an unsent state is pending
uint32_t pending_since_ms = 0;

// active_tool: set when the pen first enters proximity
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
volatile bool usb_resumed    = false;   // set only on RESUME, not STARTED
bool panel_awake = false;               // actual panel state

static void usbEventCallback(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if (base != ARDUINO_USB_EVENTS) return;
    switch (id) {
        case ARDUINO_USB_SUSPEND_EVENT:
        case ARDUINO_USB_STOPPED_EVENT:    // bus reset / cable disconnected
            usb_want_awake = false;
            break;
        case ARDUINO_USB_RESUME_EVENT:
            usb_want_awake = true;
            usb_resumed    = true;         // request re-enumeration
            break;
        case ARDUINO_USB_STARTED_EVENT:    // (re-)enumeration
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
    Serial1.flush();                 // wait until the byte has actually been sent over UART
    delay(PANEL_STOP_MS);            // give the panel time to process the command
    digitalWrite(PANEL_SLP_PIN, PANEL_SLP_SLEEP_LVL);
    drain_uart();
    buf_len = 0;
    reset_pen_state();
    report_pending = false;          // host is asleep; there is nowhere to send reports
    panel_awake = false;
#if SLEEP_CPU_MHZ > 0
    setCpuFrequencyMhz(SLEEP_CPU_MHZ);   // lower the frequency as the final step
#endif
}

static void panel_wake() {
#if SLEEP_CPU_MHZ > 0
    setCpuFrequencyMhz(WORK_CPU_MHZ);    // restore the frequency before doing anything else
#endif
    digitalWrite(PANEL_SLP_PIN, !PANEL_SLP_SLEEP_LVL);

    // brief hardware reset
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

    // report the current state to the host (pen out of range, buttons released)
    report_pending = true;
    pending_since_ms = millis();
}

// Send the latest state if USB is ready
static void try_send() {
    if (!report_pending) return;
    if (wacom.sendReport(&pen_report)) {
        report_pending = false;
    }
}

// =============================================================================
//  Parse a 9-byte ISDV4 pen packet (no tilt support):
//
//  byte0: bit7=1(sync) bit6=0(event) bit5=proximity bit2=eraser/side2
//         bit1=side1 bit0=tip
//  byte1: X[13:7]                      (все 7 бит)
//  byte2: bits 2-6 = X[6:2]
//  byte3: Y[13:7]
//  byte4: bits 2-6 = Y[6:2]
//  byte5: Pressure[6:0]
//  byte6: bits 5-6 = X[1:0], bits 3-4 = Y[1:0], bits 0-2 = Pressure[9:7]
//  byte7: Y tilt (unused, always 0)
//  byte8: X tilt (unused, always 0)
// =============================================================================
PenState parse_wacom4(uint8_t* pkt) {
    PenState s;
    s.proximity   = pkt[0] & 0x20;
    s.is_eraser   = pkt[0] & 0x04;
    s.side_button = pkt[0] & 0x02;
    s.tip         = pkt[0] & 0x01;

    uint16_t x_hi  = pkt[1] & 0x7F;           // X[13:7]
    uint16_t x_mid = (pkt[2] >> 2) & 0x1F;    // X[6:2]
    uint16_t x_lo  = (pkt[6] >> 5) & 0x03;    // X[1:0]
    s.x = (x_hi << 7) | (x_mid << 2) | x_lo;

    uint16_t y_hi  = pkt[3] & 0x7F;           // Y[13:7]
    uint16_t y_mid = (pkt[4] >> 2) & 0x1F;    // Y[6:2]
    uint16_t y_lo  = (pkt[6] >> 3) & 0x03;    // Y[1:0]
    s.y = (y_hi << 7) | (y_mid << 2) | y_lo;

    uint16_t p_lo = pkt[5] & 0x7F;            // Pressure[6:0]
    uint16_t p_hi = pkt[6] & 0x07;            // Pressure[9:7]
    s.pressure = (p_hi << 7) | p_lo;          // actual maximum for this panel is 255

    return s;
}

// =============================================================================
//  SETUP
// =============================================================================
void setup() {
    // WiFi and Bluetooth are not used in this project; disable them explicitly
    // to avoid unnecessary power consumption while idle.
    WiFi.mode(WIFI_OFF);
    btStop();

    // Set the panel control lines to their safe (operational) state
    pinMode(PANEL_RES_PIN, OUTPUT);
    digitalWrite(PANEL_RES_PIN, !PANEL_RES_ACTIVE_LVL);
    pinMode(PANEL_SLP_PIN, OUTPUT);
    digitalWrite(PANEL_SLP_PIN, !PANEL_SLP_SLEEP_LVL);
#if PANEL_PDCT_PIN >= 0
    pinMode(PANEL_PDCT_PIN, INPUT);
#endif

    // USB HID
    USB.onEvent(usbEventCallback);
    USB.productName("DIGITIZER UNIT SU5E-12W13AS-X07");
    USB.manufacturerName("WACOM");
    wacom.begin();
    wacom.hid.begin();
    USB.begin();

    delay(1000);

    Serial1.setRxBufferSize(256);
    Serial1.begin(WACOM4_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    delay(100);

    panel_wake();   // reset + explicitly start the coordinate stream
}

// =============================================================================
//  LOOP
// =============================================================================
void loop() {
    // --- Sleep / wake-up transitions ---
    bool want = usb_want_awake;
    if (want && !panel_awake)      panel_wake();
    else if (!want && panel_awake) panel_sleep();

    // --- After resume: force re-enumeration, similar to usbreset ---
    if (usb_resumed) {
        usb_resumed = false;
        delay(RESUME_SETTLE_MS);
        tud_disconnect();
        delay(RECONNECT_MS);
        tud_connect();
    }

    // --- Ignore everything while asleep ---
    if (!panel_awake) {
        drain_uart();
        delay(SLEEP_LOOP_MS);
        return;
    }

    // --- Read UART ---
    while (Serial1.available()) {
        uint8_t b = Serial1.read();

        // Synchronization: the first packet byte must have bit 7 set to 1
        if (buf_len == 0 && !(b & 0x80)) continue;

        buf[buf_len++] = b;

        if (buf_len >= WACOM4_PACKET_LEN) {
            PenState pen = parse_wacom4(buf);
            buf_len = 0;

            if (pen.proximity) {
                // Set the tool type when it first enters proximity
                if (active_tool == TOOL_NONE) {
                    active_tool = pen.is_eraser ? TOOL_ERASER : TOOL_PEN;
                }

                // Clamp values to the descriptor limits
                pen_report.x        = pen.x > MAX_X ? MAX_X : pen.x;
                pen_report.y        = pen.y > MAX_Y ? MAX_Y : pen.y;
                pen_report.pressure = (uint8_t)(pen.pressure > MAX_PRESSURE ? MAX_PRESSURE : pen.pressure);

                uint8_t btns = (1 << 4);  // In Range is always set while in proximity

                if (active_tool == TOOL_ERASER) {
                    btns |= (1 << 3);  // Invert
                    btns |= (1 << 2);  // Eraser
                    if (pen.pressure > 0) btns |= (1 << 0);  // Tip (касание по давлению)
                } else {
                    if (pen.tip)         btns |= (1 << 0);  // Tip Switch
                    if (pen.side_button) btns |= (1 << 1);  // Barrel Switch
                    // Barrel Switch 2 is reserved and currently unused
                }

                pen_report.buttons = btns;

            } else {
                // Pen has left proximity — reset state
                active_tool         = TOOL_NONE;
                pen_report.buttons  = 0;
                pen_report.pressure = 0;
            }

            if (!report_pending) pending_since_ms = millis();
            report_pending = true;
            try_send();
        }
    }

    // --- Retry if the endpoint was busy ---
    try_send();

    // --- Failsafe: USB is active, but reports are not being sent ---
    if (report_pending && tud_mounted() && !tud_suspended() &&
        (millis() - pending_since_ms) > STUCK_TIMEOUT_MS) {
        ESP.restart();
    }
}
