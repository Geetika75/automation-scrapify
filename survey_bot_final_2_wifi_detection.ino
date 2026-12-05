#include <Arduino.h>
#include <MAVLink.h>
#include <stdarg.h>
#include <driver/gpio.h>     // compass pins driven directly (BLOCK 11)
#include <WiFi.h>            // Stage 11: WiFi link to the Jetson (BLOCK 23)
#include <lwip/sockets.h>    // Stage 11: send() that never waits (BLOCK 23)
#include <esp_bt.h>          // Stage 11: Bluetooth off, the radio is only WiFi (BLOCK 23)

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 1 - LINK SETTINGS
// ═══════════════════════════════════════════════════════════════════════════
#define PIN_MAV_RX   18             // R12 TX goes here
#define PIN_MAV_TX   19             // R12 RX goes here
#define MAV_BAUD     57600
#define MAV_PORT     Serial1        // UART1, moved to GPIO18/19 in setup()
#define SYS_ID       1              // our MAVLink system id (QGC is usually 255)
#define COMP_ID      MAV_COMP_ID_AUTOPILOT1

// ArduRover mode numbers, so QGC shows the right names
#define MODE_MANUAL  0
#define MODE_HOLD    4
#define MODE_AUTO   10

bool          armed       = false;
uint32_t      currentMode = MODE_HOLD;
unsigned long lastGcsHbMs = 0;      // when QGC's own heartbeat last arrived

// USB log (Serial Monitor)
void logf(const char* fmt, ...) {
    char buf[200];
    va_list a; va_start(a, fmt); vsnprintf(buf, sizeof(buf), fmt, a); va_end(a);
    Serial.print(buf);
    jetLogPut(buf);                  // Stage 11: also to the Jetson's log viewer over WiFi (BLOCK 23)
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 2 - SEND ONE MAVLINK MESSAGE
//  Every packer below fills a mavlink_message_t; this turns it into bytes on the wire.
// ═══════════════════════════════════════════════════════════════════════════
void sendMavlink(mavlink_message_t* m) {
    uint8_t  buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, m);
    MAV_PORT.write(buf, len);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 3 - HEARTBEAT (1 per second)
//  type = ground rover, autopilot = ArduPilot -> QGC uses its ArduPilot Rover screens.
//  base_mode flags: custom mode in use, + SAFETY_ARMED when armed, + AUTO_ENABLED in Auto.
//  custom_mode = the mode number (0 Manual, 4 Hold, 10 Auto).
// ═══════════════════════════════════════════════════════════════════════════
void sendHeartbeat() {
    uint8_t base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    if (armed)                   base |= MAV_MODE_FLAG_SAFETY_ARMED;
    if (currentMode == MODE_AUTO) base |= MAV_MODE_FLAG_AUTO_ENABLED;
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(SYS_ID, COMP_ID, &m, MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_ARDUPILOTMEGA,
                               base, currentMode, armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
    sendMavlink(&m);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 4 - SYS_STATUS (1 per second): sensor health -> "Ready To Fly"
//  present = sensors we have, enabled = sensors in use, health = bit set if OK.
//  The PREARM_CHECK bit is what QGC shows as Ready / Not Ready.
//  Here everything is reported healthy; in the full firmware the bits come from the
//  compass, the GPS and the motor failsafe.
// ═══════════════════════════════════════════════════════════════════════════
bool healthCompass = true;     // later: compassReady
bool healthGps     = true;     // later: gpsGood()
bool healthPrearm  = true;     // later: motor failsafe running

void sendSysStatus() {
    const uint32_t MAG = MAV_SYS_STATUS_SENSOR_3D_MAG, GPS = MAV_SYS_STATUS_SENSOR_GPS;
    const uint32_t PRE = MAV_SYS_STATUS_PREARM_CHECK;
    mavlink_sys_status_t st;
    memset(&st, 0, sizeof(st));                 // all other fields 0
    st.onboard_control_sensors_present = MAG | GPS | PRE;
    st.onboard_control_sensors_enabled = MAG | GPS | PRE;
    st.onboard_control_sensors_health  = (healthCompass ? MAG : 0) | (healthGps ? GPS : 0) | (healthPrearm ? PRE : 0);
    st.voltage_battery   = UINT16_MAX;          // unknown
    st.current_battery   = -1;                  // unknown
    st.battery_remaining = -1;                  // unknown
    mavlink_message_t m;
    mavlink_msg_sys_status_encode(SYS_ID, COMP_ID, &m, &st);
    sendMavlink(&m);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 5 - MESSAGES TO THE H12 (STATUSTEXT) + USB LOG
//  say() writes the line to the USB log AND to QGC's message panel.
//  STATUSTEXT holds 50 characters - keep messages short.
//  Severity: MAV_SEVERITY_INFO (normal), _WARNING (yellow), _CRITICAL (red, spoken).
// ═══════════════════════════════════════════════════════════════════════════
void sendStatusText(uint8_t severity, const char* text) {
    char t[51];
    strncpy(t, text, 50);
    t[50] = '\0';
    mavlink_message_t m;
    mavlink_msg_statustext_pack(SYS_ID, COMP_ID, &m, severity, t, 0, 0);
    sendMavlink(&m);
}

void say(uint8_t severity, const char* fmt, ...) {
    char buf[160];
    va_list a; va_start(a, fmt); vsnprintf(buf, sizeof(buf), fmt, a); va_end(a);
    logf("[QGC] %s\r\n", buf);
    sendStatusText(severity, buf);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 6 - ARM / DISARM + COMMAND ACK
//  QGC sends MAV_CMD_COMPONENT_ARM_DISARM (400): param1 = 1 arm, 0 disarm.
//  Every command gets a COMMAND_ACK (ACCEPTED / DENIED), then a heartbeat right away
//  so QGC's top bar changes without waiting up to 1 s.
//  Later: disarm also stops the motors and pauses the survey.
// ═══════════════════════════════════════════════════════════════════════════
void sendCommandAck(uint8_t sys, uint8_t comp, uint16_t command, uint8_t result) {
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(SYS_ID, COMP_ID, &m, command, result, 0, 0, sys, comp);
    sendMavlink(&m);
}

void doArm(uint8_t sys, uint8_t comp, uint16_t command) {
    if (!failsafeOk()) {                        // NEW: no motor failsafe -> no arming
        sendCommandAck(sys, comp, command, MAV_RESULT_DENIED);
        say(MAV_SEVERITY_WARNING, "Arm refused: motor failsafe not running");
        return;
    }
    armed = true;
    sendCommandAck(sys, comp, command, MAV_RESULT_ACCEPTED);
    sendHeartbeat();
    say(MAV_SEVERITY_INFO, "ARMED");
}

void doDisarm(uint8_t sys, uint8_t comp, uint16_t command) {
    if (collectBusy()) collectAbort("disarmed");    // Stage 11: a waste collection stops too
    armed = false;
    stopAll("disarmed");                        // NEW: motors off, scan stopped    
    sendCommandAck(sys, comp, command, MAV_RESULT_ACCEPTED);
    sendHeartbeat();
    say(MAV_SEVERITY_INFO, "DISARMED");
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 7 - MODES
//  QGC asks for a mode with SET_MODE or with command DO_SET_MODE (176, param2 = mode).
//  Only the custom mode number is used (QGC may echo our own flags in base_mode).
// ═══════════════════════════════════════════════════════════════════════════
const char* modeName(uint32_t m) {
    return m == MODE_AUTO ? "AUTO" : m == MODE_HOLD ? "HOLD" : m == MODE_MANUAL ? "MANUAL" : "?";
}

void setMode(uint32_t m) {
    if (collectBusy()) collectAbort("mode changed in QGC");   // Stage 11: QGC overrides the Jetson
    if (m != MODE_AUTO && m != MODE_MANUAL) m = MODE_HOLD;   // anything else -> Hold
    if (m != MODE_AUTO) stopAll(m == MODE_HOLD ? "mode Hold" : "mode Manual");   // NEW: leaving Auto stops
    currentMode = m;
    sendHeartbeat();
    say(MAV_SEVERITY_INFO, "Mode %s", modeName(m));
    // later: AUTO starts / resumes the survey, HOLD pauses, MANUAL resets
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 8 - COMMANDS (COMMAND_LONG and COMMAND_INT end up here)
//  Every command is logged on USB, so you can see if QGC's commands arrive at all.
// ═══════════════════════════════════════════════════════════════════════════
void handleCommand(uint16_t command, float p1, float p2, uint8_t sys, uint8_t comp, const char* via) {
    logf("[CMD] COMMAND_%s %u p1=%.1f p2=%.1f from %u/%u\r\n", via, (unsigned)command, p1, p2,
         (unsigned)sys, (unsigned)comp);
    switch (command) {
    case MAV_CMD_COMPONENT_ARM_DISARM:
        if (p1 > 0.5f) doArm(sys, comp, command);
        else           doDisarm(sys, comp, command);
        break;
    case MAV_CMD_DO_SET_MODE:
        sendCommandAck(sys, comp, command, MAV_RESULT_ACCEPTED);
        setMode((uint32_t)p2);
        break;
    default:                                    // anything we do not use: just accept it
        sendCommandAck(sys, comp, command, MAV_RESULT_ACCEPTED);
        break;
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 9 - RECEIVE: bytes -> MAVLink messages -> handleMessage()
//  mavlink_parse_char() is fed ONE byte at a time and returns 1 when a whole, checksum-
//  correct message is complete. [MAV-RX] counts what arrived, for the USB log.
// ═══════════════════════════════════════════════════════════════════════════
mavlink_status_t mavRxStatus;
uint32_t mavRxBytes = 0, mavRxMsgs = 0;
#define RX_IDS 16
uint32_t rxIdList[RX_IDS];
uint16_t rxIdCount[RX_IDS];
uint8_t  rxIdN = 0;

void countRxId(uint32_t id) {
    for (uint8_t i = 0; i < rxIdN; i++) if (rxIdList[i] == id) { rxIdCount[i]++; return; }
    if (rxIdN < RX_IDS) { rxIdList[rxIdN] = id; rxIdCount[rxIdN] = 1; rxIdN++; }
}

void handleMessage(const mavlink_message_t& rx) {
    switch (rx.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:                     // QGC's own heartbeat
        if (rx.sysid != SYS_ID) lastGcsHbMs = millis();
        break;
    case MAVLINK_MSG_ID_SET_MODE: {
        mavlink_set_mode_t sm;
        mavlink_msg_set_mode_decode(&rx, &sm);
        setMode(sm.custom_mode);
    } break;
    case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t c;
        mavlink_msg_command_long_decode(&rx, &c);
        handleCommand(c.command, c.param1, c.param2, rx.sysid, rx.compid, "LONG");
    } break;
    case MAVLINK_MSG_ID_COMMAND_INT: {
        mavlink_command_int_t c;
        mavlink_msg_command_int_decode(&rx, &c);
        handleCommand(c.command, c.param1, c.param2, rx.sysid, rx.compid, "INT");
    } break;
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:            // QGC asks for parameters at connect:
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {          // answer with one, so it stops waiting
        mavlink_message_t m;
        mavlink_msg_param_value_pack(SYS_ID, COMP_ID, &m, "SYS_ID", 1.0f, MAV_PARAM_TYPE_UINT8, 1, 0);
        sendMavlink(&m);
    } break;
                  // --- missions (BLOCK 14) ---
    case MAVLINK_MSG_ID_MISSION_COUNT:        missionOnCount(rx);       break;   // upload starts
    case MAVLINK_MSG_ID_MISSION_ITEM_INT:     missionOnItem(rx);        break;   // one item        
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:    missionOnClear(rx);       break;       
    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: missionOnRequestList(rx); break;   // download / connect
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
    case MAVLINK_MSG_ID_MISSION_REQUEST:      missionOnRequest(rx);     break;
    default: break;
    }
}

void readMavlink() {
    static mavlink_message_t rxMsg;
    uint16_t n = 0;
    while (MAV_PORT.available() && n < 512) {
        uint8_t c = MAV_PORT.read();
        n++;
        if (mavlink_parse_char(MAVLINK_COMM_0, c, &rxMsg, &mavRxStatus)) {
            mavRxMsgs++;
            countRxId(rxMsg.msgid);
            handleMessage(rxMsg);
        }
    }
    mavRxBytes += n;
}
// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 11 - COMPASS (IST8310 inside the CUAV NEO 3, I2C on GPIO21/22)
//  NO Wire, NO library: the IST8310 is read "by hand" (bit-banged I2C, same code as lane2).
//  Why: Wire / the IST8310 library sometimes never returns from a read (motor noise, supply
//  dips on the bus) -> loop() freezes -> no heartbeats -> QGC loses the vehicle.
//  Here EVERY wait has a time limit: a read finishes in a few ms or FAILS - it can never hang.
//  A reading is used only when the IST8310 says it is NEW (data-ready flag) and it looks real.
//  heading = atan2(-x, y)  (same formula as the library: 0 = north, turning RIGHT = heading UP)
// ═══════════════════════════════════════════════════════════════════════════
#define PIN_I2C_SDA          21
#define PIN_I2C_SCL          22
#define HEADING_OFFSET_DEG   0.0f     // nose pointing north should read ~0: put the difference here
#define COMPASS_POLL_MS      200      // read the compass 5 times a second
#define MAG_MIN              20.0f    // |field| outside these = not a real reading
#define MAG_MAX              3000.0f

// IST8310 registers (from its datasheet)
#define IST_ADDR        0x0E          // I2C address
#define IST_WHOAMI      0x00          // reads 0x10
#define IST_STAT1       0x02          // bit 0 = new data ready
#define IST_DATA        0x03          // 6 bytes: X lo, X hi, Y lo, Y hi, Z lo, Z hi
#define IST_CNTL1       0x0A          // write 1 = take ONE measurement
#define IST_CNTL2       0x0B          // write 1 = soft reset

#define BB_HALF_US      10            // half a clock period -> ~50 kHz I2C
#define BB_STRETCH_US   1000          // longest the compass may hold the clock low
#define IST_DRDY_MAX_MS 25            // a measurement must be ready within this

bool     compassReady  = false;
float    headingDeg    = NAN;         // last GOOD heading (NAN = none yet)
float    magAvg        = 0.0f;        // running average field strength
uint32_t compassReads = 0, compassFails = 0, compassRejects = 0, compassSlow = 0;
uint8_t  compassFailStreak = 0;

float wrap360(float d) {
    d = fmodf(d, 360.0f);
    if (d < 0.0f) d += 360.0f;
    return d;
}

// Shortest signed turn from 'from' to 'to': -180..+180 (+ = turn right)
float headingDiff(float from, float to) {
    float d = fmodf(to - from, 360.0f);
    if (d > 180.0f)   d -= 360.0f;
    if (d <= -180.0f) d += 360.0f;
    return d;
}

// --- I2C by hand. The lines are "open drain": we only pull LOW or let go (the pull-up makes HIGH).
const gpio_num_t BB_SDA = (gpio_num_t)PIN_I2C_SDA;
const gpio_num_t BB_SCL = (gpio_num_t)PIN_I2C_SCL;
inline void bbSdaLow() { gpio_set_level(BB_SDA, 0); }
inline void bbSdaRel() { gpio_set_level(BB_SDA, 1); }
inline void bbSclLow() { gpio_set_level(BB_SCL, 0); }
inline int  bbSda()    { return gpio_get_level(BB_SDA); }
inline int  bbScl()    { return gpio_get_level(BB_SCL); }
inline void bbDelay()  { delayMicroseconds(BB_HALF_US); }

bool bbSclRel() {                       // let SCL go high - but wait at most BB_STRETCH_US
    gpio_set_level(BB_SCL, 1);
    uint32_t t0 = micros();
    while (!bbScl()) if ((uint32_t)(micros() - t0) > BB_STRETCH_US) return false;
    return true;
}
void bbPinsInit() {
    gpio_config_t c = {};
    c.pin_bit_mask = (1ULL << PIN_I2C_SDA) | (1ULL << PIN_I2C_SCL);
    c.mode         = GPIO_MODE_INPUT_OUTPUT_OD;
    c.pull_up_en   = GPIO_PULLUP_ENABLE;
    c.pull_down_en = GPIO_PULLDOWN_DISABLE;
    c.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&c);
    bbSdaRel(); gpio_set_level(BB_SCL, 1);
}
bool bbStart() {                        // START: SDA goes low while SCL is high
    bbSdaRel();
    if (!bbSclRel()) return false;
    bbDelay();
    if (!bbSda()) return false;         // somebody holds SDA low: bus not free
    bbSdaLow(); bbDelay(); bbSclLow(); bbDelay();
    return true;
}
void bbStop() { bbSdaLow(); bbDelay(); bbSclRel(); bbDelay(); bbSdaRel(); bbDelay(); }
bool bbWrite(uint8_t b) {               // 8 bits out, true if the compass answered (ACK)
    for (int i = 7; i >= 0; i--) {
        if (b & (1 << i)) bbSdaRel(); else bbSdaLow();
        bbDelay();
        if (!bbSclRel()) return false;
        bbDelay(); bbSclLow();
    }
    bbSdaRel(); bbDelay();
    if (!bbSclRel()) return false;
    bool ack = (bbSda() == 0);
    bbDelay(); bbSclLow(); bbDelay();
    return ack;
}
bool bbRead(uint8_t* out, bool ack) {   // 8 bits in; ack = "send me more"
    uint8_t v = 0;
    bbSdaRel();
    for (int i = 0; i < 8; i++) {
        bbDelay();
        if (!bbSclRel()) return false;
        v = (uint8_t)((v << 1) | (bbSda() ? 1 : 0));
        bbDelay(); bbSclLow();
    }
    if (ack) bbSdaLow(); else bbSdaRel();
    bbDelay();
    if (!bbSclRel()) return false;
    bbDelay(); bbSclLow(); bbSdaRel();
    *out = v;
    return true;
}
bool istWriteReg(uint8_t reg, uint8_t val) {
    if (!bbStart()) { bbStop(); return false; }
    bool ok = bbWrite(IST_ADDR << 1) && bbWrite(reg) && bbWrite(val);
    bbStop();
    return ok;
}
bool istReadRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
    if (!bbStart()) { bbStop(); return false; }
    bool ok = bbWrite(IST_ADDR << 1) && bbWrite(reg) && bbStart() && bbWrite((IST_ADDR << 1) | 1);
    for (uint8_t k = 0; ok && k < n; k++) ok = bbRead(&buf[k], k + 1 < n);
    bbStop();
    return ok;
}
void bbRecoverBus() {                   // compass holds SDA low: 9 clocks free it, then STOP
    bbPinsInit();
    for (int k = 0; k < 9 && !bbSda(); k++) { bbSclLow(); bbDelay(); bbSclRel(); bbDelay(); }
    bbStop();
}

// Set up (or re-set up) the compass: free the bus, soft reset, check WHO_AM_I
bool compassBegin() {
    bbRecoverBus();
    if (!istWriteReg(IST_CNTL2, 0x01)) {
        logf("[Compass] IST8310 not answering - check NEO 3 SDA->21 SCL->22 3.3V GND\r\n");
        return false;
    }
    for (int k = 0; k < 10; k++) {
        delay(2);
        uint8_t id = 0;
        if (istReadRegs(IST_WHOAMI, &id, 1) && id == 0x10) { compassFailStreak = 0; return true; }
    }
    logf("[Compass] IST8310 WHO_AM_I wrong after reset\r\n");
    return false;
}

// One measurement: 0 = ok, else which step failed
uint8_t istMeasure(int16_t* x, int16_t* y, int16_t* z) {
    if (!istWriteReg(IST_CNTL1, 0x01)) return 1;            // start one measurement
    uint32_t t0 = millis();
    uint8_t st = 0;
    for (;;) {                                              // wait for "data ready" - max 25 ms
        delayMicroseconds(500);
        if (!istReadRegs(IST_STAT1, &st, 1)) return 2;
        if (st & 0x01) break;
        if (millis() - t0 > IST_DRDY_MAX_MS) return 3;
    }
    uint8_t b[6];
    if (!istReadRegs(IST_DATA, b, 6)) return 4;
    *x = (int16_t)((b[1] << 8) | b[0]);
    *y = (int16_t)((b[3] << 8) | b[2]);
    *z = (int16_t)((b[5] << 8) | b[4]);
    return 0;
}

// nullptr = reading looks real, else why not
const char* compassCheck(float x, float y, float z) {
    float m = sqrtf(x * x + y * y + z * z);
    if (m < MAG_MIN)          return "field ~zero";
    if (m > MAG_MAX)          return "field too strong";
    if (x == y && y == z)     return "all axes equal";
    if (magAvg > 0.0f && (m < 0.4f * magAvg || m > 2.5f * magAvg)) return "field far from normal";
    magAvg = (magAvg <= 0.0f) ? m : 0.95f * magAvg + 0.05f * m;
    return nullptr;
}

// One reading: heading 0..360, or -1 if it failed / was rejected. Never hangs.
float readHeadingDeg() {
    if (!compassReady) return -1.0f;
    compassReads++;
    uint32_t t0 = millis();
    int16_t x, y, z;
    uint8_t rc = istMeasure(&x, &y, &z);
    if (millis() - t0 > 40) compassSlow++;
    if (rc) {
        compassFails++; compassFailStreak++;
        static const char* why[] = { "", "start not acknowledged", "status read failed",
                                     "no data-ready in 25 ms", "data read failed" };
        logf("[Compass] read failed: %s\r\n", why[rc]);
        return -1.0f;
    }
    const char* bad = compassCheck(x, y, z);
    if (bad) {
        compassRejects++;
        logf("[Compass] rejected (%s): x=%d y=%d z=%d\r\n", bad, x, y, z);
        return -1.0f;
    }
    compassFailStreak = 0;
    float h = atan2f(-(float)x, (float)y) * 180.0f / (float)M_PI;
    return hcApply(wrap360(h + HEADING_OFFSET_DEG));    // Stage 10b: + GPS-learned correction (BLOCK 22)
}

// Median of 3 readings - one glitch cannot change the result (used before turns)
float readHeadingMedian() {
    float v[3]; int n = 0;
    for (int i = 0; i < 3; i++) {
        delay(10);
        float h = readHeadingDeg();
        if (h >= 0.0f) v[n++] = h;
    }
    if (n == 0) return -1.0f;
    if (n == 1) return v[0];
    if (n == 2) return wrap360(v[0] + headingDiff(v[0], v[1]) / 2.0f);
    for (int i = 0; i < 2; i++) for (int j = i + 1; j < 3; j++) if (v[j] < v[i]) { float t = v[i]; v[i] = v[j]; v[j] = t; }
    return v[1];
}

// Every COMPASS_POLL_MS: read, keep the last good heading, reset the bus if it keeps failing
void compassTick() {
    static unsigned long last = 0, lastRecover = 0;
    unsigned long now = millis();
    if (!compassReady || now - last < COMPASS_POLL_MS) return;
    if (turnBusy() || moveSteering()) return;    // a turn / a drive reads the compass itself   
    last = now;
    float h = readHeadingDeg();
    if (h >= 0.0f) headingDeg = h;
    if (compassFailStreak >= 5 && now - lastRecover > 2000UL) {
        lastRecover = now;
        logf("[Compass] %u failed reads in a row - resetting the bus\r\n", (unsigned)compassFailStreak);
        compassReady = compassBegin();
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 12 - GPS (u-blox M9N inside the CUAV NEO 3, UART2: NEO TX -> GPIO16, NEO RX -> GPIO17)
//  The receiver is set to send ONE binary message, UBX NAV-PVT, 10 times a second.
//  NAV-PVT has everything: fix type, satellites, lat/lon, accuracy, velocity north/east.
//  Byte layout of a UBX message:
//    0xB5 0x62 | class | id | length (2 bytes, little endian) | payload | checksum A B
//  ubxFeed() takes one byte at a time and calls ubxHandleFrame() for each complete,
//  checksum-correct message. (Same code as lane2_gps.)
// ═══════════════════════════════════════════════════════════════════════════
#define PIN_GPS_RX        16
#define PIN_GPS_TX        17
#define GPS_NAV_RATE_MS   100        // 10 Hz
#define GPS_DYN_MODEL     0          // 0 = portable (land). 5 = sea (on water).
#define GPS_MIN_SV        10         // "good" needs: 3D fix, >= 10 satellites,
#define GPS_MAX_SACC_MMS  200        //   speed accuracy < 0.2 m/s,
#define GPS_STALE_MS      350        //   newer than 350 ms

struct GpsFix {
    unsigned long rxMs;              // millis() when it arrived (0 = never)
    uint8_t  fixType, numSV;         // 3 = 3D fix
    bool     fixOK;
    int32_t  lat, lon;               // degrees x 1e7
    int32_t  hMSL;                   // height, mm
    int32_t  velN, velE, gSpeed;     // mm/s
    uint32_t hAcc, sAcc;             // position accuracy mm, speed accuracy mm/s
};
GpsFix   gpsFix = {};
uint32_t gpsBaud = 0, gpsPvtCount = 0, gpsCkFail = 0, gpsRxBytes = 0;
unsigned long gpsLastByteMs = 0;

// --- UBX parser ---
enum UbxState { U_SYNC1, U_SYNC2, U_CLASS, U_ID, U_LEN1, U_LEN2, U_PAYLOAD, U_CKA, U_CKB };
UbxState ubxState = U_SYNC1;
uint8_t  ubxBuf[100], ubxClass, ubxId, ubxCkA, ubxCkB;
uint16_t ubxLen, ubxIdx;

uint32_t rdU4(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
int32_t  rdI4(const uint8_t* p) { return (int32_t)rdU4(p); }

void ubxHandleFrame() {
    if (ubxClass == 0x01 && ubxId == 0x07 && ubxLen >= 92) {     // NAV-PVT (offsets from the u-blox manual)
        const uint8_t* p = ubxBuf;
        gpsFix.fixType = p[20];
        gpsFix.fixOK   = (p[21] & 0x01) != 0;
        gpsFix.numSV   = p[23];
        gpsFix.lon     = rdI4(p + 24);
        gpsFix.lat     = rdI4(p + 28);
        gpsFix.hMSL    = rdI4(p + 36);
        gpsFix.hAcc    = rdU4(p + 40);
        gpsFix.velN    = rdI4(p + 48);
        gpsFix.velE    = rdI4(p + 52);
        gpsFix.gSpeed  = rdI4(p + 60);
        gpsFix.sAcc    = rdU4(p + 68);
        gpsFix.rxMs    = millis();
        gpsPvtCount++;
    }
}

void ubxFeed(uint8_t b) {
    switch (ubxState) {
      case U_SYNC1:   if (b == 0xB5) ubxState = U_SYNC2; break;
      case U_SYNC2:   ubxState = (b == 0x62) ? U_CLASS : (b == 0xB5 ? U_SYNC2 : U_SYNC1); break;
      case U_CLASS:   ubxClass = b; ubxCkA = b; ubxCkB = ubxCkA; ubxState = U_ID; break;
      case U_ID:      ubxId = b;  ubxCkA += b; ubxCkB += ubxCkA; ubxState = U_LEN1; break;
      case U_LEN1:    ubxLen = b; ubxCkA += b; ubxCkB += ubxCkA; ubxState = U_LEN2; break;
      case U_LEN2:
        ubxLen |= (uint16_t)b << 8; ubxCkA += b; ubxCkB += ubxCkA; ubxIdx = 0;
        ubxState = (ubxLen > 1024) ? U_SYNC1 : (ubxLen ? U_PAYLOAD : U_CKA);
        break;
      case U_PAYLOAD:
        ubxCkA += b; ubxCkB += ubxCkA;
        if (ubxIdx < sizeof(ubxBuf)) ubxBuf[ubxIdx] = b;
        if (++ubxIdx >= ubxLen) ubxState = U_CKA;
        break;
      case U_CKA: if (b == ubxCkA) ubxState = U_CKB; else { gpsCkFail++; ubxState = U_SYNC1; } break;
      case U_CKB: if (b == ubxCkB) ubxHandleFrame(); else gpsCkFail++; ubxState = U_SYNC1; break;
    }
}

void gpsPoll() {                                  // every loop: feed whatever bytes arrived
    int n = 0;
    while (Serial2.available() && n < 512) { ubxFeed((uint8_t)Serial2.read()); n++; }
    gpsRxBytes += n;
    if (n) gpsLastByteMs = millis();
}

// --- configuration: UBX-CFG-VALSET, RAM only (power cycle = defaults again, so it is sent at boot) ---
void ubxSend(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
    uint8_t a = 0, b = 0;
    uint8_t hdr[6] = { 0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    for (int i = 2; i < 6; i++) { a += hdr[i]; b += a; }
    for (uint16_t i = 0; i < len; i++) { a += payload[i]; b += a; }
    Serial2.write(hdr, 6); Serial2.write(payload, len); Serial2.write(a); Serial2.write(b);
}

void gpsSetKey(uint32_t key, uint32_t value, uint8_t size) {
    uint8_t p[12], n = 0;
    p[n++] = 0x00; p[n++] = 0x01; p[n++] = 0x00; p[n++] = 0x00;        // version 0, layer RAM
    for (int i = 0; i < 4; i++)    p[n++] = (uint8_t)(key >> (8 * i));
    for (uint8_t i = 0; i < size; i++) p[n++] = (uint8_t)(value >> (8 * i));
    ubxSend(0x06, 0x8A, p, n);
    delay(20);
}

void gpsSendConfig() {
    gpsSetKey(0x20910007, 1, 1);                  // NAV-PVT on UART1 every fix
    gpsSetKey(0x30210001, GPS_NAV_RATE_MS, 2);    // 100 ms = 10 Hz
    gpsSetKey(0x20110021, GPS_DYN_MODEL, 1);      // dynamic model
    gpsSetKey(0x10740001, 1, 1);                  // UBX output on
    gpsSetKey(0x10740002, 0, 1);                  // NMEA output off (only UBX)
    gpsSetKey(0x20250038, 0, 1);                  // no "static hold": tiny speeds are reported
    gpsSetKey(0x3025003b, 0, 2);
}

// At boot: try the usual baud rates until NAV-PVT comes back (this NEO 3 uses 38400)
bool gpsBegin() {
    const uint32_t bauds[] = { 38400, 115200, 230400, 9600 };
    for (uint32_t b : bauds) {
        Serial2.end();
        Serial2.setRxBufferSize(2048);
        Serial2.begin(b, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
        delay(50);
        while (Serial2.available()) Serial2.read();
        ubxState = U_SYNC1;
        gpsSendConfig();
        uint32_t c0 = gpsPvtCount;
        unsigned long t0 = millis();
        while (millis() - t0 < 1500) { gpsPoll(); delay(5); }
        if (gpsPvtCount > c0) {
            gpsBaud = b;
            logf("[GPS] u-blox found at %lu baud, NAV-PVT 10 Hz\r\n", (unsigned long)b);
            return true;
        }
    }
    logf("[GPS] no GPS found - check NEO 3 TX->16, RX->17, 5V, GND\r\n");
    return false;
}

// NEO 3 restarted (power dip) -> it forgot the RAM config: send it again
void gpsWatchdog() {
    static unsigned long lastTry = 0;
    unsigned long now = millis();
    if (gpsBaud == 0 || now - lastTry < 3000UL) return;
    unsigned long silent = gpsFix.rxMs ? now - gpsFix.rxMs : now;
    if (silent < 2000UL) return;
    lastTry = now;
    logf("[GPS] no NAV-PVT for %lu ms (%s) - re-sending config\r\n", silent,
         (now - gpsLastByteMs < 1000UL) ? "bytes still arrive" : "NO bytes: wire / power?");
    gpsSendConfig();
}

// Good enough to drive by?
bool gpsGood(unsigned long now) {
    return gpsFix.rxMs != 0 && (now - gpsFix.rxMs) <= GPS_STALE_MS && gpsFix.fixOK
        && gpsFix.fixType >= 3 && gpsFix.numSV >= GPS_MIN_SV && gpsFix.sAcc <= GPS_MAX_SACC_MMS;
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 13 - POSITION + HEADING TO QGC (the bot on the H12 map, compass rose turning)
//  GLOBAL_POSITION_INT  lat/lon/height/speed + heading (centi-degrees) -> map position + arrow
//  ATTITUDE             yaw in radians (-pi..pi)                         -> compass rose
//  GPS_RAW_INT          fix type, satellites, accuracy                    -> GPS icon "14 sats"
//  VFR_HUD              ground speed + heading                            -> speed / heading values
// ═══════════════════════════════════════════════════════════════════════════
void sendPositionTelemetry() {
    unsigned long now = millis();
    float hdg = isnan(headingDeg) ? 0.0f : headingDeg;
    bool  pos = gpsFix.rxMs != 0 && gpsFix.fixType >= 2 && (now - gpsFix.rxMs) < 2000;
    mavlink_message_t m;
    mavlink_msg_global_position_int_pack(SYS_ID, COMP_ID, &m, now,
        pos ? gpsFix.lat : 0, pos ? gpsFix.lon : 0, pos ? gpsFix.hMSL : 0, 0,
        (int16_t)(gpsFix.velN / 10), (int16_t)(gpsFix.velE / 10), 0,       // cm/s
        (uint16_t)((uint32_t)(hdg * 100.0f) % 36000));
    sendMavlink(&m);
    float yaw = hdg * (float)M_PI / 180.0f;
    if (yaw > (float)M_PI) yaw -= 2.0f * (float)M_PI;
    mavlink_msg_attitude_pack(SYS_ID, COMP_ID, &m, now, 0.0f, 0.0f, yaw, 0.0f, 0.0f, 0.0f);
    sendMavlink(&m);
}

void sendGpsTelemetry() {
    unsigned long now = millis();
    bool fresh = gpsFix.rxMs != 0 && (now - gpsFix.rxMs) < 2000;
    uint8_t fix = fresh ? (gpsFix.fixType > 3 ? 3 : gpsFix.fixType) : 0;
    float cog = wrap360(atan2f((float)gpsFix.velE, (float)gpsFix.velN) * 180.0f / (float)M_PI);
    uint32_t eph = gpsFix.hAcc / 10; if (eph > 65534) eph = 65534;          // mm -> cm
    mavlink_message_t m;
    mavlink_msg_gps_raw_int_pack(SYS_ID, COMP_ID, &m, (uint64_t)micros(), fix,
        fresh ? gpsFix.lat : 0, fresh ? gpsFix.lon : 0, fresh ? gpsFix.hMSL : 0,
        (uint16_t)eph, UINT16_MAX, (uint16_t)(gpsFix.gSpeed / 10), (uint16_t)(cog * 100.0f),
        fresh ? gpsFix.numSV : 0, 0, gpsFix.hAcc, 0, 0, 0, 0);
    sendMavlink(&m);
    float hdg = isnan(headingDeg) ? 0.0f : headingDeg;
    mavlink_msg_vfr_hud_pack(SYS_ID, COMP_ID, &m, 0.0f, gpsFix.gSpeed / 1000.0f, (int16_t)hdg, 0, 0.0f, 0.0f);
    sendMavlink(&m);
}

// USB log: one [SENS] line per second
void sensorLogTick() {
    static unsigned long last = 0;
    unsigned long now = millis();
    if (now - last < 1000UL) return;
    last = now;
    logf("[SENS] hdg=%.1f compass=%s reads=%lu fail=%lu rej=%lu slow=%lu | GPS fix=%u sv=%u hAcc=%.1fm good=%d "
        "%.7f,%.7f spd=%.2fm/s pvt=%lu ckfail=%lu\r\n",
        isnan(headingDeg) ? -1.0f : headingDeg, compassReady ? "ok" : "OFF",
        (unsigned long)compassReads, (unsigned long)compassFails, (unsigned long)compassRejects,
        (unsigned long)compassSlow, gpsFix.fixType, gpsFix.numSV, gpsFix.hAcc / 1000.0f, gpsGood(now) ? 1 : 0,
        gpsFix.lat * 1e-7, gpsFix.lon * 1e-7, gpsFix.gSpeed / 1000.0f,
        (unsigned long)gpsPvtCount, (unsigned long)gpsCkFail);
}
// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 14 - MISSION UPLOAD FROM QGC (MAVLink mission protocol)
//  QGC "Upload":   QGC -> MISSION_COUNT (n items)
//                  bot -> MISSION_REQUEST_INT seq 0      QGC -> MISSION_ITEM_INT seq 0
//                  bot -> MISSION_REQUEST_INT seq 1      QGC -> MISSION_ITEM_INT seq 1 ...
//                  bot -> MISSION_ACK (accepted)  after the last item
//  The BOT asks for every item. If an item does not arrive within 1.5 s it asks again
//  (5 times), then gives up. QGC "Download" / connect: MISSION_REQUEST_LIST -> we send our
//  items back the same way. Item 0 is the HOME position (ArduPilot style) - never driven.
// ═══════════════════════════════════════════════════════════════════════════
#define MAX_MISSION_ITEMS   300       // a Survey lane = 2 items (Turnaround 0)

struct MissionItem {
    int32_t  x, y;                    // lat, lon (degrees x 1e7)
    float    z;                       // altitude (not used by the bot)
    float    p1, p2, p3, p4;          // command parameters (kept for download)
    uint16_t command;                 // 16 = MAV_CMD_NAV_WAYPOINT
    uint8_t  frame;
};
MissionItem   misItems[MAX_MISSION_ITEMS];
uint16_t      misCount = 0;           // items QGC announced
bool          misReady = false;       // all items received

bool          upActive = false;       // an upload is in progress
uint16_t      upNext   = 0;           // next item we are waiting for
uint8_t       upSys = 0, upComp = 0, upRetries = 0;
unsigned long upLastMs = 0;

void buildLanes();                    // BLOCK 15

void sendMissionAck(uint8_t sys, uint8_t comp, uint8_t result, uint8_t type) {
    mavlink_message_t m;
    mavlink_msg_mission_ack_pack(SYS_ID, COMP_ID, &m, sys, comp, result, type, 0);
    sendMavlink(&m);
}

void sendMissionRequestInt(uint8_t sys, uint8_t comp, uint16_t seq) {
    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack(SYS_ID, COMP_ID, &m, sys, comp, seq, MAV_MISSION_TYPE_MISSION);
    sendMavlink(&m);
}

// QGC: "I have n items for you"
void missionOnCount(const mavlink_message_t& rx) {
    mavlink_mission_count_t mc;
    mavlink_msg_mission_count_decode(&rx, &mc);
    if (mc.mission_type != MAV_MISSION_TYPE_MISSION) {        // geofence / rally: not used, just accept
        sendMissionAck(rx.sysid, rx.compid, MAV_MISSION_ACCEPTED, mc.mission_type);
        return;
    }
    if (mc.count > MAX_MISSION_ITEMS) {
        sendMissionAck(rx.sysid, rx.compid, MAV_MISSION_NO_SPACE, MAV_MISSION_TYPE_MISSION);
        say(MAV_SEVERITY_WARNING, "Mission too large (max %d items)", MAX_MISSION_ITEMS);
        return;
    }
    misCount  = mc.count;
    misReady  = false;
    upActive  = mc.count > 0;
    upNext    = 0;
    upSys     = rx.sysid;
    upComp    = rx.compid;
    upRetries = 0;
    upLastMs  = millis();
    logf("[MISSION] upload start: %u items\r\n", (unsigned)mc.count);
    if (mc.count == 0) {                                       // empty mission = clear
        misReady = true;
        sendMissionAck(rx.sysid, rx.compid, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_MISSION);
        buildLanes();
    } else {
        sendMissionRequestInt(rx.sysid, rx.compid, 0);         // "send me item 0"
    }
}

// QGC: one item
void missionOnItem(const mavlink_message_t& rx) {
    mavlink_mission_item_int_t mi;
    mavlink_msg_mission_item_int_decode(&rx, &mi);
    if (mi.mission_type != MAV_MISSION_TYPE_MISSION || !upActive) return;
    if (mi.seq != upNext) {                                    // duplicate / out of order: ask again
        sendMissionRequestInt(rx.sysid, rx.compid, upNext);
        return;
    }
    MissionItem& it = misItems[upNext];
    it.x = mi.x;  it.y = mi.y;  it.z = mi.z;
    it.p1 = mi.param1; it.p2 = mi.param2; it.p3 = mi.param3; it.p4 = mi.param4;
    it.command = mi.command;
    it.frame   = mi.frame;
    upNext++;
    upRetries = 0;
    upLastMs  = millis();
    if (upNext >= misCount) {                                  // that was the last one
        upActive = false;
        misReady = true;
        sendMissionAck(rx.sysid, rx.compid, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_MISSION);
        logf("[MISSION] upload complete: %u items\r\n", (unsigned)misCount);
        buildLanes();
    } else {
        sendMissionRequestInt(rx.sysid, rx.compid, upNext);    // "send me the next one"
    }
}

// QGC: "Clear mission"
void missionOnClear(const mavlink_message_t& rx) {
    mavlink_mission_clear_all_t mca;
    mavlink_msg_mission_clear_all_decode(&rx, &mca);
    if (mca.mission_type == MAV_MISSION_TYPE_MISSION) {
        misCount = 0; misReady = false; upActive = false;
        buildLanes();
        say(MAV_SEVERITY_INFO, "Mission cleared");
    }
    sendMissionAck(rx.sysid, rx.compid, MAV_MISSION_ACCEPTED, mca.mission_type);
}

// QGC: "how many items do you have?" (connect / Download)
void missionOnRequestList(const mavlink_message_t& rx) {
    mavlink_mission_request_list_t r;
    mavlink_msg_mission_request_list_decode(&rx, &r);
    uint16_t cnt = (r.mission_type == MAV_MISSION_TYPE_MISSION && misReady) ? misCount : 0;
    mavlink_message_t m;
    mavlink_msg_mission_count_pack(SYS_ID, COMP_ID, &m, rx.sysid, rx.compid, cnt, r.mission_type, 0);
    sendMavlink(&m);
}

// QGC: "send me item seq" (Download) - both the INT and the old message
void missionOnRequest(const mavlink_message_t& rx) {
    uint16_t seq; uint8_t type;
    if (rx.msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT) {
        mavlink_mission_request_int_t r; mavlink_msg_mission_request_int_decode(&rx, &r);
        seq = r.seq; type = r.mission_type;
    } else {
        mavlink_mission_request_t r; mavlink_msg_mission_request_decode(&rx, &r);
        seq = r.seq; type = r.mission_type;
    }
    if (type != MAV_MISSION_TYPE_MISSION || !misReady || seq >= misCount) return;
    const MissionItem& w = misItems[seq];
    mavlink_message_t m;
    mavlink_msg_mission_item_int_pack(SYS_ID, COMP_ID, &m, rx.sysid, rx.compid, seq, w.frame, w.command,
        (seq == 0) ? 1 : 0, 1, w.p1, w.p2, w.p3, w.p4, w.x, w.y, w.z, MAV_MISSION_TYPE_MISSION);
    sendMavlink(&m);
}

// Every loop: an item did not come -> ask again; 5 times nothing -> give up
void missionUploadTick() {
    if (!upActive || millis() - upLastMs < 1500UL) return;
    if (++upRetries > 5) {
        upActive = false;
        misCount = 0;
        sendMissionAck(upSys, upComp, MAV_MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_MISSION);
        say(MAV_SEVERITY_WARNING, "Mission upload timed out at item %u", (unsigned)upNext);
        return;
    }
    upLastMs = millis();
    logf("[MISSION] item %u did not arrive - asking again (%u/5)\r\n", (unsigned)upNext, (unsigned)upRetries);
    sendMissionRequestInt(upSys, upComp, upNext);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 15 - LANES + SCAN POINTS
//  Waypoints = the uploaded items without item 0 (home), without anything that is not a
//  plain waypoint (command 16) and without duplicates.
//  Lanes: QGC Survey with Turnaround 0 sends every lane as 2 waypoints, so
//      lane 1 = WP1 -> WP2,  lane 2 = WP3 -> WP4,  lane 3 = WP5 -> WP6 ...
//      WP2 -> WP3, WP4 -> WP5 ... are the short SHIFTS to the next lane (no scans there).
//  Scan points on a lane: at its START, then every <= STEP_M (equal spacing), NOT at the end:
//      10.0 m lane -> 10 points at 0, 1, 2 ... 9 m
//      18.4 m lane -> 19 points every 0.97 m (0 ... 17.45 m)
//  The lane's end point needs no scan: the next lane starts right next to it (one shift away)
//  and is scanned at its own start.
// ═══════════════════════════════════════════════════════════════════════════
#define STEP_M       1.0f             // largest distance between two scan points on a lane
#define MIN_LANE_M   0.3f             // a lane shorter than this gets only its start scan
#define M_PER_DEG    111320.0         // metres per degree of latitude

struct Wp { double lat, lon; uint16_t seq; };
Wp       wps[MAX_MISSION_ITEMS];
uint16_t nWps   = 0;
uint16_t nLanes = 0;                  // lane i = wps[2i] -> wps[2i+1]
uint16_t planHome = 0, planOther = 0, planDup = 0;

// Local flat-earth metres from (lat0, lon0): fine for survey-sized areas (< a few km)
void geoEN(double lat0, double lon0, double lat, double lon, float* e, float* n) {
    *n = (float)((lat - lat0) * M_PER_DEG);
    *e = (float)((lon - lon0) * M_PER_DEG * cos(lat0 * M_PI / 180.0));
}
float geoDist(double lat0, double lon0, double lat, double lon) {
    float e, n; geoEN(lat0, lon0, lat, lon, &e, &n);
    return sqrtf(e * e + n * n);
}
float geoBearing(double lat0, double lon0, double lat, double lon) {   // 0 = north, 90 = east
    float e, n; geoEN(lat0, lon0, lat, lon, &e, &n);
    return wrap360(atan2f(e, n) * 180.0f / (float)M_PI);
}

float laneLength(uint16_t i)  { return geoDist(wps[2*i].lat, wps[2*i].lon, wps[2*i+1].lat, wps[2*i+1].lon); }
float laneBearing(uint16_t i) { return geoBearing(wps[2*i].lat, wps[2*i].lon, wps[2*i+1].lat, wps[2*i+1].lon); }

// How many scan points a lane gets (start included, end excluded)
uint16_t laneScanCount(float len) {
    if (len < MIN_LANE_M) return 1;
    int n = (int)ceilf(len / STEP_M - 0.05f);     // -0.05: a 10.02 m lane does not get an 11th point
    return (uint16_t)(n < 1 ? 1 : n);
}

// Position of scan point k (0 = lane start) on lane i
void laneScanPoint(uint16_t i, uint16_t k, double* lat, double* lon) {
    const Wp& A = wps[2*i];
    const Wp& B = wps[2*i + 1];
    float f = (float)k / (float)laneScanCount(laneLength(i));   // fraction of the lane
    *lat = A.lat + (B.lat - A.lat) * f;
    *lon = A.lon + (B.lon - A.lon) * f;
}

// USB log: the whole plan. withPoints = also every scan point's lat/lon
void printPlan(bool withPoints) {
    logf("[PLAN] ================= survey =================\r\n");
    logf("[PLAN] items %u: home %u, other %u, duplicates %u skipped -> %u waypoints, %u lanes\r\n",
         (unsigned)misCount, (unsigned)planHome, (unsigned)planOther, (unsigned)planDup,
         (unsigned)nWps, (unsigned)nLanes);
    if (nLanes == 0) { logf("[PLAN] no lanes - upload a Survey (Camera Manual, Turnaround 0)\r\n"); return; }
    float laneM = 0, shiftM = 0;
    uint32_t pts = 0;
    for (uint16_t i = 0; i < nLanes; i++) {
        float len = laneLength(i), brg = laneBearing(i);
        uint16_t n = laneScanCount(len);
        laneM += len; pts += n;
        logf("[PLAN] lane %3u  WP%u->WP%u  %6.2f m  brg %5.1f  %3u scan points every %.2f m\r\n",
             (unsigned)(i + 1), (unsigned)(2*i + 1), (unsigned)(2*i + 2), len, brg, (unsigned)n,
             n > 1 ? len / n : 0.0f);
        if (withPoints) {
            for (uint16_t k = 0; k < n; k++) {
                double la, lo; laneScanPoint(i, k, &la, &lo);
                logf("[PLAN]      scan %3u  %.7f, %.7f  (%.2f m)\r\n", (unsigned)(k + 1), la, lo, len * k / n);
            }
        }
        if (i + 1 < nLanes) {
            float s = geoDist(wps[2*i+1].lat, wps[2*i+1].lon, wps[2*i+2].lat, wps[2*i+2].lon);
            shiftM += s;
            logf("[PLAN]      shift WP%u->WP%u %.2f m (no scan)\r\n", (unsigned)(2*i + 2), (unsigned)(2*i + 3), s);
        }
        delay(2);                                               // let the USB buffer drain
    }
    logf("[PLAN] TOTAL lanes %u (%.1f m) + shifts %.1f m = %.1f m, %lu scan points\r\n",
         (unsigned)nLanes, laneM, shiftM, laneM + shiftM, (unsigned long)pts);
    logf("[PLAN] ==============================================\r\n");
}

// After every upload / clear: waypoints -> lanes -> plan
void buildLanes() {
    nWps = 0; planHome = 0; planOther = 0; planDup = 0;
    for (uint16_t i = 0; i < misCount; i++) {
        const MissionItem& it = misItems[i];
        if (i == 0) { planHome++; continue; }                                   // home: never driven
        if (it.command != MAV_CMD_NAV_WAYPOINT || (it.x == 0 && it.y == 0)) { planOther++; continue; }
        double la = it.x * 1e-7, lo = it.y * 1e-7;
        if (nWps > 0 && geoDist(wps[nWps-1].lat, wps[nWps-1].lon, la, lo) < 0.2f) { planDup++; continue; }
        wps[nWps].lat = la; wps[nWps].lon = lo; wps[nWps].seq = i;
        nWps++;
    }
    nLanes = nWps / 2;
    if (nWps % 2) say(MAV_SEVERITY_WARNING, "Odd waypoint count %u - last not used", (unsigned)nWps);
    uint32_t pts = 0; float total = 0;
    for (uint16_t i = 0; i < nLanes; i++) {
        float len = laneLength(i);
        pts += laneScanCount(len); total += len;
        if (i + 1 < nLanes) total += geoDist(wps[2*i+1].lat, wps[2*i+1].lon, wps[2*i+2].lat, wps[2*i+2].lon);
    }
    if (misCount) say(MAV_SEVERITY_INFO, "Survey: %u lanes, %lu scan pts, %.0f m", (unsigned)nLanes, (unsigned long)pts, total);
    printPlan(pts <= 150);
        runReset();                                   // NEW (Stage 10): a new mission starts over
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 16 - MOTORS (2x L298N) + MOTOR FAILSAFE
//  Same pins and the same direction rule as Stage 1:
//    turnInPlace(+1, spd) = turn RIGHT (clockwise) = compass heading goes UP
//    turnInPlace(-1, spd) = turn LEFT                = compass heading goes DOWN
//  Failsafe: the PWM is made by hardware, so if loop() ever hangs the wheels would keep
//  turning with nobody in control. A small task on the OTHER CPU core checks every 100 ms
//  that loop() is still running (loopBeatMs). Silent for MOTOR_FAILSAFE_MS -> it cuts the
//  motors and sets fsTripped; until loop() has cleaned up, no motor write is allowed.
// ═══════════════════════════════════════════════════════════════════════════
#define PIN_ENA   32     // left-wheel driver: speed (PWM)
#define PIN_IN1   33     // left-wheel driver: direction
#define PIN_IN2   25
#define PIN_ENB   26     // right-wheel driver: speed (PWM)
#define PIN_IN3   27     // right-wheel driver: direction
#define PIN_IN4   14
#define LEDC_FREQ          1000      // 1 kHz PWM suits the L298N
#define LEDC_BITS          8         // speed 0..255
#define MOTOR_FAILSAFE_MS  1500UL    // loop() silent this long -> motors cut

volatile uint32_t loopBeatMs = 0;      // loop() writes millis() here on every pass
volatile bool     fsTripped  = false;  // the failsafe task cut the motors
bool              fsRunning  = false;  // the failsafe task is running

void motorsStop() {
    ledcWrite(PIN_ENA, 0);                                    // no power ...
    ledcWrite(PIN_ENB, 0);
    digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW);   // ... and both inputs equal
    digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW);
}

void leftMotor(uint8_t speed, bool forward) {
    if (fsTripped) { motorsStop(); return; }                  // after a hang: refused until cleaned up
    ledcWrite(PIN_ENA, speed);
    digitalWrite(PIN_IN1, forward ? HIGH : LOW);
    digitalWrite(PIN_IN2, forward ? LOW  : HIGH);
}

void rightMotor(uint8_t speed, bool forward) {
    if (fsTripped) { motorsStop(); return; }
    ledcWrite(PIN_ENB, speed);
    digitalWrite(PIN_IN3, forward ? HIGH : LOW);
    digitalWrite(PIN_IN4, forward ? LOW  : HIGH);
}

// dir > 0 = RIGHT (clockwise): left wheels forward, right wheels back. dir < 0 = LEFT.
void turnInPlace(int8_t dir, uint8_t speed) {
    if (dir > 0) { leftMotor(speed, true);  rightMotor(speed, false); }
    else         { leftMotor(speed, false); rightMotor(speed, true);  }
}

// Called once, early in setup(): pins + PWM, motors off.
void motorsBegin() {
    pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
    pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
    ledcAttach(PIN_ENA, LEDC_FREQ, LEDC_BITS);                // ESP32 Arduino core 3.x
    ledcAttach(PIN_ENB, LEDC_FREQ, LEDC_BITS);
    motorsStop();
    logf("[Motor] L298N ready (left 32/33/25, right 26/27/14)\r\n");
}

void failsafeTask(void* arg) {
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if ((int32_t)(millis() - loopBeatMs) > (int32_t)MOTOR_FAILSAFE_MS) {
            motorsStop();
            fsTripped = true;
        }
    }
}

// Called LAST in setup() (the GPS search at boot takes seconds - that is not a hang).
void failsafeStart() {
    loopBeatMs = millis();
    fsRunning = (xTaskCreatePinnedToCore(failsafeTask, "mfailsafe", 2048, NULL,
                                         configMAX_PRIORITIES - 2, NULL, 0) == pdPASS);
    logf("[Motor] failsafe task %s (cuts the motors if loop() is silent %lu ms)\r\n",
         fsRunning ? "RUNNING" : "*** FAILED - arming refused ***", (unsigned long)MOTOR_FAILSAFE_MS);
}

bool failsafeOk() { return fsRunning; }

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 17 - COMPASS TURN: turn in place to an ABSOLUTE heading (lane2 CTURN, simplified)
//  turnStart(target, tol) starts it, turnTick() runs it every loop - it never blocks.
//    FAR : more than TURN_NEAR_DEG to go -> full speed, compass read every 80 ms.
//    NEAR: within TURN_NEAR_DEG -> pulses: drive 90 ms, stop 200 ms, read, next pulse.
//          A pulse that did not move the bot -> next one longer (+100 ms, max 400) and
//          stronger (+15). Direction flipping back and forth (hunting) -> 40 ms pulses.
//    Reached (|error| <= tol):
//      coarse tol (> 3 deg, scan steps / edges) -> stop, done.
//      exact  tol (<= 3 deg, back to centre)    -> stop, wait 400 ms (the bot coasts!),
//                                                  read again: still inside -> done, else go on.
//  Safety: a bad compass reading stops the motors at once (never turn blind) and waits for a
//  good one; 15 bad in a row = COMPASSFAIL. A reading that jumped more than possible since the
//  last good one (60 deg FAR, 15 deg NEAR) is bad. Whole turn: max 15 s = TIMEOUT.
//  Result in turnResult: TURN_OK / TURN_TIMEOUT / TURN_COMPASSFAIL / TURN_STOPPED.
// ═══════════════════════════════════════════════════════════════════════════
#define TURN_SPEED_FAR      255       // lane2 SPEED_TURN
#define TURN_SPEED_NEAR     200       // lane2 COMPASS_NEAR_SPEED
#define TURN_SPEED_MAX      255
#define TURN_SPEED_STEP     15
#define TURN_TOL_DEG        3.0f      // exact turns (back to centre)
#define TURN_NEAR_DEG       20.0f
#define TURN_POLL_MS        80UL
#define TURN_PULSE_MS       90UL
#define TURN_PULSE_MAX_MS   400UL
#define TURN_PULSE_FINE_MS  40UL
#define TURN_BRAKE_MS       200UL
#define TURN_VERIFY_MS      400UL
#define TURN_MAX_MS         15000UL
#define TURN_FAIL_LIMIT     15
#define TURN_JUMP_FAR_DEG   60.0f
#define TURN_JUMP_NEAR_DEG  15.0f
#define TURN_PROGRESS_MIN   1.0f      // a pulse that moved less than this "did nothing"

#define TURN_NONE         0
#define TURN_OK           1
#define TURN_TIMEOUT      2
#define TURN_COMPASSFAIL  3
#define TURN_STOPPED      4

#define TP_FAR     0                  // driving at full speed
#define TP_NEAR    1                  // next read decides the next pulse
#define TP_PULSE   2                  // a pulse is running
#define TP_BRAKE   3                  // stopped after a pulse, waiting before the read
#define TP_VERIFY  4                  // stopped inside the tolerance, waiting for the coast

bool          turnActive = false;
uint8_t       turnPhase = TP_FAR, turnResult = TURN_NONE;
bool          turnPaused = false;     // motors stopped because of a bad reading
float         turnTarget = 0, turnTol = TURN_TOL_DEG, turnLastGood = 0, turnErr = 0, turnBeforePulse = 0;
int8_t        turnDir = 1, turnPulseDir = 0;
uint8_t       turnFlips = 0, turnFails = 0;
int           turnNearSpeed = TURN_SPEED_NEAR;
unsigned long turnStartMs = 0, turnPhaseEndMs = 0, turnLastPollMs = 0, turnLastLogMs = 0;
unsigned long turnPulseMs = TURN_PULSE_MS;

const char* turnResultName(uint8_t r) {
    return r == TURN_OK ? "OK" : r == TURN_TIMEOUT ? "TIMEOUT" : r == TURN_COMPASSFAIL ? "COMPASSFAIL"
         : r == TURN_STOPPED ? "STOPPED" : "-";
}

bool turnBusy() { return turnActive; }

void turnFinish(uint8_t result) {
    motorsStop();
    turnActive = false;
    turnResult = result;
    logf("[TURN] end %s: heading=%.1f target=%.1f err=%+.1f (%.1f s)\r\n", turnResultName(result),
         turnLastGood, turnTarget, turnErr, (millis() - turnStartMs) / 1000.0f);
}

void turnStop() { if (turnActive) turnFinish(TURN_STOPPED); }

// Start a turn to 'target' (0..360). false = compass unreadable, nothing started.
bool turnStart(float target, float tol) {
    turnTarget = wrap360(target);
    turnTol    = tol;
    turnResult = TURN_NONE;
    float h = readHeadingMedian();
    if (h < 0.0f) {
        turnResult = TURN_COMPASSFAIL;
        logf("[TURN] cannot start: compass unreadable\r\n");
        return false;
    }
    headingDeg     = h;
    turnLastGood   = h;
    turnErr        = headingDiff(h, turnTarget);
    turnStartMs    = millis();
    turnLastPollMs = turnStartMs;
    turnLastLogMs  = 0;
    turnFails = 0; turnPaused = false; turnFlips = 0; turnPulseDir = 0;
    turnNearSpeed  = TURN_SPEED_NEAR;
    turnPulseMs    = TURN_PULSE_MS;
    turnActive     = true;
    logf("[TURN] start: heading=%.1f target=%.1f err=%+.1f tol=%.1f\r\n", h, turnTarget, turnErr, tol);
    if (fabsf(turnErr) <= tol) { turnFinish(TURN_OK); return true; }      // already there
    if (fabsf(turnErr) > TURN_NEAR_DEG) {
        turnPhase = TP_FAR;
        turnDir   = (turnErr > 0.0f) ? 1 : -1;      // kept for the whole FAR part (a ~180 deg
        turnInPlace(turnDir, TURN_SPEED_FAR);        //  turn must not flip back and forth)
    } else {
        turnPhase = TP_NEAR;                         // first pulse at the next read
    }
    return true;
}

void turnTick() {
    if (!turnActive) return;
    unsigned long now = millis();
    if (now - turnStartMs > TURN_MAX_MS) { turnFinish(TURN_TIMEOUT); return; }

    // --- timed phases: is it time to act? ---
    if (turnPhase == TP_PULSE) {
        if ((long)(now - turnPhaseEndMs) < 0) return;
        motorsStop();                                // pulse over: stop and let it settle
        turnPhase = TP_BRAKE;
        turnPhaseEndMs = now + TURN_BRAKE_MS;
        return;
    }
    if (turnPhase == TP_BRAKE || turnPhase == TP_VERIFY) {
        if ((long)(now - turnPhaseEndMs) < 0) return;
    } else if (now - turnLastPollMs < TURN_POLL_MS) {
        return;                                      // FAR / NEAR: read every 80 ms
    }
    turnLastPollMs = now;

    // --- read the compass ---
    float h = readHeadingDeg();
    float maxJump = (turnPhase == TP_FAR) ? TURN_JUMP_FAR_DEG : TURN_JUMP_NEAR_DEG;
    static float   jumpH = 0;
    static uint8_t jumpN = 0;
    if (h >= 0.0f && fabsf(headingDiff(turnLastGood, h)) > maxJump) {
        jumpN = (jumpN > 0 && fabsf(headingDiff(jumpH, h)) <= 5.0f) ? (uint8_t)(jumpN + 1) : 1;
        jumpH = h;
        if (jumpN >= 3) {                            // 3 in a row agree: it is real, not a glitch
            logf("[TURN] 3 readings agree on %.1f (was %.1f) - accepted\r\n", h, turnLastGood);
            jumpN = 0;
        } else {
            logf("[TURN] reading %.1f jumped from %.1f - ignored\r\n", h, turnLastGood);
            h = -1.0f;
        }
    } else if (h >= 0.0f) {
        jumpN = 0;
    }
    if (h < 0.0f) {                                  // bad reading: never turn blind
        turnFails++;
        if (!turnPaused) {
            motorsStop();
            turnPaused = true;
            logf("[TURN] bad compass reading - motors stopped until a good one\r\n");
        }
        if (turnPhase != TP_FAR) turnPhase = TP_NEAR;   // re-decide after the next good read
        if (turnFails == 5) { logf("[TURN] 5 bad readings - resetting the compass bus\r\n"); compassBegin(); }
        if (turnFails >= TURN_FAIL_LIMIT) turnFinish(TURN_COMPASSFAIL);
        return;
    }
    bool wasPaused = turnPaused;
    turnPaused   = false;
    turnFails    = 0;
    turnLastGood = h;
    headingDeg   = h;
    float err = headingDiff(h, turnTarget);
    turnErr = err;

    // --- stood still 400 ms after "reached": does it still hold? ---
    if (turnPhase == TP_VERIFY) {
        if (fabsf(err) <= turnTol) { turnFinish(TURN_OK); return; }
        logf("[TURN] coasted to err=%+.1f - going on\r\n", err);
        turnPhase = TP_NEAR;
    }

    // --- inside the tolerance ---
    if (fabsf(err) <= turnTol) {
        motorsStop();
        if (turnTol > TURN_TOL_DEG + 0.01f) { turnFinish(TURN_OK); return; }   // coarse: done
        turnPhase = TP_VERIFY;
        turnPhaseEndMs = now + TURN_VERIFY_MS;
        logf("[TURN] inside %.1f (err=%+.1f) - checking again in %lu ms\r\n", turnTol, err,
             (unsigned long)TURN_VERIFY_MS);
        return;
    }

    // --- FAR: full speed towards the target ---
    if (fabsf(err) > TURN_NEAR_DEG) {
        if (turnPhase != TP_FAR || wasPaused) turnDir = (err > 0.0f) ? 1 : -1;   // new direction only after a stop
        turnPhase = TP_FAR;
        turnInPlace(turnDir, TURN_SPEED_FAR);
        if (now - turnLastLogMs >= 250UL) {
            turnLastLogMs = now;
            logf("[TURN] FAR  heading=%.1f err=%+.1f\r\n", h, err);
        }
        return;
    }

    // --- NEAR ---
    if (turnPhase == TP_FAR) {                       // just came within 20 deg: stop first
        motorsStop();
        turnPhase = TP_BRAKE;
        turnPhaseEndMs = now + TURN_BRAKE_MS;
        turnPulseDir = 0;
        logf("[TURN] NEAR heading=%.1f err=%+.1f - pulses from here\r\n", h, err);
        return;
    }
    int8_t dir = (err > 0.0f) ? 1 : -1;
    if (turnPulseDir != 0 && !wasPaused) {           // judge the pulse that was just sent
        float moved = headingDiff(turnBeforePulse, h) * turnPulseDir;
        turnFlips = (dir != turnPulseDir) ? (uint8_t)(turnFlips + 1) : 0;
        if (turnFlips >= 2) {
            turnPulseMs = TURN_PULSE_FINE_MS;        // hunting around the target: tiny pulses
        } else if (moved < TURN_PROGRESS_MIN) {      // the pulse did nothing: longer + stronger
            turnPulseMs += 100UL;
            if (turnPulseMs > TURN_PULSE_MAX_MS) turnPulseMs = TURN_PULSE_MAX_MS;
            turnNearSpeed += TURN_SPEED_STEP;
            if (turnNearSpeed > TURN_SPEED_MAX) turnNearSpeed = TURN_SPEED_MAX;
        } else {
            turnPulseMs = TURN_PULSE_MS;             // it moves: normal pulse, keep the speed
        }
    }
    turnBeforePulse = h;
    turnPulseDir    = dir;
    turnInPlace(dir, (uint8_t)turnNearSpeed);
    turnPhase       = TP_PULSE;
    turnPhaseEndMs  = now + turnPulseMs;
    logf("[TURN] NEAR heading=%.1f err=%+.1f -> pulse %s %lu ms @%d\r\n", h, err,
         dir > 0 ? "R" : "L", turnPulseMs, turnNearSpeed);
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 18 - SCAN DANCE (lane2's scan, done by the ESP itself)
//  centre = the lane heading. Every target is centre + a fixed offset, so a short turn can
//  never shift the next one.
//    align     : only if more than 5 deg off the centre: turn to it first (exact)
//    R30, R60  : centre+30, centre+60   coarse (tol 12)        stop 0.4 s  <- look
//    R90       : centre+90              edge   (tol 5)         stop 0.4 s  <- look
//    R->centre : back to centre in ONE turn, exact (tol 3)     must hold within 5
//    L30, L60, L90, L->centre : the same to the left
//  After every turn: 150 ms settle, then a median-of-3 reading checks where it really is.
//  A coarse step that ends a bit off just carries on (the next target is absolute anyway).
//  An edge more than 8 deg off, or a centre more than 5 deg off = SCAN FAULT (like lane2:
//  the scan stops, motors off). The 0.4 s stops are where the Jetson will look (later).
// ═══════════════════════════════════════════════════════════════════════════
#define SCAN_STEP_TOL_DEG    12.0f    // lane2 SCAN_STEP_COARSE_TOL_DEG
#define SCAN_EDGE_TOL_DEG     5.0f    // lane2 SCAN_EDGE_TOL_DEG
#define SCAN_EDGE_OK_DEG      8.0f    // lane2 SCAN_EDGE_REACH_TOL_DEG
#define SCAN_CENTRE_OK_DEG    5.0f    // lane2 SCAN_EDGE_VERIFY_TOL_DEG
#define SCAN_ALIGN_DEG        5.0f    // lane2 SCAN_PRE_ALIGN_TOL_DEG
#define SCAN_DWELL_MS       400UL     // lane2 SEARCH_SETTLE_S: the stop where the camera looks
#define SCAN_SETTLE_MS      150UL     // after every turn, before the check reading

#define SK_STEP    0
#define SK_EDGE    1
#define SK_CENTRE  2

struct ScanItem { const char* name; float offset; uint8_t kind; };
const ScanItem SCAN_ITEMS[] = {
    { "R30",       +30.0f, SK_STEP   },
    { "R60",       +60.0f, SK_STEP   },
    { "R90",       +90.0f, SK_EDGE   },
    { "R->centre",   0.0f, SK_CENTRE },
    { "L30",       -30.0f, SK_STEP   },
    { "L60",       -60.0f, SK_STEP   },
    { "L90",       -90.0f, SK_EDGE   },
    { "L->centre",   0.0f, SK_CENTRE },
};
#define SCAN_N  (int)(sizeof(SCAN_ITEMS) / sizeof(SCAN_ITEMS[0]))

#define SP_TURN    0                  // a turn is running
#define SP_SETTLE  1                  // turn ended, short wait before the check reading
#define SP_DWELL   2                  // standing still, looking

#define SCAN_NONE     0
#define SCAN_DONE     1
#define SCAN_FAULT    2               // a turn could not be done right
#define SCAN_STOPPED  3               // stopped from outside (disarm, mode, link lost, failsafe)

bool          scanActive = false;
int           scanIdx    = 0;         // -1 = align, 0..7 = SCAN_ITEMS
uint8_t       scanPhase  = SP_TURN;
uint8_t       scanResult = SCAN_NONE; // read + cleared by whoever started the scan
float         scanCentre = 0;
unsigned long scanPhaseEndMs = 0, scanStartMs = 0;
char          scanWhy[60] = "";

const char* scanItemName(int i) { return i < 0 ? "align" : SCAN_ITEMS[i].name; }
uint8_t     scanItemKind(int i) { return i < 0 ? SK_CENTRE : SCAN_ITEMS[i].kind; }
float       scanItemTarget(int i) { return i < 0 ? scanCentre : wrap360(scanCentre + SCAN_ITEMS[i].offset); }
float       scanItemTol(int i) {
    uint8_t k = scanItemKind(i);
    return k == SK_STEP ? SCAN_STEP_TOL_DEG : k == SK_EDGE ? SCAN_EDGE_TOL_DEG : TURN_TOL_DEG;
}

void scanEnd(uint8_t result, const char* why) {
    turnStop();
    motorsStop();
    scanActive = false;
    scanResult = result;
    strncpy(scanWhy, why, sizeof(scanWhy) - 1);
    scanWhy[sizeof(scanWhy) - 1] = '\0';
    logf("[SCAN] %s: %s (%.1f s)\r\n",
         result == SCAN_DONE ? "DONE" : result == SCAN_FAULT ? "FAULT" : "STOPPED", scanWhy,
         (millis() - scanStartMs) / 1000.0f);
}

void scanStartItem() {
    float target = scanItemTarget(scanIdx);
    logf("[SCAN] %s -> %.1f\r\n", scanItemName(scanIdx), target);
    if (!turnStart(target, scanItemTol(scanIdx))) {
        char b[60]; snprintf(b, sizeof(b), "%s: compass unreadable", scanItemName(scanIdx));
        scanEnd(SCAN_FAULT, b);
        return;
    }
    scanPhase = SP_TURN;
}

void scanNext() {
    scanIdx++;
    if (scanIdx >= SCAN_N) { scanEnd(SCAN_DONE, "both sides scanned, back on centre"); return; }
    scanStartItem();
}

// Start a scan around 'centre'. false = it could not start (scanResult = SCAN_FAULT).
bool scanStart(float centre) {
    scanCentre  = wrap360(centre);
    scanActive  = true;
    scanResult  = SCAN_NONE;
    scanStartMs = millis();
    float h = readHeadingMedian();
    if (h < 0.0f) { scanEnd(SCAN_FAULT, "compass unreadable at the start"); return false; }
    float err = headingDiff(h, scanCentre);
    logf("[SCAN] start: centre=%.1f heading=%.1f (%+.1f)\r\n", scanCentre, h, err);
    scanIdx = (fabsf(err) > SCAN_ALIGN_DEG) ? -1 : 0;      // too far off: align first
    scanStartItem();
    return scanActive;
}

void scanAbort(const char* why) { if (scanActive) scanEnd(SCAN_STOPPED, why); }

void scanTick() {
    if (!scanActive) return;
    unsigned long now = millis();
    if (scanPhase == SP_TURN) {
        if (turnActive) return;                              // still turning
        if (turnResult == TURN_COMPASSFAIL) {
            char b[60]; snprintf(b, sizeof(b), "%s: compass failed", scanItemName(scanIdx));
            scanEnd(SCAN_FAULT, b);
            return;
        }
        scanPhase = SP_SETTLE;                               // OK or TIMEOUT: check where it is
        scanPhaseEndMs = now + SCAN_SETTLE_MS;
        return;
    }
    if ((long)(now - scanPhaseEndMs) < 0) return;            // settle / dwell not over yet

    if (scanPhase == SP_SETTLE) {
        uint8_t kind   = scanItemKind(scanIdx);
        float   target = scanItemTarget(scanIdx);
        float   h      = readHeadingMedian();
        if (h < 0.0f) {
            if (kind != SK_STEP) {
                char b[60]; snprintf(b, sizeof(b), "%s: compass unreadable", scanItemName(scanIdx));
                scanEnd(SCAN_FAULT, b);
                return;
            }
            logf("[SCAN] %s: check reading failed - carrying on (coarse step)\r\n", scanItemName(scanIdx));
        } else {
            headingDeg = h;
            float err = headingDiff(h, target);
            logf("[SCAN] %-9s target=%.1f heading=%.1f err=%+.1f (turn %s)\r\n", scanItemName(scanIdx),
                 target, h, err, turnResultName(turnResult));
            float okDeg = (kind == SK_EDGE) ? SCAN_EDGE_OK_DEG : (kind == SK_CENTRE) ? SCAN_CENTRE_OK_DEG : 999.0f;
            if (fabsf(err) > okDeg) {
                char b[60]; snprintf(b, sizeof(b), "%s %+.1f deg off (max %.0f)", scanItemName(scanIdx), err, okDeg);
                scanEnd(SCAN_FAULT, b);
                return;
            }
        }
        if (kind == SK_CENTRE) { scanNext(); return; }       // centre: no stop, straight on
        scanPhase = SP_DWELL;                                // R30/R60/R90/L30/L60/L90: stop and look
        scanPhaseEndMs = now + SCAN_DWELL_MS;
        // LATER: tell the Jetson "look now" here
        return;
    }
    if (scanPhase == SP_DWELL) scanNext();
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 22 - GPS-LEARNED COMPASS CORRECTION
//  Why: a compass near motors / battery / steel is wrong by an amount that DEPENDS ON THE
//  DIRECTION (lane 1 north can be fine while lane 2 south is 20-30 deg off). The bot then
//  drives crooked although it "holds" the heading.
//  Fix: while the bot drives straight, the GPS knows the TRUE direction of travel (course over
//  ground = atan2(velE, velN)). The difference "true course - compass" is learned for 8 compass
//  directions (every 45 deg) and added to every reading from then on (interpolated in between).
//  readHeadingDeg() returns the corrected heading, so turns, scans and steering all use it.
//  Learned only when it is safe to: driving straight (< 8 deg steering error), >= 1.5 s into the
//  drive, speed >= HC_MIN_SPEED, GPS speed accuracy good. Kept in RAM (relearns after a reboot,
//  within the first metres of driving).
// ═══════════════════════════════════════════════════════════════════════════
#define HC_LEARN       1          // 1 = learn while driving. On WATER a side current also bends the GPS
                                  //     course -> test on land first; set 0 if turns go wrong on water
#define HC_SECTORS     8          // one correction value per 45 deg of RAW compass heading
#define HC_RATE        0.05f      // how fast it learns (per sample, 5 samples/s while driving)
#define HC_MAX_DEG     60.0f      // never correct more than this
#define HC_MIN_SPEED   0.10f      // m/s: slower than this the GPS course is too noisy
#define HC_OUTLIER_DEG 45.0f      // a sample this far from the current correction is ignored

float    hcCorr[HC_SECTORS] = { 0 };
uint16_t hcN[HC_SECTORS]    = { 0 };
float    headingRawDeg      = NAN;    // last RAW reading (before the correction)

// raw heading -> corrected heading (called by readHeadingDeg for every good reading)
float hcApply(float raw) {
    headingRawDeg = raw;
    float x  = raw / (360.0f / HC_SECTORS);
    int   i0 = ((int)floorf(x)) % HC_SECTORS;
    int   i1 = (i0 + 1) % HC_SECTORS;
    float f  = x - floorf(x);
    return wrap360(raw + hcCorr[i0] * (1.0f - f) + hcCorr[i1] * f);
}

// One sample: at RAW compass heading 'raw' the bot really travelled 'trueHdg'.
void hcLearn(float raw, float trueHdg) {
    float x  = raw / (360.0f / HC_SECTORS);
    int   i0 = ((int)floorf(x)) % HC_SECTORS;
    int   i1 = (i0 + 1) % HC_SECTORS;
    float f  = x - floorf(x);
    float now    = hcCorr[i0] * (1.0f - f) + hcCorr[i1] * f;
    float target = headingDiff(raw, trueHdg);                   // what the correction should be here
    if (fabsf(target - now) > HC_OUTLIER_DEG) return;           // a bump / skid / bad GPS sample
    hcCorr[i0] += HC_RATE * (1.0f - f) * (target - hcCorr[i0]);
    hcCorr[i1] += HC_RATE * f          * (target - hcCorr[i1]);
    int both[2] = { i0, i1 };
    for (int j = 0; j < 2; j++) {
        int k = both[j];
        if (hcCorr[k] >  HC_MAX_DEG) hcCorr[k] =  HC_MAX_DEG;
        if (hcCorr[k] < -HC_MAX_DEG) hcCorr[k] = -HC_MAX_DEG;
        if (hcN[k] < 60000) hcN[k]++;
    }
}

void hcPrint() {
    logf("[HC] compass correction (raw heading: deg, samples): N %+.0f(%u) NE %+.0f(%u) E %+.0f(%u) SE %+.0f(%u) "
         "S %+.0f(%u) SW %+.0f(%u) W %+.0f(%u) NW %+.0f(%u)\r\n",
         hcCorr[0], hcN[0], hcCorr[1], hcN[1], hcCorr[2], hcN[2], hcCorr[3], hcN[3],
         hcCorr[4], hcN[4], hcCorr[5], hcN[5], hcCorr[6], hcN[6], hcCorr[7], hcN[7]);
}
// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 20 - GPS POSITION + DRIVE ALONG A LINE (outdoors)
//  Every drive is "along a line": from point A in direction 'bearing', until the bot is
//  'target' metres along that line. Stage 10b: the runner (BLOCK 21) always makes the line
//  "from where the bot REALLY is (averaged GPS) straight AT the next point", so every
//  scan point / lane end / lane start is driven to as its own GPS waypoint.
//
//  Where along the line is the bot?
//    * At the start of a drive: the AVERAGED GPS position while it stood still (during the
//      ~12 s scan it collects ~100 fixes) -> projected onto the line. Absolute, so errors do
//      not add up from step to step.
//    * While driving: + GPS Doppler velocity along the line, integrated (smooth, cm-level
//      over a short step - lane2's GCMOVE method). Stop when along >= target - coast.
//    * After the stop: 1.5 s settle, the coast is measured and learned (lane2 GMOVE).
//  Steering (lane2 CMOVE): PI on the compass heading. Wanted heading = line bearing + a
//  cross-track correction that pulls the bot back onto the line (look-ahead 3 m, max 20 deg).
//  More than 20 deg off -> stop, turn back in place, drive on.
//  Safety: bad compass reading -> motors stop until a good one. GPS bad for 1.5 s -> stop and
//  wait for it (max 30 s). Each drive has a time limit.
// ═══════════════════════════════════════════════════════════════════════════
#define SPEED_MOVE           240      // lane2 SPEED_MOVE
#define MOVE_EXPECT_MPS      0.14f    // lane2 MOVE_M_PER_SEC: only for the time limit / short GPS gaps
#define MOVE_STEER_POLL_MS   200UL    // lane2 CMOVE_STEER_POLL_MS
#define MOVE_KP              5.0f     // lane2 CMOVE_STEER_KP:  deg error -> PWM difference
#define MOVE_KI              2.5f     // lane2 CMOVE_STEER_KI
#define MOVE_I_MAX           50.0f    // lane2 CMOVE_STEER_I_MAX (PWM)
#define MOVE_MAX_CORR        80.0f    // lane2 CMOVE_STEER_MAX_CORR (PWM)
#define MOVE_MIN_PWM         60
#define MOVE_PRETURN_DEG     10.0f    // before driving: more than this off -> turn in place first
#define MOVE_REALIGN_DEG     20.0f    // while driving: more than this off -> stop, turn back
#define MOVE_JUMP_DEG        25.0f    // Stage 10b: one reading this far from the last good one = a glitch
                                      //   (unless 3 in a row agree). Was 15: hard steering could turn the
                                      //   bot that much between 2 readings -> every reading "jumped" -> "compass failed"
#define XTE_LOOKAHEAD_M      3.0f     // cross-track: steer to rejoin the line 3 m ahead
#define XTE_DEADBAND_M       0.25f    // smaller cross-track errors are GPS noise: ignored
#define XTE_MAX_CORR_DEG     20.0f
#define LANE_TRIM_K          10.0f    // heading trim: deg per m of sideways offset seen at each stop (0 = off)
#define LANE_TRIM_MAX_DEG    20.0f    // the trim never gets bigger than this
#define MOVE_SETTLE_MS       1500UL   // after the stop: keep measuring (coast)
#define MOVE_COAST_INIT_S    0.45f    // lane2 GMOVE_COAST_INIT_S (learned after each step)
#define MOVE_COAST_MAX_S     1.50f
#define MOVE_GPS_GAP_MS      1500UL   // lane2 GMOVE_MAX_GAP_MS
#define MOVE_GPS_WAIT_MS     30000UL
#define MOVE_MIN_M           0.10f    // less than this to go: nothing to drive
#define POS_AVG_MIN          5        // fixes needed before the averaged position is used

// --- averaged position: every good fix while no drive is running (a running mean, ~20 s window)
double   pavLat = 0, pavLon = 0;
uint16_t pavN = 0;
uint32_t pavLastPvt = 0;

// --- drive state
#define MV_TURN     0                 // turning in place to face the line first
#define MV_DRIVE    1                 // driving + steering
#define MV_ALIGN    2                 // drifted > 20 deg: turning back in place
#define MV_GPSWAIT  3                 // GPS bad: motors off, waiting
#define MV_SETTLE   4                 // stopped, measuring the coast

#define MOVE_NONE     0
#define MOVE_OK       1
#define MOVE_FAULT    2
#define MOVE_STOPPED  3

bool          moveActive = false;
uint8_t       movePhase = MV_DRIVE, moveResult = MOVE_NONE;
char          moveWhy[60] = "";
double        mvALat = 0, mvALon = 0;        // the line: start point ...
float         mvBearing = 0;                 // ... and direction
float         mvTarget = 0;                  // stop when this far along the line (m)
float         mvAlong = 0;                   // where we are along the line now (m)
float         mvXte = 0;                     // cross-track, filtered (m, + = right of the line)
float         mvAlongAtStop = 0, mvSpeedAtStop = 0, mvInteg = 0, mvLastGoodH = 0;
bool          mvPaused = false;
uint8_t       mvFails = 0;
float         mvJumpH = 0;                   // a reading that "jumped": how many in a row agree on it
uint8_t       mvJumpN = 0;
unsigned long mvDriveStartMs = 0;            // when the current straight drive began
unsigned long mvStartMs = 0, mvLastTickMs = 0, mvLastSteerMs = 0, mvPhaseEndMs = 0;
unsigned long mvDeadlineMs = 0, mvGpsBadMs = 0, mvLastLogMs = 0;
float         moveCoastS = MOVE_COAST_INIT_S;
int8_t        mvDir = 1;                     // Stage 11: +1 forward, -1 backward

bool moveSteering() { return moveActive && movePhase == MV_DRIVE; }

void posAvgTick() {
    if (moveActive) { pavN = 0; return; }                    // moving: start a new average after
    if (gpsPvtCount == pavLastPvt) return;                   // no new fix
    pavLastPvt = gpsPvtCount;
    if (!gpsGood(millis())) return;
    double la = gpsFix.lat * 1e-7, lo = gpsFix.lon * 1e-7;
    if (pavN < 200) pavN++;                                  // mean of the first 200, then a slow EMA
    pavLat += (la - pavLat) / pavN;
    pavLon += (lo - pavLon) / pavN;
}

// Best position now: the average if the bot has stood long enough, else the latest good fix.
bool posNow(double* lat, double* lon) {
    if (pavN >= POS_AVG_MIN) { *lat = pavLat; *lon = pavLon; return true; }
    if (gpsGood(millis()))   { *lat = gpsFix.lat * 1e-7; *lon = gpsFix.lon * 1e-7; return true; }
    return false;
}

// Position (lat, lon) seen from the line (A, bearing): metres along it, metres to the right of it.
void lineProject(double aLat, double aLon, float brg, double lat, double lon, float* along, float* cross) {
    float e, n;
    geoEN(aLat, aLon, lat, lon, &e, &n);
    float b = brg * (float)M_PI / 180.0f;
    *along = e * sinf(b) + n * cosf(b);
    *cross = e * cosf(b) - n * sinf(b);
}

// Heading correction that steers back onto the line (bot right of it -> steer left).
float xteCorrDeg(float xte) {
    if (fabsf(xte) < XTE_DEADBAND_M) return 0.0f;
    float c = atan2f(-xte, XTE_LOOKAHEAD_M) * 180.0f / (float)M_PI;
    if (c >  XTE_MAX_CORR_DEG) c =  XTE_MAX_CORR_DEG;
    if (c < -XTE_MAX_CORR_DEG) c = -XTE_MAX_CORR_DEG;
    return c;
}

float mvTrim       = 0.0f;              // heading trim for this drive (set by the runner, BLOCK 21)
float moveTrimNext = 0.0f;              // the runner puts the trim here just before moveStart()
// Reversing: turning the nose right moves the bot LEFT, so the cross-track pull flips sign.
float moveWantedHeading() { return wrap360(mvBearing + mvDir * xteCorrDeg(mvXte) + mvTrim); }
void moveFinish(uint8_t result, const char* why) {
    turnStop();
    motorsStop();
    moveActive = false;
    moveResult = result;
    strncpy(moveWhy, why, sizeof(moveWhy) - 1);
    moveWhy[sizeof(moveWhy) - 1] = '\0';
    logf("[MOVE] end %s: %s  along=%.2f/%.2f m  xte=%+.2f m  (%.1f s)\r\n",
         result == MOVE_OK ? "OK" : result == MOVE_FAULT ? "FAULT" : "STOPPED", moveWhy,
         mvAlong, mvTarget, mvXte, (millis() - mvStartMs) / 1000.0f);
    hcPrint();
}

void moveStop() { if (moveActive) moveFinish(MOVE_STOPPED, "stopped"); }

void moveDriveForward() {
    if (!isnan(headingDeg)) mvLastGoodH = headingDeg;   // a turn may just have changed the heading a lot
    mvInteg = 0.0f;
    mvLastSteerMs = 0;
    mvPaused = false;
    mvJumpN = 0;
    mvDriveStartMs = millis();
    movePhase = MV_DRIVE;
    leftMotor(SPEED_MOVE, mvDir > 0);
    rightMotor(SPEED_MOVE, mvDir > 0);
}

// Drive along the line (aLat, aLon, brg) until 'target' m along it. false = could not start.
bool moveStart(double aLat, double aLon, float brg, float target) {
    return moveStartDir(aLat, aLon, brg, target, 1);
}

// Same, dir +1 = forward (stop when along >= target), -1 = backward (stop when along <= target).
bool moveStartDir(double aLat, double aLon, float brg, float target, int8_t dir) {
    unsigned long now = millis();
    mvDir = (dir < 0) ? -1 : 1;
    mvALat = aLat; mvALon = aLon; mvBearing = wrap360(brg); mvTarget = target;
    mvTrim = moveTrimNext;                      // lane drives get the trim, every other drive gets 0
    moveTrimNext = 0.0f;
    moveResult = MOVE_NONE;
    moveActive = true;
    mvStartMs = mvLastTickMs = mvLastLogMs = now;
    mvGpsBadMs = 0; mvFails = 0;
    double la, lo;
    if (!posNow(&la, &lo)) { moveFinish(MOVE_FAULT, "no GPS position"); return false; }
    lineProject(mvALat, mvALon, mvBearing, la, lo, &mvAlong, &mvXte);
    float togo = (mvTarget - mvAlong) * mvDir;
    logf("[MOVE] start %s: line brg %.1f, at %.2f m (xte %+.2f m, avg of %u fixes), target %.2f m -> %.2f m to go\r\n",
         mvDir > 0 ? "FORWARD" : "BACKWARD", mvBearing, mvAlong, mvXte, (unsigned)pavN, mvTarget, togo);
    if (togo < MOVE_MIN_M) { moveFinish(MOVE_OK, "already there"); return true; }
    mvDeadlineMs = now + (unsigned long)((togo / MOVE_EXPECT_MPS) * 3000.0f) + 10000UL;
    float h = readHeadingMedian();
    if (h < 0.0f) { moveFinish(MOVE_FAULT, "compass unreadable"); return false; }
    headingDeg = h;
    float want = moveWantedHeading();
    if (fabsf(headingDiff(h, want)) > MOVE_PRETURN_DEG) {    // face the line first
        if (!turnStart(want, SCAN_EDGE_TOL_DEG)) { moveFinish(MOVE_FAULT, "compass unreadable"); return false; }
        movePhase = MV_TURN;
    } else {
        moveDriveForward();
    }
    return true;
}

void moveTick() {
    if (!moveActive) return;
    unsigned long now = millis();
    float dt = (now - mvLastTickMs) / 1000.0f;
    mvLastTickMs = now;
    bool good = gpsGood(now);
    float b = mvBearing * (float)M_PI / 180.0f;
    float vAlong = good ? (gpsFix.velN * cosf(b) + gpsFix.velE * sinf(b)) / 1000.0f : 0.0f;   // m/s

    // where along the line: integrate the velocity (also while turning back / settling)
    if (movePhase == MV_DRIVE || movePhase == MV_ALIGN || movePhase == MV_SETTLE) {
        if (good) mvAlong += vAlong * dt;
        else if (movePhase == MV_DRIVE && !mvPaused) mvAlong += mvDir * MOVE_EXPECT_MPS * dt;   // bridge a short gap    
        }
    if (movePhase != MV_SETTLE && (long)(now - mvDeadlineMs) > 0) { moveFinish(MOVE_FAULT, "time limit"); return; }

    switch (movePhase) {
    case MV_TURN:
    case MV_ALIGN:
        if (turnActive) return;
        if (turnResult == TURN_COMPASSFAIL) { moveFinish(MOVE_FAULT, "compass failed in turn"); return; }
        moveDriveForward();
        return;

    case MV_GPSWAIT:
        if (good) {                                              // GPS back: where are we now?
            float a, c;
            lineProject(mvALat, mvALon, mvBearing, gpsFix.lat * 1e-7, gpsFix.lon * 1e-7, &a, &c);
            logf("[MOVE] GPS back after %.1f s: along %.2f -> %.2f m\r\n", (now - mvPhaseEndMs) / 1000.0f, mvAlong, a);
            mvAlong = a; mvXte = c;
            moveDriveForward();
        } else if (now - mvPhaseEndMs > MOVE_GPS_WAIT_MS) {
            moveFinish(MOVE_FAULT, "GPS lost");
        }
        return;

    case MV_SETTLE:
        if ((long)(now - mvPhaseEndMs) < 0) return;
        {
            float coast = (mvAlong - mvAlongAtStop) * mvDir;
            if (good && mvSpeedAtStop > 0.05f) {                 // learn the coast time (lane2 GMOVE)
                float cs = coast / mvSpeedAtStop;
                if (cs < 0.0f) cs = 0.0f;
                if (cs > MOVE_COAST_MAX_S) cs = MOVE_COAST_MAX_S;
                moveCoastS = 0.7f * moveCoastS + 0.3f * cs;
            }
            logf("[MOVE] coast %.2f m at %.2f m/s -> coast time now %.2f s\r\n", coast, mvSpeedAtStop, moveCoastS);
        }
        moveFinish(MOVE_OK, "arrived");
        return;

    case MV_DRIVE:
        break;
    }

    // ---- MV_DRIVE ----
    if (!good) {                                                 // GPS gap
        mvGpsBadMs += (unsigned long)(dt * 1000.0f);
        if (mvGpsBadMs > MOVE_GPS_GAP_MS) {
            motorsStop();
            movePhase = MV_GPSWAIT;
            mvPhaseEndMs = now;
            logf("[MOVE] GPS not usable (fix=%u sv=%u sAcc=%.2f, age %lu ms) - stopped, waiting for it\r\n",
                 gpsFix.fixType, gpsFix.numSV, gpsFix.sAcc / 1000.0f, gpsFix.rxMs ? now - gpsFix.rxMs : 0UL);
            return;
        }
    } else {
        mvGpsBadMs = 0;
    }

    // arrived? (stop early by the coast distance)
    float speed = good ? vAlong * mvDir : MOVE_EXPECT_MPS;      // speed in the driving direction
    float lead  = moveCoastS * (speed > 0.0f ? speed : 0.0f);
    if ((mvAlong - mvTarget) * mvDir >= -lead) {
        motorsStop();
        mvAlongAtStop = mvAlong;
        mvSpeedAtStop = speed;
        movePhase = MV_SETTLE;
        mvPhaseEndMs = now + MOVE_SETTLE_MS;
        logf("[MOVE] stop at %.2f m (target %.2f, coast lead %.2f m)\r\n", mvAlong, mvTarget, lead);
        return;
    }

    // steering, every 200 ms
    if (mvLastSteerMs && now - mvLastSteerMs < MOVE_STEER_POLL_MS) return;
    float dtS = mvLastSteerMs ? (now - mvLastSteerMs) / 1000.0f : 0.0f;
    if (dtS > 0.5f) dtS = 0.5f;
    mvLastSteerMs = now;
    if (good) {                                                  // cross-track from GPS, smoothed
        float a, c;
        lineProject(mvALat, mvALon, mvBearing, gpsFix.lat * 1e-7, gpsFix.lon * 1e-7, &a, &c);
        mvXte = 0.7f * mvXte + 0.3f * c;
    }
    float want = moveWantedHeading();
    float h = readHeadingDeg();
    if (h >= 0.0f && fabsf(headingDiff(mvLastGoodH, h)) > MOVE_JUMP_DEG) {
        // a jump: a glitch - unless 3 readings in a row agree on the new value (then it is real)
        mvJumpN = (mvJumpN > 0 && fabsf(headingDiff(mvJumpH, h)) <= 5.0f) ? (uint8_t)(mvJumpN + 1) : 1;
        mvJumpH = h;
        if (mvJumpN >= 3) {
            logf("[MOVE] 3 readings agree on %.1f (was %.1f) - accepted\r\n", h, mvLastGoodH);
            mvJumpN = 0;
        } else {
            logf("[MOVE] reading %.1f jumped from %.1f - ignored\r\n", h, mvLastGoodH);
            h = -1.0f;
        }
    } else if (h >= 0.0f) {
        mvJumpN = 0;
    }
    if (h < 0.0f) {                                              // never drive blind
        mvFails++;
        if (!mvPaused) { motorsStop(); mvPaused = true; logf("[MOVE] bad compass reading - motors stopped\r\n"); }
        if (mvFails >= TURN_FAIL_LIMIT) moveFinish(MOVE_FAULT, "compass failed");
        return;
    }
    mvFails = 0;
    mvLastGoodH = h;
    headingDeg = h;
    float err = headingDiff(h, want);
    if (fabsf(err) > MOVE_REALIGN_DEG) {                         // too far off: turn back in place
        motorsStop();
        logf("[MOVE] %+.1f deg off - turning back to %.1f\r\n", err, want);
        if (!turnStart(want, SCAN_EDGE_TOL_DEG)) { moveFinish(MOVE_FAULT, "compass unreadable"); return; }
        movePhase = MV_ALIGN;
        return;
    }
    if (mvPaused) { mvPaused = false; mvInteg = 0.0f; dtS = 0.0f; mvDriveStartMs = now; }
    // learn the compass error from the GPS course (BLOCK 22) - only while driving straight
    float cog = NAN;
    if (mvDir > 0 && good && now - mvDriveStartMs > 1500UL && fabsf(err) < 8.0f) {   // forward only
        float spd = sqrtf((float)gpsFix.velN * gpsFix.velN + (float)gpsFix.velE * gpsFix.velE) / 1000.0f;
        if (HC_LEARN && spd >= HC_MIN_SPEED && gpsFix.sAcc / 1000.0f < 0.6f * spd) {
            cog = wrap360(atan2f((float)gpsFix.velE, (float)gpsFix.velN) * 180.0f / (float)M_PI);
            hcLearn(headingRawDeg, cog);
        }
    }
    mvInteg += err * dtS;                                        // PI steering (lane2 CMOVE)
    float iLim = MOVE_I_MAX / MOVE_KI;
    if (mvInteg >  iLim) mvInteg =  iLim;
    if (mvInteg < -iLim) mvInteg = -iLim;
    float corr = err * MOVE_KP + mvInteg * MOVE_KI;
    if (corr >  MOVE_MAX_CORR) corr =  MOVE_MAX_CORR;
    if (corr < -MOVE_MAX_CORR) corr = -MOVE_MAX_CORR;
    int l = (int)(SPEED_MOVE + corr * mvDir);                    // err > 0 = turn right: forward -> left faster,
    int r = (int)(SPEED_MOVE - corr * mvDir);                    //   reversing -> right faster
    if (l > 255) { r -= l - 255; l = 255; }
    if (r > 255) { l -= r - 255; r = 255; }
    l = constrain(l, MOVE_MIN_PWM, 255);
    r = constrain(r, MOVE_MIN_PWM, 255);
    leftMotor((uint8_t)l, mvDir > 0);
    rightMotor((uint8_t)r, mvDir > 0);
    if (now - mvLastLogMs >= 1000UL) {
        mvLastLogMs = now;
        logf("[MOVE] %.2f/%.2f m  v=%.2f  xte=%+.2f  hdg=%.1f (raw %.1f) want=%.1f err=%+.1f gps-course=%.1f  L=%d R=%d\r\n",
             mvAlong, mvTarget, speed, mvXte, h, headingRawDeg, want, err, isnan(cog) ? -1.0f : cog, l, r);
    }
}
// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 21 - SURVEY RUNNER: drives the uploaded lanes, scans at the ESP's scan points
//  For every lane i (scan points k = 0 .. n-1 from BLOCK 15, k = n is the lane END):
//    1. GO to the lane START: aim straight at it from where the bot really is (GPS), drive.
//       Stand 2 s (averaged position), check: more than 0.25 m short / 0.4 m past / 0.5 m to
//       the side -> another leg (max 3). (So lane 3's start can't count as "reached" from lane 2.)
//    2. SCAN at point 0 (centre = lane bearing; the scan aligns the bot to the lane first).
//    3. STEP to the next scan point ALONG THE LANE LINE (lane start -> lane end): the bot steers
//       back onto that line all the way (cross-track), and stops at the point's distance along
//       the lane. Stand 2 s, check: more than 0.35 m short -> another step. SCAN ... up to the
//       lane END (no scan there). Not "aim straight at the point": with GPS noise of 0.3-0.5 m,
//       aiming at a point only 1 m away makes 15-25 deg zig-zags (Stage 10b, worse).
//    4. next lane: back to 1 (the "shift" is just the drive to the next lane start).
//  Last lane end -> "Survey done", Hold.
//  Pause / resume: Hold, Disarm, link loss, a fault -> it stops and remembers lane + point.
//  Auto again -> it drives back to THAT point and carries on. A new upload starts over.
// ═══════════════════════════════════════════════════════════════════════════
#define START_SHORT_M     0.25f     // lane START reached: not more than this short of it,
#define START_PAST_M      0.40f     //   not more than this past it,
#define START_SIDE_M      0.50f     //   not more than this to the side (all measured along the lane)
#define STEP_SHORT_M      0.35f     // a point ALONG the lane: more than this short -> step again
#define GOTO_MAX_LEGS     3
#define GOTO_CARRYON_M    1.0f      // after GOTO_MAX_LEGS legs: this close -> carry on anyway
#define GOTO_MAX_LEGS_FAR 8         // further away: keep repositioning while it gets closer, max legs
#define GOTO_PROGRESS_M   0.30f     //   "getting closer" = each leg at least this much closer
#define GOTO_MAX_M        200.0f    // refuse to drive further than this to a start point
#define RUN_POS_WAIT_MS   2000UL    // after a GO: stand this long (position average), then check

#define RS_GOTO        0            // driving to the next target point
#define RS_GOTO_CHECK  1            // standing 2 s (position average), then go / check: there?
#define RS_SCAN        2            // scan dance at a scan point

#define RUN_NONE   0
#define RUN_DONE   1
#define RUN_FAULT  2

bool          runActive  = false;       // running now
bool          runStarted = false;       // a survey is under way (paused or running) -> Auto resumes
uint8_t       runStage   = RS_GOTO;
uint8_t       runResult  = RUN_NONE;
uint16_t      runLane = 0, runK = 0;    // where we are / are going: lane, point (k = n = lane end)
uint8_t       runLegs = 0;
float         runLastD = 0;             // distance to the point before the last leg (progress check)
unsigned long runPhaseEndMs = 0;
char          runWhy[60] = "";

uint16_t runN(uint16_t lane)                 { return laneScanCount(laneLength(lane)); }
float    runAlong(uint16_t lane, uint16_t k) { uint16_t n = runN(lane); return k >= n ? laneLength(lane) : laneLength(lane) * k / n; }

void runPoint(uint16_t lane, uint16_t k, double* lat, double* lon) {
    if (k >= runN(lane)) { *lat = wps[2*lane + 1].lat; *lon = wps[2*lane + 1].lon; }   // lane end
    else laneScanPoint(lane, k, lat, lon);
}

void runEnd(uint8_t result, const char* why) {
    runActive = false;
    stopAll(why);                                   // motors off, scan / drive stopped
    runResult = result;
    if (result == RUN_DONE) runStarted = false;     // next Auto starts a new survey
    strncpy(runWhy, why, sizeof(runWhy) - 1);
    runWhy[sizeof(runWhy) - 1] = '\0';
    logf("[RUN] %s: %s\r\n", result == RUN_DONE ? "DONE" : "FAULT", runWhy);
    jetsonSend("SURVEY OFF");                       // Stage 11: Jetson stops looking
}

void runPause(const char* why) {
    if (!runActive) return;
    runActive = false;
    logf("[RUN] paused at lane %u point %u: %s\r\n", (unsigned)(runLane + 1), (unsigned)(runK + 1), why);
    if (!collectBusy()) jetsonSend("SURVEY OFF");   // Stage 11 (paused for waste: Jetson gets "HOLD")
}

float laneTrim[2] = {0.0f, 0.0f};          // [0] lanes 1,3,5..  [1] lanes 2,4,6.. (opposite directions)

void runReset() {                                   // new mission: forget the old progress
    stopAll("new mission");
    runStarted = false;
    runLane = 0; runK = 0;
    laneTrim[0] = laneTrim[1] = 0.0f;
}

void runArrived();

// Drive to point (runLane, runK) and check it.
//  k = 0 (lane start): straight at it from where the bot is.
//  k >= 1 (scan points, lane end): along the lane line, stop at the point's distance.
void runGoto() {
    double tLat, tLon, la, lo;
    runPoint(runLane, runK, &tLat, &tLon);
    if (!posNow(&la, &lo)) { runEnd(RUN_FAULT, "no GPS position"); return; }
    bool  onLane = runK > 0;
    float d = geoDist(la, lo, tLat, tLon);
    float e, n;
    geoEN(tLat, tLon, la, lo, &e, &n);                         // bot position relative to the point
    float lb    = laneBearing(runLane) * (float)M_PI / 180.0f;
    float along = e * sinf(lb) + n * cosf(lb);                 // + = past the point, - = short of it
    float side  = e * cosf(lb) - n * sinf(lb);                 // + = right of the lane line
    logf("[RUN] lane %u point %u: %.2f m away (%s %.2f m, %.2f m %s) - leg %u\r\n",
         (unsigned)(runLane + 1), (unsigned)(runK + 1), d, along < 0 ? "short" : "past", fabsf(along),
         fabsf(side), side < 0 ? "left" : "right", (unsigned)(runLegs + 1));
    if (onLane && runLegs > 0) {               // just drove along the lane: learn from where it stopped
        float &tr = laneTrim[runLane & 1];
        tr -= LANE_TRIM_K * side;               // right of the line -> trim to the left
        tr = constrain(tr, -LANE_TRIM_MAX_DEG, LANE_TRIM_MAX_DEG);
        logf("[RUN] lane trim now %+.1f deg\r\n", tr);
    }
    bool there = onLane ? (along >= -STEP_SHORT_M)             // along the lane: past is fine (never drive back)
                        : (along >= -START_SHORT_M && along <= START_PAST_M && fabsf(side) <= START_SIDE_M);
    if (there) { runArrived(); return; }
    if (runLegs >= GOTO_MAX_LEGS) {
        if (d <= GOTO_CARRYON_M) {                            // close enough: carry on
            logf("[RUN] still %.2f m off after %u legs - carrying on\r\n", d, (unsigned)runLegs);
            runArrived();
            return;
        }
        if (runLegs >= GOTO_MAX_LEGS_FAR || runLastD - d < GOTO_PROGRESS_M) {   // stuck / not closer
            char b[60];
            snprintf(b, sizeof(b), "lane %u point %u not reached (%.1f m)", (unsigned)(runLane + 1), (unsigned)(runK + 1), d);
            runEnd(RUN_FAULT, b);
            return;
        }
        logf("[RUN] %.2f m off after %u legs, %.2f m closer than before - repositioning\r\n",
             d, (unsigned)runLegs, runLastD - d);
    }
    if (d > GOTO_MAX_M) { char b[60]; snprintf(b, sizeof(b), "start point %.0f m away - too far", d); runEnd(RUN_FAULT, b); return; }
    runLegs++;
    runLastD = d;
    bool ok;
    if (onLane) moveTrimNext = laneTrim[runLane & 1];
    if (onLane) ok = moveStart(wps[2*runLane].lat, wps[2*runLane].lon, laneBearing(runLane), runAlong(runLane, runK));
    else        ok = moveStart(la, lo, geoBearing(la, lo, tLat, tLon), d);
    if (!ok) { runEnd(RUN_FAULT, moveWhy); return; }
    runStage = RS_GOTO;
}

// At point (runLane, runK): scan it, or (lane end) go on to the next lane.
void runArrived() {
    uint16_t n = runN(runLane);
    if (runK < n) {
        logf("[RUN] lane %u point %u/%u: scanning\r\n", (unsigned)(runLane + 1), (unsigned)(runK + 1), (unsigned)n);
        scanResult = SCAN_NONE;
        if (!scanStart(laneBearing(runLane))) { runEnd(RUN_FAULT, scanWhy); return; }
        runStage = RS_SCAN;
        return;
    }
    logf("[RUN] lane %u end reached\r\n", (unsigned)(runLane + 1));
    runLane++;
    runK = 0;
    runLegs = 0;
    if (runLane >= nLanes) { runEnd(RUN_DONE, "all lanes done"); return; }
    say(MAV_SEVERITY_INFO, "Lane %u/%u", (unsigned)(runLane + 1), (unsigned)nLanes);
    runStage = RS_GOTO_CHECK;                       // stand 2 s (position average), then go
    runPhaseEndMs = millis() + RUN_POS_WAIT_MS;
}

// Start a new survey, or resume the paused one.
void runStartOrResume() {
    if (!runStarted) { runLane = 0; runK = 0; }
    runActive  = true;
    runStarted = true;
    runResult  = RUN_NONE;
    runLegs    = 0;
    scanResult = SCAN_NONE;
    say(MAV_SEVERITY_INFO, "Survey: lane %u/%u point %u", (unsigned)(runLane + 1), (unsigned)nLanes, (unsigned)(runK + 1));
    jetsonSend("SURVEY ON");                        // Stage 11: Jetson starts looking for waste
    runGoto();                                      // (back) to the point it was going to
}

void runTick() {
    if (!runActive) return;
    unsigned long now = millis();
    switch (runStage) {
    case RS_GOTO:
        if (moveActive) return;
        if (moveResult != MOVE_OK) { runEnd(RUN_FAULT, moveWhy); return; }
        runStage = RS_GOTO_CHECK;                   // stand still, let the position average build up
        runPhaseEndMs = now + RUN_POS_WAIT_MS;
        return;

    case RS_GOTO_CHECK:
        if ((long)(now - runPhaseEndMs) < 0) return;
        runGoto();                                  // close enough -> arrived, else another leg
        return;

    case RS_SCAN:
        if (scanActive) return;
        if (scanResult == SCAN_FAULT) { runEnd(RUN_FAULT, scanWhy); return; }
        scanResult = SCAN_NONE;
        runK++;                                     // next scan point, or k = n: the lane end
        runLegs = 0;
        logf("[RUN] lane %u: next = %s (%.2f m along the lane)\r\n", (unsigned)(runLane + 1),
             runK >= runN(runLane) ? "the lane END" : "the next scan point", runAlong(runLane, runK));
        runGoto();                                  // drive straight AT that GPS point, then check it
        return;
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 19 - AUTO MODE (Stage 10: runs the uploaded survey)
//  QGC: upload the Survey, Arm, mode Auto -> the survey runs (BLOCK 21).
//  Needs: lanes uploaded, compass, GPS good (3D fix, >= 10 satellites).
//  Stops (and remembers where) on: Disarm, any other mode, QGC link lost (GCS_LOST_MS),
//  motor failsafe, or a fault. Auto again -> resumes. Done -> "Survey done", Hold.
// ═══════════════════════════════════════════════════════════════════════════
#define GCS_LOST_MS   5000UL

// Stop everything that moves. Safe to call any time (does nothing if nothing runs).
void stopAll(const char* why) {
    bool was = runActive || scanActive || moveActive || turnActive;
    runPause(why);
    scanAbort(why);
    moveStop();
    turnStop();
    motorsStop();
    if (was) logf("[STOP] %s - motors off\r\n", why);
}

void autoTick() {
    unsigned long now = millis();

    // 1. the failsafe task cut the motors (loop() was silent too long)
    if (fsTripped) {
        bool was = runActive || scanActive || moveActive || turnActive;
        if (collectBusy()) collectAbort("motor failsafe");
        stopAll("motor failsafe");
        fsTripped = false;                                   // motor writes allowed again
        if (was) {
            say(MAV_SEVERITY_CRITICAL, "Motor failsafe: loop stalled");
            if (currentMode == MODE_AUTO) setMode(MODE_HOLD);
        } else {
            logf("[Motor] failsafe: loop() was slow (nothing was moving)\r\n");
        }
    }

    // 2. QGC link lost while running (or while the Jetson is collecting)
    if ((runActive || collectBusy()) && lastGcsHbMs && now - lastGcsHbMs > GCS_LOST_MS) {
        if (collectBusy()) collectAbort("QGC link lost");
        stopAll("QGC link lost");
        say(MAV_SEVERITY_CRITICAL, "QGC link lost - stopped");
        setMode(MODE_HOLD);
        return;
    }

    // 3. the survey ended: report, back to Hold
    if (runResult != RUN_NONE) {
        if (runResult == RUN_DONE) say(MAV_SEVERITY_INFO, "Survey done");
        else                       say(MAV_SEVERITY_CRITICAL, "SURVEY FAULT: %s", runWhy);
        runResult = RUN_NONE;
        setMode(MODE_HOLD);
        return;
    }

    // 4. Armed + Auto and not running: start / resume the survey
    if (armed && currentMode == MODE_AUTO && !runActive) {
        const char* no = nullptr;
        if (nLanes == 0)               no = "No survey uploaded";
        else if (!compassReady)        no = "No compass";
        else if (!gpsGood(now))        no = "GPS not good (need 3D fix, 10 sats)";
        else if (jetsonRequired() && !jetsonAlive(now)) no = "Jetson not connected";
        if (no) {
            say(MAV_SEVERITY_WARNING, "%s - cannot start", no);
            setMode(MODE_HOLD);
            return;
        }
        runStartOrResume();
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 23 - JETSON LINK + WASTE COLLECTION (Stage 11)
//  The Jetson is on UART0 (= "Serial", the port this log goes to), 115200, moved from USB to
//  GPIO13 (RX) / GPIO23 (TX) wired to the Jetson's 40-pin header (JETSON_UART 1).
//  ESP -> Jetson: lines starting with "J:" (every other line is log - the Jetson saves it)
//    J:SURVEY ON / J:SURVEY OFF   survey running -> look for waste / stopped -> don't
//    J:HOLD hdg=..                CMD:DETECTED accepted: survey paused, mode Hold, Jetson in control
//    J:NO <why>                   a command was refused
//    J:DONE TURN OK hdg=..        a Jetson command finished: OK / FAIL / TIMEOUT / STOPPED
//    J:DONE FWD OK at=0.97 ..     at = metres along the approach line (0 = where FWD started)
//    J:DONE BACK OK at=0.03 ..
//    J:RESUME                     collection over: turned back, mode Auto, the survey resumes
//    J:ABORT <why>                collection cancelled (QGC mode change, disarm, link lost ...)
//    J:PONG survey=1 collect=0    answer to CMD:PING (the Jetson pings every second)
//  Jetson -> ESP:
//    CMD:PING
//    CMD:DETECTED     waste in range while the survey runs -> ESP stops everything, Hold, J:HOLD
//    CMD:TURN <deg>   compass turn, relative, + = right                    (only while collecting)
//    CMD:FWD <m>      GPS drive forward <m> metres along the current heading
//    CMD:BACK         GPS drive BACKWARDS along the same line to where the last FWD started
//    CMD:STOP         stop the running TURN / FWD / BACK
//    CMD:DONE         collection finished -> turn back to the heading it had when it stopped,
//                     mode Auto -> the survey resumes where it was paused
//    CMD:ABORT        give up -> stay in Hold
//  Safety: Jetson silent 5 s while collecting, one stop longer than 5 min, any mode change in
//  QGC, disarm, QGC link lost -> collection stops, motors off, Hold.
// ═══════════════════════════════════════════════════════════════════════════
#define JETSON_LINK       2          // 2 = WiFi, 1 = UART wires, 0 = USB cable
#define JET_AP_SSID       "WaterBot" // WiFi network the ESP makes (JETSON_LINK 2)
#define JET_AP_PASS       "jetson123"//   at least 8 characters, or the network does not start
#define JET_TCP_PORT      4210       // J: / CMD: lines
#define JET_LOG_PORT      4211       // ESP log (jetson_collector.py saves it; esp_log.py shows it)
#define JET_WIFI_POWER    WIFI_POWER_15dBm   // ESP and Jetson apart: stronger signal                                    
#define REQUIRE_JETSON    1          // 1: Auto is refused while the Jetson is not connected
                                     // 0: the survey also runs without it (lane tests)
#define JETSON_LOST_MS    5000UL     // no line from the Jetson for this long = gone
#define COLLECT_MAX_MS    300000UL   // one collection stop may take at most 5 min
#define COLLECT_MAX_FWD_M 3.0f       // refuse FWD further than this

#define CC_NONE  0                   // what the ESP is doing for the Jetson right now
#define CC_TURN  1
#define CC_FWD   2
#define CC_BACK  3
#define CC_UNDO  4                   // turning back to the heading at the stop (after CMD:DONE)

unsigned long jetsonLastRxMs = 0;
bool          collectActive  = false;
uint8_t       collectCmd     = CC_NONE;
float         collectHeading = 0;    // heading when the survey stopped
unsigned long collectStartMs = 0;
bool          fwdValid = false;      // the last FWD's line (start point + bearing), for BACK
double        fwdALat = 0, fwdALon = 0;
float         fwdBrg = 0;
char          jRx[64];
uint8_t       jRxLen = 0;

// --- WiFi link (JETSON_LINK 2). Outgoing text waits in two rings and is sent by jetNetTick()
//     with a send() that never waits: what the socket can't take now goes next pass.
#define JET_TX_SZ   1024             // J: lines (whole lines only)
#define JET_LOG_SZ  8192             // log text
char     jetTx[JET_TX_SZ];
uint16_t jetTxHead = 0, jetTxTail = 0;
char     jetLog[JET_LOG_SZ];
uint16_t jetLogHead = 0, jetLogTail = 0;
uint32_t jetTxDropped = 0, jetLogDropped = 0;
#if JETSON_LINK == 2
WiFiServer jetServer(JET_TCP_PORT);
WiFiServer jetLogServer(JET_LOG_PORT);
WiFiClient jetClient, jetLogClient;
#define JET_IN  jetClient            // where CMD: lines come from
#else
#define JET_IN  Serial
#endif

uint16_t ringFree(uint16_t head, uint16_t tail, uint16_t size) { return (uint16_t)((tail + size - head - 1) % size); }

// Log text for the viewer. Nobody connected: keep the newest 8 KB (sent when it connects).
// Viewer too slow: drop the new text and count it.
void jetLogPut(const char* s) {
#if JETSON_LINK == 2
    bool live = jetLogClient && jetLogClient.connected();
    for (; *s; s++) {
        uint16_t next = (uint16_t)((jetLogHead + 1) % JET_LOG_SZ);
        if (next == jetLogTail) {
            if (live) { jetLogDropped++; continue; }
            jetLogTail = (uint16_t)((jetLogTail + 1) % JET_LOG_SZ);    // forget the oldest
        }
        jetLog[jetLogHead] = *s;
        jetLogHead = next;
    }
#endif
}

// Send from a ring what the socket takes right now. Never waits.
void ringSend(WiFiClient& c, const char* ring, uint16_t size, uint16_t& tail, uint16_t head) {
    if (!c || !c.connected()) return;
    int fd = c.fd();
    if (fd < 0) return;
    while (tail != head) {
        uint16_t end = (head > tail) ? head : size;          // the part up to the ring's end
        size_t   len = (size_t)(end - tail);
        if (len > 512) len = 512;
        long k = send(fd, ring + tail, len, MSG_DONTWAIT);
        if (k <= 0) return;                                  // socket full: next pass
        tail = (uint16_t)((tail + (uint16_t)k) % size);
        if ((size_t)k < len) return;
    }
}

// setup(): start the WiFi network + the two ports
void jetLinkBegin() {
#if JETSON_LINK == 2
    esp_bt_controller_disable();                             // Bluetooth off: WiFi gets the radio
    esp_bt_mem_release(ESP_BT_MODE_BTDM);
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
    if (!WiFi.softAP(JET_AP_SSID, JET_AP_PASS))
        logf("[WiFi] *** network did NOT start (password must be 8-63 characters) ***\r\n");
    WiFi.setTxPower(JET_WIFI_POWER);
    jetServer.begin();
    jetServer.setNoDelay(true);
    jetLogServer.begin();
    jetLogServer.setNoDelay(true);
    logf("[WiFi] network \"%s\" up: Jetson -> 192.168.4.1 port %d (commands), %d (log)\r\n",
         JET_AP_SSID, JET_TCP_PORT, JET_LOG_PORT);
#elif JETSON_LINK == 1
    logf("[JETSON] link: UART, Jetson pin 8 -> GPIO%d, pin 10 <- GPIO%d\r\n", PIN_JET_RX, PIN_JET_TX);
#else
    logf("[JETSON] link: USB cable\r\n");
#endif
}

// Every loop: take new connections (a new one replaces the old one), send what is waiting
void jetNetTick() {
#if JETSON_LINK == 2
    WiFiClient c = jetServer.available();
    if (c) {
        if (jetClient) jetClient.stop();
        jetClient = c;
        jetClient.setNoDelay(true);
        jetTxHead = jetTxTail = 0;
        jRxLen = 0;
        logf("[JETSON] connected (commands) from %s\r\n", jetClient.remoteIP().toString().c_str());
    }
    WiFiClient l = jetLogServer.available();
    if (l) {
        if (jetLogClient) jetLogClient.stop();
        jetLogClient = l;
        jetLogClient.setNoDelay(true);
        jetLogDropped = 0;
        logf("[JETSON] log viewer connected from %s\r\n", jetLogClient.remoteIP().toString().c_str());
    }
    ringSend(jetClient, jetTx, JET_TX_SZ, jetTxTail, jetTxHead);
    ringSend(jetLogClient, jetLog, JET_LOG_SZ, jetLogTail, jetLogHead);
    static uint32_t shownTx = 0;
    if (jetTxDropped != shownTx) {
        logf("[JETSON] %lu line(s) to the Jetson dropped (it is not reading)\r\n", (unsigned long)(jetTxDropped - shownTx));
        shownTx = jetTxDropped;
    }
    if (jetLogDropped && jetLogTail == jetLogHead) {         // ring empty again: say what was lost
        char m[48];
        snprintf(m, sizeof(m), "[LOG] %lu bytes dropped\r\n", (unsigned long)jetLogDropped);
        jetLogDropped = 0;
        jetLogPut(m);
    }
#endif
}
bool collectBusy()                   { return collectActive; }
bool jetsonRequired()                { return REQUIRE_JETSON != 0; }
bool jetsonAlive(unsigned long now)  { return jetsonLastRxMs != 0 && now - jetsonLastRxMs < JETSON_LOST_MS; }

// One "J:..." line to the Jetson (one print, so it never mixes with a log line)
void jetsonSend(const char* fmt, ...) {
    char buf[128];
    int n = snprintf(buf, sizeof(buf), "J:");
    va_list a; va_start(a, fmt); vsnprintf(buf + n, sizeof(buf) - n - 2, fmt, a); va_end(a);
    strcat(buf, "\r\n");
#if JETSON_LINK == 2
    if (jetClient && jetClient.connected()) {
        size_t n2 = strlen(buf);
        if (n2 <= ringFree(jetTxHead, jetTxTail, JET_TX_SZ)) {          // whole line or nothing
            for (size_t i = 0; i < n2; i++) { jetTx[jetTxHead] = buf[i]; jetTxHead = (uint16_t)((jetTxHead + 1) % JET_TX_SZ); }
            ringSend(jetClient, jetTx, JET_TX_SZ, jetTxTail, jetTxHead);
        } else {
            jetTxDropped++;
        }
    }
    if (strncmp(buf, "J:PONG", 6)) logf("[->JETSON] %s", buf + 2);   // in the log (not the 1 s PONG)
#else
    Serial.print(buf);
#endif
}

// Waste seen: pause the survey (it remembers lane + point), Hold, the Jetson takes over.
void collectBegin() {
    collectActive = true;                  // first, so the pause does not send "SURVEY OFF"
    collectCmd    = CC_NONE;
    fwdValid      = false;
    stopAll("waste detected");
    float h = readHeadingMedian();
    collectHeading = (h >= 0.0f) ? h : (isnan(headingDeg) ? 0.0f : headingDeg);
    collectStartMs = millis();
    currentMode = MODE_HOLD;               // QGC shows Hold. Not setMode(): that would cancel the collection
    sendHeartbeat();
    say(MAV_SEVERITY_INFO, "Waste detected - Jetson collecting");
    jetsonSend("HOLD hdg=%.1f", collectHeading);
}

// Cancelled: motors off, stay in Hold (QGC Auto resumes the survey).
void collectAbort(const char* why) {
    if (!collectActive) return;
    collectActive = false;
    collectCmd    = CC_NONE;
    fwdValid      = false;
    stopAll(why);
    jetsonSend("ABORT %s", why);
    say(MAV_SEVERITY_WARNING, "Collection stopped: %s", why);
}

// Done (already turned back): Auto -> autoTick() resumes the paused survey.
void collectFinish() {
    collectActive = false;
    collectCmd    = CC_NONE;
    fwdValid      = false;
    jetsonSend("RESUME");
    say(MAV_SEVERITY_INFO, "Collection done - survey resumes");
    setMode(MODE_AUTO);
}

void jetsonCommand(const char* c) {
    if (!strcmp(c, "CMD:PING")) {
        jetsonSend("PONG survey=%d collect=%d", runActive ? 1 : 0, collectActive ? 1 : 0);
        return;
    }
    logf("[JETSON] %s\r\n", c);
    if (!strcmp(c, "CMD:DETECTED")) {
        if (collectActive) { jetsonSend("HOLD hdg=%.1f", collectHeading); return; }   // asked twice: same answer
        if (!runActive || !armed || currentMode != MODE_AUTO) { jetsonSend("NO survey not running"); return; }
        collectBegin();
        return;
    }
    if (!collectActive) { jetsonSend("NO not collecting"); return; }
    if (!strcmp(c, "CMD:ABORT")) { collectAbort("Jetson gave up"); return; }
    if (!strcmp(c, "CMD:STOP"))  { turnStop(); moveStop(); motorsStop(); return; }   // collectTick() reports it
    if (collectCmd != CC_NONE)   { jetsonSend("NO busy"); return; }

    if (!strncmp(c, "CMD:TURN ", 9)) {
        float d = atof(c + 9);
        float h = readHeadingMedian();
        if (h < 0.0f || !turnStart(wrap360(h + d), TURN_TOL_DEG)) { jetsonSend("DONE TURN FAIL compass unreadable"); return; }
        collectCmd = CC_TURN;
        return;
    }
    if (!strncmp(c, "CMD:FWD ", 8)) {
        float m = atof(c + 8);
        if (m <= 0.0f || m > COLLECT_MAX_FWD_M) { jetsonSend("DONE FWD FAIL bad distance %.2f", m); return; }
        double la, lo;
        float h = readHeadingMedian();
        if (h < 0.0f)            { jetsonSend("DONE FWD FAIL compass unreadable"); return; }
        if (!posNow(&la, &lo))   { jetsonSend("DONE FWD FAIL no GPS position"); return; }
        fwdALat = la; fwdALon = lo; fwdBrg = h; fwdValid = true;   // remembered for BACK
        if (!moveStartDir(la, lo, h, m, 1)) { jetsonSend("DONE FWD FAIL %s", moveWhy); return; }
        collectCmd = CC_FWD;
        return;
    }
    if (!strcmp(c, "CMD:BACK")) {
        if (!fwdValid) { jetsonSend("DONE BACK FAIL no FWD before"); return; }
        if (!moveStartDir(fwdALat, fwdALon, fwdBrg, 0.0f, -1)) { jetsonSend("DONE BACK FAIL %s", moveWhy); return; }
        collectCmd = CC_BACK;
        return;
    }
    if (!strcmp(c, "CMD:DONE")) {
        if (!turnStart(collectHeading, TURN_TOL_DEG)) { collectFinish(); return; }   // can't turn: resume anyway
        collectCmd = CC_UNDO;
        return;
    }
    jetsonSend("NO unknown command");
}

// Every loop: read the Jetson's lines (never waits)
void jetsonRxTick() {
    int n = 0;
    while (JET_IN.available() && n < 128) {
        char ch = (char)JET_IN.read();
        n++;
        if (ch == '\r') continue;
        if (ch == '\n') {
            jRx[jRxLen] = '\0';
            if (jRxLen > 4 && !strncmp(jRx, "CMD:", 4)) {      // only real commands count (no line noise)
                jetsonLastRxMs = millis();
                jetsonCommand(jRx);
            }
            jRxLen = 0;
        } else if (jRxLen < sizeof(jRx) - 1) {
            jRx[jRxLen++] = ch;
        } else {
            jRxLen = 0;                                  // line too long: garbage, drop it
        }
    }
}

// Every loop: report finished Jetson commands, safety limits
void collectTick() {
    if (!collectActive) return;
    unsigned long now = millis();
    if (now - collectStartMs > COLLECT_MAX_MS) { collectAbort("took too long"); return; }
    if (!jetsonAlive(now))                     { collectAbort("Jetson lost"); return; }
    switch (collectCmd) {
    case CC_TURN:
        if (turnActive) return;
        collectCmd = CC_NONE;
        jetsonSend("DONE TURN %s hdg=%.1f err=%+.1f", turnResult == TURN_OK ? "OK" : turnResultName(turnResult),
                   turnLastGood, turnErr);
        return;
    case CC_FWD:
    case CC_BACK: {
        if (moveActive) return;
        const char* what = (collectCmd == CC_FWD) ? "FWD" : "BACK";
        collectCmd = CC_NONE;
        jetsonSend("DONE %s %s at=%.2f xte=%+.2f %s", what,
                   moveResult == MOVE_OK ? "OK" : moveResult == MOVE_STOPPED ? "STOPPED" : "FAIL",
                   mvAlong, mvXte, moveWhy);
        return;
    }
    case CC_UNDO:
        if (turnActive) return;
        collectFinish();
        return;
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  BLOCK 10 - TIMERS: heartbeat + status every second, USB log every second
// ═══════════════════════════════════════════════════════════════════════════
void telemetryTick() {
    static unsigned long lastHb = 0, lastPos = 0, lastGps = 0;
    unsigned long now = millis();
    if (now - lastHb >= 1000UL) {
        lastHb = now;
        healthCompass = compassReady && !isnan(headingDeg);   // real health now
        healthGps     = gpsGood(now);
        healthPrearm  = failsafeOk();                         // NEW
        sendHeartbeat();
        sendSysStatus();
    }
    if (now - lastPos >= 250UL) { lastPos = now; sendPositionTelemetry(); }   // 4 per second
    if (now - lastGps >= 500UL) { lastGps = now; sendGpsTelemetry(); }        // 2 per second
}

void statusLogTick() {
    static unsigned long last = 0;
    static uint32_t lastBytes = 0, lastMsgs = 0;
    unsigned long now = millis();
    if (now - last < 1000UL) return;
    last = now;
    if (rxIdN) {
        char b[200]; int k = snprintf(b, sizeof(b), "[MAV-RX]");
        for (uint8_t i = 0; i < rxIdN && k < (int)sizeof(b) - 24; i++)
            k += snprintf(b + k, sizeof(b) - k, " id%lu x%u", (unsigned long)rxIdList[i], (unsigned)rxIdCount[i]);
        logf("%s\r\n", b);
        rxIdN = 0;
    }
    char gcs[16];
    if (lastGcsHbMs) snprintf(gcs, sizeof(gcs), "%.1fs", (now - lastGcsHbMs) / 1000.0f);
    else             snprintf(gcs, sizeof(gcs), "never");
    logf("[STAT] up=%lus mode=%s armed=%d | MAV rx %lu B/s %lu msg/s drop=%u QGC-hb %s ago\r\n",
         now / 1000UL, modeName(currentMode), armed ? 1 : 0,
         (unsigned long)(mavRxBytes - lastBytes), (unsigned long)(mavRxMsgs - lastMsgs),
         (unsigned)mavRxStatus.packet_rx_drop_count, gcs);
    lastBytes = mavRxBytes;
    lastMsgs  = mavRxMsgs;
}
// (ids: 0 HEARTBEAT, 11 SET_MODE, 21 PARAM_REQUEST_LIST, 43 MISSION_REQUEST_LIST,
//  75 COMMAND_INT, 76 COMMAND_LONG)

// ═══════════════════════════════════════════════════════════════════════════
void setup() {
    #if JETSON_LINK == 1
       Serial.begin(115200, SERIAL_8N1, PIN_JET_RX, PIN_JET_TX);   // Stage 11: UART0 -> Jetson pins
       gpio_pullup_en((gpio_num_t)PIN_JET_RX);                     // Jetson unplugged: no noise on RX
    #else
       Serial.begin(115200);                                       // USB (laptop log)
    #endif
    motorsBegin();                                 // NEW: motors off as early as possible
    MAV_PORT.setRxBufferSize(1024);
    MAV_PORT.begin(MAV_BAUD, SERIAL_8N1, PIN_MAV_RX, PIN_MAV_TX);
    logf("\r\n=== Stage 10: GPS survey runner- R12 on RX=%d TX=%d @ %d ===\r\n", PIN_MAV_RX, PIN_MAV_TX, MAV_BAUD);
    compassReady = compassBegin();
    gpsBegin();
    jetLinkBegin();                                // Stage 11: WiFi network / Jetson link (BLOCK 23)
    say(MAV_SEVERITY_INFO, "ready: compass %s, GPS %s", compassReady ? "ok" : "MISSING", gpsBaud ? "ok" : "MISSING");
    failsafeStart();                               // NEW: LAST - the boot GPS search is not a hang
}

void loop() {
    loopBeatMs = millis();
    gpsPoll();
    gpsWatchdog();
    compassTick();
    readMavlink();
    missionUploadTick();
    jetNetTick();                                  // NEW: WiFi connections + sending (BLOCK 23)
    jetsonRxTick();                                // NEW: lines from the Jetson (BLOCK 23)
    autoTick();                                    // start / stop / safety   (BLOCK 19)
    collectTick();                                 // NEW: Jetson collection  (BLOCK 23)    
    runTick();                                     // NEW: survey runner      (BLOCK 21)
    scanTick();                                    // scan dance steps        (BLOCK 18)
    moveTick();                                    // NEW: drive along a line (BLOCK 20)
    turnTick();                                    // compass turn            (BLOCK 17)
    posAvgTick();                                  // NEW: averaged position  (BLOCK 20)
    telemetryTick();
    statusLogTick();
    sensorLogTick();
    delay(5);
}