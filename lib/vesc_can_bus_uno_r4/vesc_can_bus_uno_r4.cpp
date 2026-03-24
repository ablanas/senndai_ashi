#include "vesc_can_bus_uno_r4.h"
 
// ============================================================
// Big-endian helper functions
// ============================================================
 
int32_t VESC_CAN::read_int32_be(const uint8_t *b) {
    return (int32_t)(
        ((uint32_t)b[0] << 24) |
        ((uint32_t)b[1] << 16) |
        ((uint32_t)b[2] <<  8) |
        ((uint32_t)b[3]));
}
 
// [BUG-6] Added explicit uint16_t cast before shift to avoid
//         potential undefined behaviour on narrow integer promotion.
int16_t VESC_CAN::read_int16_be(const uint8_t *b) {
    return (int16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
}
 
uint16_t VESC_CAN::read_uint16_be(const uint8_t *b) {
    return (uint16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
}
 
void VESC_CAN::write_int32_be(uint8_t *b, int32_t v) {
    b[0] = (uint8_t)((v >> 24) & 0xFF);
    b[1] = (uint8_t)((v >> 16) & 0xFF);
    b[2] = (uint8_t)((v >>  8) & 0xFF);
    b[3] = (uint8_t)( v        & 0xFF);
}
 
// ============================================================
// Constructor / initialisation
// ============================================================
 
VESC_CAN::VESC_CAN(uint8_t default_id, CanBitRate can_bitrate, bool dbg)
    : vesc_id(default_id), bitrate(can_bitrate), debug_(dbg) {}
 
// [BUG-13] Returns bool instead of void so callers can detect failure.
bool VESC_CAN::initialize() {
    return initialize(bitrate);
}
 
bool VESC_CAN::initialize(CanBitRate can_bitrate) {
    bitrate = can_bitrate;
    bool ok = CAN.begin(bitrate);
    if (debug_) {
        if (ok) Serial.println("CAN init OK");
        else    Serial.println("CAN init FAILED");
    }
    return ok;
}
 
// ============================================================
// spin() – call from loop()
// ============================================================
 
void VESC_CAN::spin() {
    while (CAN.available()) {
        CanMsg msg = CAN.read();
 
        // [BUG-10] Reject standard (11-bit) frames; VESC uses extended IDs only.
        if (!msg.isExtendedId()) continue;
 
        if (debug_) {
            Serial.print("RX ID: 0x"); Serial.print(msg.id, HEX);
            Serial.print(" len="); Serial.print(msg.data_length);
            Serial.print(" data:");
            for (int i = 0; i < msg.data_length; i++) {
                Serial.print(" "); Serial.print(msg.data[i], HEX);
            }
            Serial.println();
        }
 
        process_can_message(msg);
    }
}
 
// ============================================================
// CAN bus scan – returns count of unique VESC IDs found
// ============================================================
 
// [BUG-9] Only frames with known VESC status commands are accepted.
static bool is_vesc_status_cmd(uint8_t cmd) {
    return (cmd == VESC_CAN::CMD_STATUS_1 ||
            cmd == VESC_CAN::CMD_STATUS_2 ||
            cmd == VESC_CAN::CMD_STATUS_3 ||
            cmd == VESC_CAN::CMD_STATUS_4 ||
            cmd == VESC_CAN::CMD_STATUS_5);
}
 
int VESC_CAN::scan_ids(uint8_t *out_ids, uint8_t max_ids, uint16_t timeout_ms) {
    if (!out_ids || max_ids == 0) return 0;
 
    for (uint8_t i = 0; i < max_ids; i++) out_ids[i] = 0xFF;
 
    uint32_t start = (uint32_t)millis();
    uint8_t  found = 0;
 
    while ((millis() - start) < timeout_ms) {
        if (!CAN.available()) continue;
 
        CanMsg msg = CAN.read();
 
        // [BUG-10] Skip non-extended frames
        if (!msg.isExtendedId()) continue;
 
        uint8_t cmd = (uint8_t)((msg.id >> 8) & 0xFF);
        uint8_t id  = (uint8_t)( msg.id        & 0xFF);
 
        // [BUG-9] Only count frames that are genuine VESC status packets
        if (!is_vesc_status_cmd(cmd)) continue;
 
        bool already = false;
        for (uint8_t i = 0; i < found; i++) {
            if (out_ids[i] == id) { already = true; break; }
        }
        if (!already && found < max_ids) {
            out_ids[found++] = id;
            if (debug_) { Serial.print("Found VESC ID: "); Serial.println(id); }
        }
    }
 
    return (int)found;
}
 
// ============================================================
// Internal: find existing slot or allocate new one
// ============================================================
 
// [BUG-16] Uses MAX_DEVICES constant throughout.
int VESC_CAN::find_or_alloc_slot(uint8_t id) {
    // First pass: look for existing valid slot with this id
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (devices[i].valid && devices[i].id == id) return i;
    }
    // Second pass: find an empty slot
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (!devices[i].valid) return i;
    }
    return -1; // table full
}
 
// ============================================================
// process_can_message – decode incoming status packets
// ============================================================
 
// [BUG-14] rxId/len/rxBuf are now local; no stale member state.
void VESC_CAN::process_can_message(const CanMsg &msg) {
    uint8_t       id  = (uint8_t)( msg.id        & 0xFF);
    uint8_t       cmd = (uint8_t)((msg.id >> 8)  & 0xFF);
    uint8_t       len = msg.data_length;
    const uint8_t *d  = msg.data;
 
    int slot = find_or_alloc_slot(id);
    if (slot < 0) return; // device table full
 
    devices[slot].id    = id;
    devices[slot].valid = true;
 
    switch (cmd) {
 
        // ── STATUS 1 ────────────────────────────────────────────
        // [0..3] ERPM (Int32)
        // [4..5] Total motor current × 10 (Int16)
        // [6..7] Duty cycle × 1000 (Int16)
        case CMD_STATUS_1:
            if (len >= 8) {
                devices[slot].erpm            =  read_int32_be(&d[0]);
                devices[slot].avgMotorCurrent =  read_int16_be(&d[4]) / 10.0f;
                devices[slot].dutyCycleNow    =  read_int16_be(&d[6]) / 1000.0f;
            }
            break;
 
        // ── STATUS 2 ────────────────────────────────────────────
        // [BUG-5] This case was entirely missing in the original code.
        // [0..3] Amp hours × 10000 (Int32)
        // [4..7] Amp hours charged × 10000 (Int32)
        case CMD_STATUS_2:
            if (len >= 8) {
                devices[slot].ampHours        = (float)read_int32_be(&d[0]) / 10000.0f;
                devices[slot].ampHoursCharged = (float)read_int32_be(&d[4]) / 10000.0f;
            }
            break;
 
        // ── STATUS 3 ────────────────────────────────────────────
        // [BUG-3] Scale factor /10000 was missing in original code.
        // [BUG-4] WattHoursCharged [4..7] was ignored in original code.
        // [BUG-8] Changed field type to float (was int32_t).
        // [0..3] Watt hours × 10000 (Int32)
        // [4..7] Watt hours charged × 10000 (Int32)
        case CMD_STATUS_3:
            if (len >= 8) {
                devices[slot].wattHours        = (float)read_int32_be(&d[0]) / 10000.0f;
                devices[slot].wattHoursCharged = (float)read_int32_be(&d[4]) / 10000.0f;
            }
            break;
 
        // ── STATUS 4 ────────────────────────────────────────────
        // [0..1] FET temperature × 10 (Int16)
        // [2..3] Motor temperature × 10 (Int16)
        // [4..5] Total input current × 10 (Int16)
        // [6..7] PID position × 50 (Int16) – not currently stored
        case CMD_STATUS_4:
            if (len >= 8) {
                devices[slot].tempFET         = read_int16_be(&d[0]) / 10.0f;
                devices[slot].tempMotor       = read_int16_be(&d[2]) / 10.0f;
                devices[slot].avgInputCurrent = read_int16_be(&d[4]) / 10.0f;
                // d[6..7] = PID pos × 50 (ignored for now)
            }
            break;
 
        // ── STATUS 5 ────────────────────────────────────────────
        // [BUG-1] Original code read voltage from offset [4] (Reserved field).
        // [BUG-2] Original len check was >= 6; should be >= 8 to safely read [6..7].
        // [0..3] Tachometer value (Int32)
        // [4..5] Reserved
        // [6..7] Input voltage × 10 (Int16)
        case CMD_STATUS_5:
            if (len >= 8) {
                devices[slot].tachometer  = read_int32_be(&d[0]);
                // d[4..5] = Reserved – skipped
                devices[slot].inpVoltage  = read_int16_be(&d[6]) / 10.0f;
            }
            break;
 
        default:
            // Unknown / unsupported packet – silently ignore
            break;
    }
}
 
// ============================================================
// Command helpers
// ============================================================
 
uint32_t VESC_CAN::make_can_id(uint8_t command, uint8_t target_id) const {
    return ((uint32_t)command << 8) | (uint32_t)(target_id & 0xFF);
}
 
// [BUG-11] CAN.write() return value is now checked and logged in debug mode.
bool VESC_CAN::send_command(uint8_t command, uint8_t target_id, int32_t value) {
    uint8_t buf[4];
    write_int32_be(buf, value);
    uint32_t id  = make_can_id(command, target_id);
    CanMsg   msg(CanExtendedId(id), 4, buf);
    bool     ok  = CAN.write(msg);
 
    if (debug_) {
        if (!ok) {
            Serial.print("TX FAILED ID: 0x"); Serial.print(id, HEX); Serial.println();
        } else {
            Serial.print("TX ID: 0x"); Serial.print(id, HEX);
            Serial.print(" data:");
            for (int i = 0; i < 4; i++) { Serial.print(" "); Serial.print(buf[i], HEX); }
            Serial.println();
        }
    }
    return ok;
}
 
void VESC_CAN::vesc_set_duty(uint8_t target_id, float duty) {
    // Datasheet: Duty Cycle × 100000, Int32
    int32_t v = (int32_t)(duty * 100000.0f);
    send_command(0, target_id, v);
}
 
void VESC_CAN::vesc_set_current(uint8_t target_id, float current) {
    // Datasheet: Current × 1000, Int32
    int32_t v = (int32_t)(current * 1000.0f);
    send_command(1, target_id, v);
}
 
// [BUG-15] Added missing vesc_set_current_brake (cmd=2).
void VESC_CAN::vesc_set_current_brake(uint8_t target_id, float current) {
    // Datasheet: Current × 1000, Int32
    int32_t v = (int32_t)(current * 1000.0f);
    send_command(2, target_id, v);
}
 
void VESC_CAN::vesc_set_erpm(uint8_t target_id, int32_t erpm) {
    // Datasheet: RPM, Int32
    send_command(3, target_id, erpm);
}
 
// ============================================================
// Telemetry getter
// ============================================================
 
bool VESC_CAN::get_telemetry(uint8_t id, Telemetry &out) const {
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (devices[i].valid && devices[i].id == id) {
            out = devices[i];
            return true;
        }
    }
    return false;
}
 
// ============================================================
// Accessors
// ============================================================
 
void    VESC_CAN::set_debug(bool d)    { debug_ = d; }
bool    VESC_CAN::get_debug() const    { return debug_; }
void    VESC_CAN::set_vesc_id(uint8_t id) { vesc_id = id; }
uint8_t VESC_CAN::get_vesc_id() const     { return vesc_id; }
 