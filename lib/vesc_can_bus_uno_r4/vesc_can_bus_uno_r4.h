#ifndef VESC_CAN_BUS_UNO_R4_H
#define VESC_CAN_BUS_UNO_R4_H

#include <Arduino.h>
#include <Arduino_CAN.h>
#include <stdint.h>

/**
 * Lightweight VESC CAN wrapper for UNO R4 (comm_can compliant)
 * Based on VESC6 CAN Formats v0.1 datasheet.
 *
 * Fix history vs original:
 *  [BUG-1]  STATUS 5 voltage offset: [4..5] -> [6..7]
 *  [BUG-2]  STATUS 5 len check: >= 6 -> >= 8 (prevent out-of-bounds read)
 *  [BUG-3]  STATUS 3 Wh missing scale factor (/ 10000.0f)
 *  [BUG-4]  STATUS 3 WattHoursCharged bytes [4..7] were ignored
 *  [BUG-5]  STATUS 2 (cmd=14, AmpHours) was entirely missing
 *  [BUG-6]  read_int16_be: missing uint16_t cast causes potential UB on shift
 *  [BUG-7]  Telemetry struct missing ampHours, ampHoursCharged,
 *           wattHoursCharged, tachometer fields
 *  [BUG-8]  WattHours stored as int32_t; now float after /10000 scaling
 *  [BUG-9]  scan_ids accepted any CAN frame; now filters to VESC status cmds
 *  [BUG-10] No extended-ID check in spin(); non-extended frames now rejected
 *  [BUG-11] CAN.write() return value was ignored; now checked with debug log
 *  [BUG-12] devices_count was declared but never updated or used; removed
 *  [BUG-13] initialize() returned void; now returns bool
 *  [BUG-14] rxId/len/rxBuf stored as members; moved to process_can_message()
 *  [BUG-15] vesc_set_current_brake() (cmd=2) was missing from the API
 *  [BUG-16] Magic number 8 for device slots replaced with MAX_DEVICES constant
 */

class VESC_CAN {
public:
    static constexpr uint8_t MAX_DEVICES = 8;

    // Known VESC status packet command numbers (per VESC6 CAN datasheet)
    static constexpr uint8_t CMD_STATUS_1 = 9;
    static constexpr uint8_t CMD_STATUS_2 = 14;
    static constexpr uint8_t CMD_STATUS_3 = 15;
    static constexpr uint8_t CMD_STATUS_4 = 16;
    static constexpr uint8_t CMD_STATUS_5 = 27;

    struct Telemetry {
        uint8_t  id             = 0;
        bool     valid          = false;

        // STATUS 1 (cmd=9)
        int32_t  erpm           = 0;
        float    avgMotorCurrent = 0.0f;  // A (raw * 10)
        float    dutyCycleNow   = 0.0f;   // -1.0 to 1.0 (raw * 1000)

        // STATUS 2 (cmd=14)
        float    ampHours         = 0.0f; // Ah (raw * 10000)
        float    ampHoursCharged  = 0.0f; // Ah (raw * 10000)

        // STATUS 3 (cmd=15)
        float    wattHours        = 0.0f; // Wh (raw * 10000)
        float    wattHoursCharged = 0.0f; // Wh (raw * 10000)

        // STATUS 4 (cmd=16)
        float    tempFET          = 0.0f; // °C (raw * 10)
        float    tempMotor        = 0.0f; // °C (raw * 10)
        float    avgInputCurrent  = 0.0f; // A  (raw * 10)

        // STATUS 5 (cmd=27)
        int32_t  tachometer       = 0;    // raw tachometer value
        float    inpVoltage       = 0.0f; // V  (raw * 10)
    };

    // Constructor: optional default VESC id and CAN bitrate
    explicit VESC_CAN(uint8_t default_id = 0,
                      CanBitRate can_bitrate = CanBitRate::BR_500k,
                      bool debug = false);

    // Initialize CAN bus. Returns true on success.
    bool initialize();
    bool initialize(CanBitRate can_bitrate);

    // Call regularly from loop(); parses incoming CAN frames.
    void spin();

    // Scan bus for VESC status frames for timeout_ms milliseconds.
    // Returns number of found IDs. out_ids must point to an array of max_ids bytes.
    int scan_ids(uint8_t *out_ids, uint8_t max_ids, uint16_t timeout_ms);

    // Send commands
    void vesc_set_duty(uint8_t target_id, float duty);          // cmd=0, duty: -1.0 to 1.0
    void vesc_set_current(uint8_t target_id, float current);    // cmd=1, current in A
    void vesc_set_current_brake(uint8_t target_id, float current); // cmd=2, current in A [BUG-15]
    void vesc_set_erpm(uint8_t target_id, int32_t erpm);        // cmd=3

    // Get latest telemetry for a given VESC id. Returns false if not seen yet.
    bool get_telemetry(uint8_t id, Telemetry &out) const;

    // Debug helpers
    void set_debug(bool d);
    bool get_debug() const;

    // Default VESC id accessors
    void    set_vesc_id(uint8_t id);
    uint8_t get_vesc_id() const;

private:
    void    process_can_message(const CanMsg &msg);
    int     find_or_alloc_slot(uint8_t id);

    uint32_t make_can_id(uint8_t command, uint8_t target_id) const;
    bool     send_command(uint8_t command, uint8_t target_id, int32_t value);

    // Safe big-endian readers
    static int32_t  read_int32_be(const uint8_t *b);
    static int16_t  read_int16_be(const uint8_t *b); // [BUG-6] fixed cast
    static uint16_t read_uint16_be(const uint8_t *b);
    static void     write_int32_be(uint8_t *b, int32_t v);

    Telemetry devices[MAX_DEVICES]; // [BUG-16] MAX_DEVICES constant

    uint8_t    vesc_id = 0;
    CanBitRate bitrate = CanBitRate::BR_500k;
    bool       debug_  = false;
};

#endif // VESC_CAN_BUS_UNO_R4_H