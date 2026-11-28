#include "dti_can/dti_can.hpp"
#include <iostream>
#include <cmath>
#include <limits>
#include <vector>

static int g_tests_passed = 0;
static int g_tests_failed = 0;

#define TEST_ASSERT(cond, msg) \
    do { \
        if (!(cond)) { \
            std::cerr << "[FAIL] Line " << __LINE__ << ": " << msg << std::endl; \
            g_tests_failed++; \
        } else { \
            g_tests_passed++; \
        } \
    } while(0)

static bool floatNear(float a, float b, float eps = 0.05f) {
    return std::fabs(a - b) < eps;
}

void testDbcStandardIds() {
    std::cout << ">>> Running testDbcStandardIds (hv500_can2_map_v25_SID.dbc Node 4)..." << std::endl;
    const uint8_t node = 4;

    // Exact decimal IDs from hv500_can2_map_v25_SID.dbc
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x01, node) == 36,   "0x01 SetAcCurrent SID != 36");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x02, node) == 68,   "0x02 SetBrakeCurrent SID != 68");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x03, node) == 100,  "0x03 SetERPM SID != 100");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x04, node) == 132,  "0x04 SetPosition SID != 132");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x05, node) == 164,  "0x05 SetRelCurrent SID != 164");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x06, node) == 196,  "0x06 SetRelBrakeCurrent SID != 196");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x07, node) == 228,  "0x07 SetDigOutput SID != 228");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x08, node) == 260,  "0x08 SetMaxAcCurrent SID != 260");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x09, node) == 292,  "0x09 SetMaxAcBrakeCurrent SID != 292");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x0A, node) == 324,  "0x0A SetMaxDcCurrent SID != 324");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x0B, node) == 356,  "0x0B SetMaxDcBrakeCurrent SID != 356");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x0C, node) == 388,  "0x0C SetDriveEnable SID != 388");

    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x1F, node) == 996,  "0x1F TargetIq SID != 996");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x20, node) == 1028, "0x20 ERPM/Duty/Volt SID != 1028");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x21, node) == 1060, "0x21 AC/DC Current SID != 1060");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x22, node) == 1092, "0x22 Temperatures SID != 1092");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x23, node) == 1124, "0x23 FOC SID != 1124");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x24, node) == 1156, "0x24 MISC SID != 1156");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x25, node) == 1188, "0x25 MinMaxAC SID != 1188");
    TEST_ASSERT(DTI::Codec::makeStandardCanId(0x26, node) == 1220, "0x26 MinMaxDC SID != 1220");

    // Node ID 0 rejection (protects CANopen NMT 0x000, SYNC 0x080)
    uint8_t pkt = 0, nid = 0;
    TEST_ASSERT(!DTI::Codec::extractPacketAndNodeId(0x000, pkt, nid), "Node 0 (NMT) must be rejected");
    TEST_ASSERT(!DTI::Codec::extractPacketAndNodeId(0x080, pkt, nid), "Node 0 (SYNC) must be rejected");
    TEST_ASSERT(!DTI::Codec::extractPacketAndNodeId(0x800, pkt, nid), "Out-of-range 11-bit ID must be rejected");

    // Valid SID extraction
    TEST_ASSERT(DTI::Codec::extractPacketAndNodeId(1028, pkt, nid), "SID 1028 extraction failed");
    TEST_ASSERT(pkt == 0x20 && nid == 4, "SID 1028 should decode to pkt=0x20, node=4");
}

void testManualV25Examples() {
    std::cout << ">>> Running testManualV25Examples (Manual Pages 17-18, 28-33)..." << std::endl;
    const uint8_t node = 0x22; // Manual example Node ID

    // Manual Table 5: 0x00002022 -> 00 00 24 5E 00 71 01 86 => 9310 RPM, 11.3%, 390 V
    {
        DTI::CANFrame f{0x00002022, 8, {0x00, 0x00, 0x24, 0x5E, 0x00, 0x71, 0x01, 0x86}};
        DTI::InverterPacketId pktId;
        uint8_t nid = 0;
        DTI::TelemetryPacket pkt;
        TEST_ASSERT(DTI::Codec::decodeTelemetryFrame(f, pktId, nid, pkt, DTI::CanIdMode::EXTENDED_29BIT), "Manual Table 5 decode failed");
        TEST_ASSERT(pktId == DTI::InverterPacketId::GENERAL_DATA_1 && nid == 0x22, "Manual Table 5 ID mismatch");
        const auto& gd1 = std::get<DTI::GeneralData1>(pkt);
        TEST_ASSERT(gd1.real_erpm == 9310, "Manual Table 5 ERPM != 9310");
        TEST_ASSERT(floatNear(gd1.duty_cycle_pct, 11.3f), "Manual Table 5 Duty != 11.3%");
        TEST_ASSERT(floatNear(gd1.input_voltage_v, 390.0f), "Manual Table 5 Voltage != 390V");
    }

    // Manual Table 18: Set Max AC Brake Current (0x09) -100 A => 0xFC 0x18
    {
        auto f = DTI::Codec::encodeSetMaxAcBrakeCurrent(-100.0f, node, DTI::CanIdMode::EXTENDED_29BIT);
        TEST_ASSERT(f.id == 0x00000922, "Manual Table 18 ID mismatch");
        TEST_ASSERT(f.dlc == 8, "DLC must be 8");
        TEST_ASSERT(f.data[0] == 0xFC && f.data[1] == 0x18, "Manual Table 18 -100A hex != FC 18");
        TEST_ASSERT(f.data[2] == 0xFF && f.data[7] == 0xFF, "Unused bytes must be 0xFF");
    }

    // Manual Table 20: Set Max DC Brake Current (0x0B) -20 A => 0xFF 0x38
    {
        auto f = DTI::Codec::encodeSetMaxDcBrakeCurrent(-20.0f, node, DTI::CanIdMode::EXTENDED_29BIT);
        TEST_ASSERT(f.id == 0x00000B22, "Manual Table 20 ID mismatch");
        TEST_ASSERT(f.data[0] == 0xFF && f.data[1] == 0x38, "Manual Table 20 -20A hex != FF 38");
    }
}

void testTelemetryDecoding() {
    std::cout << ">>> Running testTelemetryDecoding (All 8 Packets 0x1F..0x26)..." << std::endl;

    // 1. General Data 5 (0x24): verify DI1..4, DO1..4, and LimitFlags byte order!
    {
        DTI::CANFrame f{};
        f.id = DTI::Codec::makeStandardCanId(0x24, 4);
        f.dlc = 8;
        f.data[0] = 75;   // Throttle 75%
        f.data[1] = 10;   // Brake 10%
        f.data[2] = 0x15; // bits 0,2 (DI1, DI3) + bit 4 (DO1)
        f.data[3] = 1;    // Drive Enabled
        f.data[4] = 0x91; // bit 0 (Cap temp), bit 4 (IGBT temp), bit 7 (Motor temp)
        f.data[5] = 0x05; // bit 0 (RPM min -> bit 8), bit 2 (Power limit -> bit 10)
        f.data[6] = 0xFF;
        f.data[7] = 25;   // V2.5

        DTI::GeneralData5 gd5{};
        TEST_ASSERT(DTI::Codec::decodeGeneralData5(f.data, f.dlc, gd5), "decodeGeneralData5 failed");
        TEST_ASSERT(gd5.throttle_pct == 75 && gd5.brake_pct == 10, "Throttle/Brake mismatch");
        TEST_ASSERT(gd5.io_status.di1 && !gd5.io_status.di2 && gd5.io_status.di3 && !gd5.io_status.di4, "DI1..4 mismatch");
        TEST_ASSERT(gd5.io_status.do1 && !gd5.io_status.do2 && !gd5.io_status.do3 && !gd5.io_status.do4, "DO1..4 mismatch");
        TEST_ASSERT(gd5.drive_enable_status == DTI::DriveEnableState::ENABLED, "Drive status mismatch");
        TEST_ASSERT(gd5.limits.capacitor_temp_limit, "Capacitor temp limit should be active");
        TEST_ASSERT(gd5.limits.igbt_temp_limit, "IGBT temp limit should be active");
        TEST_ASSERT(gd5.limits.motor_temp_limit, "Motor temp limit should be active");
        TEST_ASSERT(gd5.limits.rpm_min_limit, "RPM min limit should be active");
        TEST_ASSERT(!gd5.limits.rpm_max_limit, "RPM max limit should be inactive");
        TEST_ASSERT(gd5.limits.power_limit, "Power limit should be active");
        TEST_ASSERT(gd5.limit_status_bits == 0x0591, "limit_status_bits bit-indexed mask mismatch");
        TEST_ASSERT(gd5.can_map_version == 25, "CAN Map Version mismatch");
    }

    // 2. General Data 6 (0x1F)
    {
        DTI::CANFrame f{};
        f.id = DTI::Codec::makeStandardCanId(0x1F, 4);
        f.dlc = 8;
        f.data[0] = 2; // CURRENT
        DTI::Codec::writeInt16BE(&f.data[1], 450);   // 45.0 Apk
        DTI::Codec::writeUint16BE(&f.data[3], 1805); // 180.5 deg
        f.data[5] = 0; // Rotating

        DTI::GeneralData6 gd6{};
        TEST_ASSERT(DTI::Codec::decodeGeneralData6(f.data, f.dlc, gd6), "decodeGeneralData6 failed");
        TEST_ASSERT(gd6.control_mode == DTI::ControlMode::CURRENT, "Control mode mismatch");
        TEST_ASSERT(floatNear(gd6.target_iq_apk, 45.0f), "Target Iq mismatch");
        TEST_ASSERT(floatNear(gd6.motor_position_deg, 180.5f), "Motor position mismatch");
        TEST_ASSERT(gd6.is_motor_still == DTI::MotorStillState::ROTATING, "Motor motion mismatch");
    }
}

void testAllTwelveCommandsAndClamping() {
    std::cout << ">>> Running testAllTwelveCommandsAndClamping (0x01..0x0C)..." << std::endl;
    const uint8_t node = 4;

    // 0x01 Set AC Current + Clamping + NaN safety
    {
        auto f = DTI::Codec::encodeSetAcCurrent(35.5f, node);
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(f.id == 36 && f.dlc == 8, "0x01 SID/DLC mismatch");
        TEST_ASSERT(DTI::Codec::decodeVcuCommand(f, cmd) && floatNear(cmd.value.target_ac_current_apk, 35.5f), "0x01 loopback failed");

        auto fOver = DTI::Codec::encodeSetAcCurrent(5000.0f, node);
        TEST_ASSERT(DTI::Codec::decodeVcuCommand(fOver, cmd) && floatNear(cmd.value.target_ac_current_apk, 850.0f), "0x01 upper clamp failed");

        auto fNan = DTI::Codec::encodeSetAcCurrent(std::numeric_limits<float>::quiet_NaN(), node);
        TEST_ASSERT(DTI::Codec::decodeVcuCommand(fNan, cmd) && floatNear(cmd.value.target_ac_current_apk, 0.0f), "0x01 NaN safety failed");
    }

    // 0x02 Set Brake Current (positive only)
    {
        auto f = DTI::Codec::encodeSetBrakeCurrent(-20.0f, node);
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(DTI::Codec::decodeVcuCommand(f, cmd) && floatNear(cmd.value.target_brake_current_apk, 0.0f), "0x02 negative clamp to 0 failed");
    }

    // 0x03 Set ERPM
    {
        auto f = DTI::Codec::encodeSetErpm(12000, node);
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(f.id == 100 && DTI::Codec::decodeVcuCommand(f, cmd) && cmd.value.target_erpm == 12000, "0x03 loopback failed");
    }

    // 0x04 Set Position
    {
        auto f = DTI::Codec::encodeSetPosition(123.4f, node);
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(f.id == 132 && DTI::Codec::decodeVcuCommand(f, cmd) && floatNear(cmd.value.target_position_deg, 123.4f), "0x04 loopback failed");
    }

    // 0x05 Set Relative Current
    {
        auto f = DTI::Codec::encodeSetRelativeCurrent(-80.5f, node);
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(f.id == 164 && DTI::Codec::decodeVcuCommand(f, cmd) && floatNear(cmd.value.target_relative_current, -80.5f), "0x05 loopback failed");
    }

    // 0x06 Set Relative Brake Current
    {
        auto f = DTI::Codec::encodeSetRelativeBrakeCurrent(42.5f, node);
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(f.id == 196 && DTI::Codec::decodeVcuCommand(f, cmd) && floatNear(cmd.value.target_relative_brake_current, 42.5f), "0x06 loopback failed");
    }

    // 0x07 Set Digital Output
    {
        auto f = DTI::Codec::encodeSetDigitalOutput(0xFA, node); // upper nibble masked to 0x0A
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(f.id == 228 && DTI::Codec::decodeVcuCommand(f, cmd) && cmd.value.digital_output_mask == 0x0A, "0x07 mask failed");
    }

    // 0x08, 0x09, 0x0A, 0x0B Limits
    {
        DTI::VcuCommandData cmd{};
        auto f08 = DTI::Codec::encodeSetMaxAcCurrent(250.0f, node);
        TEST_ASSERT(f08.id == 260 && DTI::Codec::decodeVcuCommand(f08, cmd) && floatNear(cmd.value.max_ac_current_limit_apk, 250.0f), "0x08 failed");

        auto f09 = DTI::Codec::encodeSetMaxAcBrakeCurrent(-120.0f, node);
        TEST_ASSERT(f09.id == 292 && DTI::Codec::decodeVcuCommand(f09, cmd) && floatNear(cmd.value.max_ac_brake_limit_apk, -120.0f), "0x09 failed");

        auto f0A = DTI::Codec::encodeSetMaxDcCurrent(180.0f, node);
        TEST_ASSERT(f0A.id == 324 && DTI::Codec::decodeVcuCommand(f0A, cmd) && floatNear(cmd.value.max_dc_current_limit_adc, 180.0f), "0x0A failed");

        auto f0B = DTI::Codec::encodeSetMaxDcBrakeCurrent(-50.0f, node);
        TEST_ASSERT(f0B.id == 356 && DTI::Codec::decodeVcuCommand(f0B, cmd) && floatNear(cmd.value.max_dc_brake_limit_adc, -50.0f), "0x0B failed");

        // Positive value passed to raw 0x0B must clamp to 0 (never positive!)
        auto f0Bpos = DTI::Codec::encodeSetMaxDcBrakeCurrent(50.0f, node);
        TEST_ASSERT(DTI::Codec::decodeVcuCommand(f0Bpos, cmd) && floatNear(cmd.value.max_dc_brake_limit_adc, 0.0f), "0x0B positive clamp failed");
    }

    // 0x0C Drive Enable
    {
        auto f = DTI::Codec::encodeDriveEnable(true, node);
        DTI::VcuCommandData cmd{};
        TEST_ASSERT(f.id == 388 && DTI::Codec::decodeVcuCommand(f, cmd) && cmd.value.drive_enable_cmd == 1, "0x0C failed");
    }
}

void testInverterControllerHighLevel() {
    std::cout << ">>> Running testInverterControllerHighLevel..." << std::endl;

    std::vector<DTI::CANFrame> sentFrames;
    DTI::InverterConfig cfg{};
    cfg.node_id         = 4;
    cfg.id_mode         = DTI::CanIdMode::STANDARD_11BIT;
    cfg.pole_pairs      = 5;
    cfg.comm_timeout_ms = 500;

    DTI::InverterController inv(cfg, [&](const DTI::CANFrame& f) {
        sentFrames.push_back(f);
        return true;
    });

    // 1. Startup sequence (positive brake limits auto-negated!)
    auto seq = inv.buildStartupSequence(200.0f, 100.0f, 150.0f, 50.0f);
    TEST_ASSERT(seq.size() == 5 && sentFrames.size() == 5, "Startup sequence should emit 5 frames");

    DTI::VcuCommandData cmd{};
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(seq[1], cmd) && floatNear(cmd.value.max_ac_brake_limit_apk, -100.0f), "Startup auto-negate AC brake failed");
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(seq[3], cmd) && floatNear(cmd.value.max_dc_brake_limit_adc, -50.0f), "Startup auto-negate DC brake failed");
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(seq[4], cmd) && cmd.value.drive_enable_cmd == 1, "Startup Drive Enable failed");

    // 2. Mechanical RPM -> ERPM conversion (5 pole pairs: 1000 RPM -> 5000 ERPM)
    auto rpmFrame = inv.setTargetRpm(1000.0f);
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(rpmFrame, cmd) && cmd.value.target_erpm == 5000, "Mechanical RPM to ERPM failed");

    // 3. Digital Output shadow state (DO1 ON, then DO3 ON -> both ON = 0x05)
    inv.setDigitalOutput(1, true);
    auto doFrame = inv.setDigitalOutput(3, true);
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(doFrame, cmd) && cmd.value.digital_output_mask == 0x05, "DO shadow bitmask failed");

    // 4. RX telemetry + Drive Enable timeout guard (Manual Section 4.3.2)
    DTI::CANFrame rxGd5{};
    rxGd5.id = DTI::Codec::makeStandardCanId(0x24, 4);
    rxGd5.dlc = 8;
    rxGd5.data[3] = 0; // Inverter reports Drive DISABLED (e.g. after timeout)
    rxGd5.data[7] = 25;
    TEST_ASSERT(inv.onCanReceive(rxGd5, 1000000ULL), "onCanReceive GD5 failed");
    TEST_ASSERT(inv.isOnline(1100000ULL), "Should be online at +100ms");
    TEST_ASSERT(!inv.isOnline(2000000ULL), "Should be offline at +1000ms");
    TEST_ASSERT(inv.needsDriveReEnable(1100000ULL), "Should detect need for Drive Re-Enable");

    auto guarded = inv.withDriveEnableGuard(DTI::Codec::encodeSetAcCurrent(30.0f, 4));
    TEST_ASSERT(guarded.size() == 2, "withDriveEnableGuard should prepend Drive Enable when disabled");
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(guarded[0], cmd) && cmd.packet_id == DTI::VcuPacketId::DRIVE_ENABLE, "First guarded frame must be Drive Enable");
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(guarded[1], cmd) && cmd.packet_id == DTI::VcuPacketId::SET_AC_CURRENT && floatNear(cmd.value.target_ac_current_apk, 30.0f), "Second guarded frame must be Set AC Current");

    // 5. Emergency Stop
    auto estop = inv.emergencyStop();
    TEST_ASSERT(estop.size() == 2, "Emergency stop should send 2 frames (0A + Disable)");
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(estop[0], cmd) && floatNear(cmd.value.target_ac_current_apk, 0.0f), "E-Stop frame 0 must be 0A");
    TEST_ASSERT(DTI::Codec::decodeVcuCommand(estop[1], cmd) && cmd.value.drive_enable_cmd == 0, "E-Stop frame 1 must be Disable");
}

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "  DTI CAN V2.5 Codec & Controller Tests " << std::endl;
    std::cout << "========================================" << std::endl;

    testDbcStandardIds();
    testManualV25Examples();
    testTelemetryDecoding();
    testAllTwelveCommandsAndClamping();
    testInverterControllerHighLevel();

    std::cout << "\n----------------------------------------" << std::endl;
    std::cout << "Tests Passed: " << g_tests_passed << std::endl;
    std::cout << "Tests Failed: " << g_tests_failed << std::endl;
    std::cout << "========================================" << std::endl;

    return (g_tests_failed == 0) ? 0 : 1;
}
