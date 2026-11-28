#include "dti_can/dti_codec.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace DTI {

namespace {

inline float clampSafeFloat(float value, float minVal, float maxVal) {
    if (!std::isfinite(value)) {
        return 0.0f;
    }
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

inline int32_t clampInt32(int32_t value, int32_t minVal, int32_t maxVal) {
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

inline CANFrame makeEmptyCommandFrame(VcuPacketId pktId, uint8_t nodeId, CanIdMode mode) {
    CANFrame f{};
    f.id  = Codec::makeCanId(static_cast<uint8_t>(pktId), nodeId, mode);
    f.dlc = STANDARD_FRAME_DLC;
    std::memset(f.data, UNUSED_BYTE_FILL, sizeof(f.data));
    return f;
}

} // namespace

bool Codec::extractPacketAndNodeId(
    uint32_t canId,
    uint8_t& outPacketId,
    uint8_t& outNodeId,
    CanIdMode mode
) {
    if (mode == CanIdMode::STANDARD_11BIT) {
        // 11-bit Standard CAN ID: bits 10..5 = Packet ID (6 bits), bits 4..0 = Node ID (5 bits)
        if (canId > SID_MAX_CAN_ID) {
            return false;
        }
        outPacketId = static_cast<uint8_t>((canId >> SID_PACKET_ID_SHIFT) & SID_PACKET_ID_MASK);
        outNodeId   = static_cast<uint8_t>(canId & SID_NODE_ID_MASK);
        // Manual Section 2.3.1: Messages with node ID 0 are rejected (valid: 1..30, broadcast: 31)
        return outNodeId != 0;
    }

    // 29-bit Extended CAN ID: bits 28..8 = Packet ID, bits 7..0 = Node ID
    outPacketId = static_cast<uint8_t>((canId >> EID_PACKET_ID_SHIFT) & EID_PACKET_ID_MASK);
    outNodeId   = static_cast<uint8_t>(canId & EID_NODE_ID_MASK);
    // Manual Section 2.3.2: Messages with node ID 0 are rejected (valid: 1..254, broadcast: 255)
    return outNodeId != 0;
}

bool Codec::decodeGeneralData6(const uint8_t* data, uint8_t dlc, GeneralData6& out) {
    if (!data || dlc < 6) return false;

    // Byte 0: Control Mode
    out.control_mode = static_cast<ControlMode>(data[0]);

    // Bytes 1-2: Target Iq (int16 BE, Scale: 10, Apk)
    int16_t target_iq_raw = readInt16BE(&data[1]);
    out.target_iq_apk = static_cast<float>(target_iq_raw) / 10.0f;

    // Bytes 3-4: Motor Position (uint16 BE, Scale: 10, degree)
    uint16_t motor_pos_raw = readUint16BE(&data[3]);
    out.motor_position_deg = static_cast<float>(motor_pos_raw) / 10.0f;

    // Byte 5: isMotorStill (1: Still, 0: Rotating)
    out.is_motor_still = (data[5] != 0) ? MotorStillState::STILL : MotorStillState::ROTATING;

    // Bytes 6-7: Reserved
    out.reserved = (dlc >= 8) ? readUint16BE(&data[6]) : 0xFFFF;
    return true;
}

bool Codec::decodeGeneralData1(const uint8_t* data, uint8_t dlc, GeneralData1& out) {
    if (!data || dlc < 8) return false;

    // Bytes 0-3: Real ERPM (int32 BE, Scale: 1, RPM)
    out.real_erpm = readInt32BE(&data[0]);

    // Bytes 4-5: Duty Cycle (int16 BE, Scale: 10, %)
    int16_t duty_raw = readInt16BE(&data[4]);
    out.duty_cycle_pct = static_cast<float>(duty_raw) / 10.0f;

    // Bytes 6-7: Input Voltage (int16 BE, Scale: 1, V)
    int16_t volt_raw = readInt16BE(&data[6]);
    out.input_voltage_v = static_cast<float>(volt_raw);

    return true;
}

bool Codec::decodeGeneralData2(const uint8_t* data, uint8_t dlc, GeneralData2& out) {
    if (!data || dlc < 4) return false;

    // Bytes 0-1: AC Current (int16 BE, Scale: 10, Apk)
    int16_t ac_raw = readInt16BE(&data[0]);
    out.ac_current_apk = static_cast<float>(ac_raw) / 10.0f;

    // Bytes 2-3: DC Current (int16 BE, Scale: 10, Adc)
    int16_t dc_raw = readInt16BE(&data[2]);
    out.dc_current_adc = static_cast<float>(dc_raw) / 10.0f;

    // Bytes 4-7: Reserved (uint32)
    out.reserved = (dlc >= 8) ? readUint32BE(&data[4]) : 0xFFFFFFFF;
    return true;
}

bool Codec::decodeGeneralData3(const uint8_t* data, uint8_t dlc, GeneralData3& out) {
    if (!data || dlc < 5) return false;

    // Bytes 0-1: Controller Temp (int16 BE, Scale: 10, °C)
    int16_t ctrl_temp_raw = readInt16BE(&data[0]);
    out.controller_temp_c = static_cast<float>(ctrl_temp_raw) / 10.0f;

    // Bytes 2-3: Motor Temp (int16 BE, Scale: 10, °C)
    int16_t motor_temp_raw = readInt16BE(&data[2]);
    out.motor_temp_c = static_cast<float>(motor_temp_raw) / 10.0f;

    // Byte 4: Fault Code
    out.fault_code = static_cast<FaultCode>(data[4]);

    // Bytes 5-7: Reserved (uint24)
    out.reserved = (dlc >= 8) ? readUint24BE(&data[5]) : 0xFFFFFF;
    return true;
}

bool Codec::decodeGeneralData4(const uint8_t* data, uint8_t dlc, GeneralData4& out) {
    if (!data || dlc < 8) return false;

    // Bytes 0-3: Id Current (int32 BE, Scale: 100, Apk)
    int32_t id_raw = readInt32BE(&data[0]);
    out.id_current_apk = static_cast<float>(id_raw) / 100.0f;

    // Bytes 4-7: Iq Current (int32 BE, Scale: 100, Apk)
    int32_t iq_raw = readInt32BE(&data[4]);
    out.iq_current_apk = static_cast<float>(iq_raw) / 100.0f;

    return true;
}

bool Codec::decodeGeneralData5(const uint8_t* data, uint8_t dlc, GeneralData5& out) {
    if (!data || dlc < 8) return false;

    // Byte 0: Throttle Signal (int8, Scale: 1, %)
    out.throttle_pct = static_cast<int8_t>(data[0]);

    // Byte 1: Brake Signal (int8, Scale: 1, %)
    out.brake_pct = static_cast<int8_t>(data[1]);

    // Byte 2: Digital IOs (bits 0..3 = DI1..DI4, bits 4..7 = DO1..DO4)
    out.digital_ios = data[2];
    out.io_status   = DigitalIOStatus::fromByte(data[2]);

    // Byte 3: Drive Enable Status (1: Driven, 0: Disabled)
    out.drive_enable_status = (data[3] == 1) ? DriveEnableState::ENABLED : DriveEnableState::DISABLED;

    // Bytes 4-5: Limit Status Bits (Manual V2.5 Pages 14-15 & DBC BO_ 1156)
    // Byte 4 holds bits 32..39 (bit 0..7), Byte 5 holds bits 40..42 (bit 8..10)
    out.limit_status_bits = static_cast<uint16_t>(data[4]) |
                            (static_cast<uint16_t>(data[5] & 0x07u) << 8);
    out.limits = LimitFlags::fromBytes(data[4], data[5]);

    // Byte 6: Reserved
    // Byte 7: CAN Map Version (e.g. 25 -> V2.5)
    out.can_map_version = data[7];

    return true;
}

bool Codec::decodeConfigAvailAC(const uint8_t* data, uint8_t dlc, ConfigAvailAC& out) {
    if (!data || dlc < 8) return false;

    out.max_ac_configured_apk = static_cast<float>(readInt16BE(&data[0])) / 10.0f;
    out.max_ac_available_apk  = static_cast<float>(readInt16BE(&data[2])) / 10.0f;
    out.min_ac_configured_apk = static_cast<float>(readInt16BE(&data[4])) / 10.0f;
    out.min_ac_available_apk  = static_cast<float>(readInt16BE(&data[6])) / 10.0f;

    return true;
}

bool Codec::decodeConfigAvailDC(const uint8_t* data, uint8_t dlc, ConfigAvailDC& out) {
    if (!data || dlc < 8) return false;

    out.max_dc_configured_adc = static_cast<float>(readInt16BE(&data[0])) / 10.0f;
    out.max_dc_available_adc  = static_cast<float>(readInt16BE(&data[2])) / 10.0f;
    out.min_dc_configured_adc = static_cast<float>(readInt16BE(&data[4])) / 10.0f;
    out.min_dc_available_adc  = static_cast<float>(readInt16BE(&data[6])) / 10.0f;

    return true;
}

bool Codec::decodeTelemetryFrame(
    const CANFrame& frame,
    InverterPacketId& outPacketId,
    uint8_t& outNodeId,
    TelemetryPacket& outPacket,
    CanIdMode mode,
    uint64_t timestamp_us
) {
    uint8_t pktIdRaw = 0;
    if (!extractPacketAndNodeId(frame.id, pktIdRaw, outNodeId, mode)) {
        outPacketId = InverterPacketId::UNKNOWN;
        return false;
    }

    outPacketId = static_cast<InverterPacketId>(pktIdRaw);

    switch (outPacketId) {
        case InverterPacketId::GENERAL_DATA_6: {
            GeneralData6 gd6{};
            gd6.timestamp_us = timestamp_us;
            if (decodeGeneralData6(frame.data, frame.dlc, gd6)) {
                outPacket = gd6;
                return true;
            }
            break;
        }
        case InverterPacketId::GENERAL_DATA_1: {
            GeneralData1 gd1{};
            gd1.timestamp_us = timestamp_us;
            if (decodeGeneralData1(frame.data, frame.dlc, gd1)) {
                outPacket = gd1;
                return true;
            }
            break;
        }
        case InverterPacketId::GENERAL_DATA_2: {
            GeneralData2 gd2{};
            gd2.timestamp_us = timestamp_us;
            if (decodeGeneralData2(frame.data, frame.dlc, gd2)) {
                outPacket = gd2;
                return true;
            }
            break;
        }
        case InverterPacketId::GENERAL_DATA_3: {
            GeneralData3 gd3{};
            gd3.timestamp_us = timestamp_us;
            if (decodeGeneralData3(frame.data, frame.dlc, gd3)) {
                outPacket = gd3;
                return true;
            }
            break;
        }
        case InverterPacketId::GENERAL_DATA_4: {
            GeneralData4 gd4{};
            gd4.timestamp_us = timestamp_us;
            if (decodeGeneralData4(frame.data, frame.dlc, gd4)) {
                outPacket = gd4;
                return true;
            }
            break;
        }
        case InverterPacketId::GENERAL_DATA_5: {
            GeneralData5 gd5{};
            gd5.timestamp_us = timestamp_us;
            if (decodeGeneralData5(frame.data, frame.dlc, gd5)) {
                outPacket = gd5;
                return true;
            }
            break;
        }
        case InverterPacketId::CONFIG_AVAIL_AC: {
            ConfigAvailAC ac{};
            ac.timestamp_us = timestamp_us;
            if (decodeConfigAvailAC(frame.data, frame.dlc, ac)) {
                outPacket = ac;
                return true;
            }
            break;
        }
        case InverterPacketId::CONFIG_AVAIL_DC: {
            ConfigAvailDC dc{};
            dc.timestamp_us = timestamp_us;
            if (decodeConfigAvailDC(frame.data, frame.dlc, dc)) {
                outPacket = dc;
                return true;
            }
            break;
        }
        default:
            break;
    }

    outPacketId = InverterPacketId::UNKNOWN;
    return false;
}

// ============================================================================
// VCU Command Encoders (Manual V2.5 Table 10)
// ============================================================================

CANFrame Codec::encodeSetAcCurrent(float currentApk, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_AC_CURRENT, nodeId, mode);
    float clamped = clampSafeFloat(currentApk, MIN_AC_CURRENT_APK, MAX_AC_CURRENT_APK);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetBrakeCurrent(float brakeApk, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_BRAKE_CURRENT, nodeId, mode);
    float clamped = clampSafeFloat(brakeApk, MIN_BRAKE_CURRENT_APK, MAX_BRAKE_CURRENT_APK);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetErpm(int32_t erpm, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_ERPM, nodeId, mode);
    int32_t clamped = clampInt32(erpm, MIN_TARGET_ERPM, MAX_TARGET_ERPM);
    writeInt32BE(&f.data[0], clamped);
    return f;
}

CANFrame Codec::encodeSetPosition(float positionDeg, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_POSITION, nodeId, mode);
    float clamped = clampSafeFloat(positionDeg, MIN_POSITION_DEG, MAX_POSITION_DEG);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetRelativeCurrent(float percent, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_RELATIVE_CURRENT, nodeId, mode);
    float clamped = clampSafeFloat(percent, MIN_REL_CURRENT_PCT, MAX_REL_CURRENT_PCT);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetRelativeBrakeCurrent(float percent, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_RELATIVE_BRAKE_CURRENT, nodeId, mode);
    float clamped = clampSafeFloat(percent, MIN_REL_BRAKE_PCT, MAX_REL_BRAKE_PCT);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetDigitalOutput(uint8_t doBitmask, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_DIGITAL_OUTPUT, nodeId, mode);
    f.data[0] = static_cast<uint8_t>(doBitmask & 0x0Fu);
    return f;
}

CANFrame Codec::encodeSetMaxAcCurrent(float maxAcApk, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_MAX_AC_CURRENT, nodeId, mode);
    float clamped = clampSafeFloat(maxAcApk, MIN_MAX_DRIVE_CURRENT_A, MAX_MAX_DRIVE_CURRENT_A);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetMaxAcBrakeCurrent(float maxAcBrakeApk, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_MAX_AC_BRAKE_CURRENT, nodeId, mode);
    // Manual Page 24: only negative currents [-850..0] are accepted
    float clamped = clampSafeFloat(maxAcBrakeApk, MIN_MAX_BRAKE_CURRENT_A, MAX_MAX_BRAKE_CURRENT_A);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetMaxDcCurrent(float maxDcAdc, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_MAX_DC_CURRENT, nodeId, mode);
    float clamped = clampSafeFloat(maxDcAdc, MIN_MAX_DRIVE_CURRENT_A, MAX_MAX_DRIVE_CURRENT_A);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeSetMaxDcBrakeCurrent(float maxDcBrakeAdc, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::SET_MAX_DC_BRAKE_CURRENT, nodeId, mode);
    // Manual Page 25: only negative currents [-850..0] are accepted
    float clamped = clampSafeFloat(maxDcBrakeAdc, MIN_MAX_BRAKE_CURRENT_A, MAX_MAX_BRAKE_CURRENT_A);
    int16_t raw = static_cast<int16_t>(std::lround(clamped * 10.0f));
    writeInt16BE(&f.data[0], raw);
    return f;
}

CANFrame Codec::encodeDriveEnable(bool enable, uint8_t nodeId, CanIdMode mode) {
    CANFrame f = makeEmptyCommandFrame(VcuPacketId::DRIVE_ENABLE, nodeId, mode);
    f.data[0] = enable ? 1u : 0u;
    return f;
}

bool Codec::decodeVcuCommand(const CANFrame& frame, VcuCommandData& outCmd, CanIdMode mode) {
    uint8_t pktIdRaw = 0;
    uint8_t nodeId   = 0;
    if (!extractPacketAndNodeId(frame.id, pktIdRaw, nodeId, mode)) {
        return false;
    }

    outCmd.packet_id = static_cast<VcuPacketId>(pktIdRaw);
    outCmd.node_id   = nodeId;

    switch (outCmd.packet_id) {
        case VcuPacketId::SET_AC_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.target_ac_current_apk = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_BRAKE_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.target_brake_current_apk = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_ERPM:
            if (frame.dlc < 4) return false;
            outCmd.value.target_erpm = readInt32BE(&frame.data[0]);
            return true;
        case VcuPacketId::SET_POSITION:
            if (frame.dlc < 2) return false;
            outCmd.value.target_position_deg = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_RELATIVE_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.target_relative_current = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_RELATIVE_BRAKE_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.target_relative_brake_current = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_DIGITAL_OUTPUT:
            if (frame.dlc < 1) return false;
            outCmd.value.digital_output_mask = static_cast<uint8_t>(frame.data[0] & 0x0Fu);
            return true;
        case VcuPacketId::SET_MAX_AC_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.max_ac_current_limit_apk = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_MAX_AC_BRAKE_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.max_ac_brake_limit_apk = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_MAX_DC_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.max_dc_current_limit_adc = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::SET_MAX_DC_BRAKE_CURRENT:
            if (frame.dlc < 2) return false;
            outCmd.value.max_dc_brake_limit_adc = static_cast<float>(readInt16BE(&frame.data[0])) / 10.0f;
            return true;
        case VcuPacketId::DRIVE_ENABLE:
            if (frame.dlc < 1) return false;
            outCmd.value.drive_enable_cmd = frame.data[0];
            return true;
        default:
            return false;
    }
}

} // namespace DTI
