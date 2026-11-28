#include "dti_can/dti_receiver.hpp"
#include <chrono>
#include <cstring>

namespace DTI {

InverterReceiver::InverterReceiver(uint8_t filterNodeId, CanIdMode idMode)
    : filterNodeId_(filterNodeId), idMode_(idMode) {
}

uint64_t InverterReceiver::getCurrentTimeUs() {
    auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

bool InverterReceiver::processRaw(uint32_t canId, const uint8_t* data, uint8_t dlc, uint64_t timestamp_us) {
    CANFrame frame{};
    frame.id  = canId;
    frame.dlc = dlc > 8 ? 8 : dlc;
    if (data && frame.dlc > 0) {
        std::memcpy(frame.data, data, frame.dlc);
    }
    return processFrame(frame, timestamp_us);
}

bool InverterReceiver::processFrame(const CANFrame& frame, uint64_t timestamp_us) {
    const uint64_t ts = (timestamp_us != 0) ? timestamp_us : getCurrentTimeUs();

    uint8_t filterNode = 0;
    CanIdMode mode = DEFAULT_CAN_ID_MODE;
    FrameProcessedCallback frameCb;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        filterNode = filterNodeId_;
        mode       = idMode_;
        frameCb    = onFrameProcessed_;
    }

    InverterPacketId pktId = InverterPacketId::UNKNOWN;
    uint8_t nodeId = 0;
    TelemetryPacket decodedPacket;

    bool decoded = Codec::decodeTelemetryFrame(frame, pktId, nodeId, decodedPacket, mode, ts);

    if (decoded) {
        if (filterNode != 0 && nodeId != filterNode) {
            if (frameCb) {
                frameCb(frame, false);
            }
            return false;
        }

        FaultCode newFault = FaultCode::NONE;
        bool faultChanged = false;
        InverterState stateSnapshot;
        FaultCallback faultCb;
        TelemetryUpdateCallback updateCb;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            state_.node_id = nodeId;
            state_.is_connected = true;
            state_.last_seen_timestamp_us = ts;

            switch (pktId) {
                case InverterPacketId::GENERAL_DATA_6: {
                    const auto& gd6 = std::get<GeneralData6>(decodedPacket);
                    state_.control_mode       = gd6.control_mode;
                    state_.target_iq_apk      = gd6.target_iq_apk;
                    state_.motor_position_deg = gd6.motor_position_deg;
                    state_.is_motor_still     = gd6.is_motor_still;
                    state_.pkt_time_gd6_us    = ts;
                    break;
                }
                case InverterPacketId::GENERAL_DATA_1: {
                    const auto& gd1 = std::get<GeneralData1>(decodedPacket);
                    state_.erpm               = gd1.real_erpm;
                    state_.duty_cycle_pct     = gd1.duty_cycle_pct;
                    state_.input_voltage_v    = gd1.input_voltage_v;
                    state_.pkt_time_gd1_us    = ts;
                    break;
                }
                case InverterPacketId::GENERAL_DATA_2: {
                    const auto& gd2 = std::get<GeneralData2>(decodedPacket);
                    state_.ac_current_apk     = gd2.ac_current_apk;
                    state_.dc_current_adc     = gd2.dc_current_adc;
                    state_.pkt_time_gd2_us    = ts;
                    break;
                }
                case InverterPacketId::GENERAL_DATA_3: {
                    const auto& gd3 = std::get<GeneralData3>(decodedPacket);
                    state_.controller_temp_c  = gd3.controller_temp_c;
                    state_.motor_temp_c       = gd3.motor_temp_c;
                    state_.fault_code         = gd3.fault_code;
                    state_.pkt_time_gd3_us    = ts;

                    if (state_.fault_code != lastFaultCode_) {
                        faultChanged = true;
                        newFault = state_.fault_code;
                        lastFaultCode_ = newFault;
                    }
                    break;
                }
                case InverterPacketId::GENERAL_DATA_4: {
                    const auto& gd4 = std::get<GeneralData4>(decodedPacket);
                    state_.id_current_apk     = gd4.id_current_apk;
                    state_.iq_current_apk     = gd4.iq_current_apk;
                    state_.pkt_time_gd4_us    = ts;
                    break;
                }
                case InverterPacketId::GENERAL_DATA_5: {
                    const auto& gd5 = std::get<GeneralData5>(decodedPacket);
                    state_.throttle_pct        = gd5.throttle_pct;
                    state_.brake_pct           = gd5.brake_pct;
                    state_.digital_ios         = gd5.digital_ios;
                    state_.io_status           = gd5.io_status;
                    state_.drive_enable_status = gd5.drive_enable_status;
                    state_.limit_status_bits   = gd5.limit_status_bits;
                    state_.limits              = gd5.limits;
                    state_.can_map_version     = gd5.can_map_version;
                    state_.pkt_time_gd5_us     = ts;
                    break;
                }
                case InverterPacketId::CONFIG_AVAIL_AC: {
                    const auto& ac = std::get<ConfigAvailAC>(decodedPacket);
                    state_.max_ac_configured_apk = ac.max_ac_configured_apk;
                    state_.max_ac_available_apk  = ac.max_ac_available_apk;
                    state_.min_ac_configured_apk = ac.min_ac_configured_apk;
                    state_.min_ac_available_apk  = ac.min_ac_available_apk;
                    state_.pkt_time_ac_us        = ts;
                    break;
                }
                case InverterPacketId::CONFIG_AVAIL_DC: {
                    const auto& dc = std::get<ConfigAvailDC>(decodedPacket);
                    state_.max_dc_configured_adc = dc.max_dc_configured_adc;
                    state_.max_dc_available_adc  = dc.max_dc_available_adc;
                    state_.min_dc_configured_adc = dc.min_dc_configured_adc;
                    state_.min_dc_available_adc  = dc.min_dc_available_adc;
                    state_.pkt_time_dc_us        = ts;
                    break;
                }
                default:
                    break;
            }

            stateSnapshot = state_;
            faultCb       = onFault_;
            updateCb      = onTelemetryUpdate_;
            frameCb       = onFrameProcessed_;
        }

        // Invoke callbacks outside lock to avoid deadlock
        if (faultChanged && faultCb) {
            faultCb(newFault, toString(newFault));
        }
        if (updateCb) {
            updateCb(pktId, stateSnapshot);
        }
    }

    if (frameCb) {
        frameCb(frame, decoded);
    }

    return decoded;
}

InverterState InverterReceiver::getState(uint64_t timeout_ms, uint64_t current_time_us) const {
    std::lock_guard<std::mutex> lock(mutex_);
    InverterState snapshot = state_;
    if (snapshot.last_seen_timestamp_us == 0) {
        snapshot.is_connected = false;
    } else if (timeout_ms > 0) {
        uint64_t now_us = (current_time_us != 0) ? current_time_us : getCurrentTimeUs();
        uint64_t diff_us = (now_us > snapshot.last_seen_timestamp_us) ? (now_us - snapshot.last_seen_timestamp_us) : 0;
        snapshot.is_connected = (diff_us <= timeout_ms * 1000ULL);
    }
    return snapshot;
}

void InverterReceiver::resetState() {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = InverterState{};
    lastFaultCode_ = FaultCode::NONE;
}

bool InverterReceiver::isConnected(uint64_t timeout_ms, uint64_t current_time_us) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!state_.is_connected || state_.last_seen_timestamp_us == 0) {
        return false;
    }

    uint64_t now_us = (current_time_us != 0) ? current_time_us : getCurrentTimeUs();
    uint64_t diff_us = (now_us > state_.last_seen_timestamp_us) ? (now_us - state_.last_seen_timestamp_us) : 0;
    return diff_us <= (timeout_ms * 1000ULL);
}

bool InverterReceiver::hasFault() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.fault_code != FaultCode::NONE;
}

FaultCode InverterReceiver::getFaultCode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.fault_code;
}

uint8_t InverterReceiver::getFilterNodeId() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filterNodeId_;
}

void InverterReceiver::setFilterNodeId(uint8_t nodeId) {
    std::lock_guard<std::mutex> lock(mutex_);
    filterNodeId_ = nodeId;
}

CanIdMode InverterReceiver::getCanIdMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return idMode_;
}

void InverterReceiver::setCanIdMode(CanIdMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    idMode_ = mode;
}

void InverterReceiver::onTelemetryUpdate(TelemetryUpdateCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    onTelemetryUpdate_ = std::move(cb);
}

void InverterReceiver::onFault(FaultCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    onFault_ = std::move(cb);
}

void InverterReceiver::onFrameProcessed(FrameProcessedCallback cb) {
    std::lock_guard<std::mutex> lock(mutex_);
    onFrameProcessed_ = std::move(cb);
}

} // namespace DTI
