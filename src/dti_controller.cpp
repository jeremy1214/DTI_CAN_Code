#include "dti_can/dti_controller.hpp"
#include <cmath>

namespace DTI {

InverterController::InverterController(const InverterConfig& config, TxCallback txCallback)
    : config_(config)
    , receiver_(config.node_id, config.id_mode)
    , txCallback_(std::move(txCallback)) {
    if (config_.pole_pairs == 0) {
        config_.pole_pairs = 1;
    }
}

CANFrame InverterController::emitFrame(const CANFrame& frame) {
    if (txCallback_) {
        txCallback_(frame);
    }
    return frame;
}

bool InverterController::onCanReceive(const CANFrame& frame, uint64_t timestamp_us) {
    return receiver_.processFrame(frame, timestamp_us);
}

std::vector<CANFrame> InverterController::buildStartupSequence(
    float maxAcApk,
    float maxAcBrakeApk,
    float maxDcAdc,
    float maxDcBrakeAdc
) {
    std::vector<CANFrame> seq;
    seq.reserve(5);
    seq.push_back(setMaxAcCurrentLimit(maxAcApk));
    seq.push_back(setMaxAcBrakeCurrentLimit(maxAcBrakeApk));
    seq.push_back(setMaxDcCurrentLimit(maxDcAdc));
    seq.push_back(setMaxDcBrakeCurrentLimit(maxDcBrakeAdc));
    seq.push_back(enableDrive());
    return seq;
}

CANFrame InverterController::enableDrive() {
    desiredDriveEnabled_ = true;
    return emitFrame(Codec::encodeDriveEnable(true, config_.node_id, config_.id_mode));
}

CANFrame InverterController::disableDrive() {
    desiredDriveEnabled_ = false;
    return emitFrame(Codec::encodeDriveEnable(false, config_.node_id, config_.id_mode));
}

std::vector<CANFrame> InverterController::emergencyStop() {
    desiredDriveEnabled_ = false;
    std::vector<CANFrame> seq;
    seq.reserve(2);
    seq.push_back(emitFrame(Codec::encodeSetAcCurrent(0.0f, config_.node_id, config_.id_mode)));
    seq.push_back(emitFrame(Codec::encodeDriveEnable(false, config_.node_id, config_.id_mode)));
    return seq;
}

bool InverterController::needsDriveReEnable(uint64_t current_time_us) const {
    if (!desiredDriveEnabled_) {
        return false;
    }
    InverterState st = receiver_.getState(config_.comm_timeout_ms, current_time_us);
    return st.is_connected && (st.drive_enable_status == DriveEnableState::DISABLED);
}

std::vector<CANFrame> InverterController::withDriveEnableGuard(const CANFrame& controlFrame) {
    std::vector<CANFrame> frames;
    frames.reserve(2);
    if (desiredDriveEnabled_ && !isDriveEnabled()) {
        frames.push_back(emitFrame(Codec::encodeDriveEnable(true, config_.node_id, config_.id_mode)));
    }
    frames.push_back(emitFrame(controlFrame));
    return frames;
}

CANFrame InverterController::setAcCurrent(float currentApk) {
    return emitFrame(Codec::encodeSetAcCurrent(currentApk, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setBrakeCurrent(float brakeApk) {
    return emitFrame(Codec::encodeSetBrakeCurrent(brakeApk, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setTargetErpm(int32_t erpm) {
    return emitFrame(Codec::encodeSetErpm(erpm, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setTargetRpm(float mechanicalRpm) {
    int32_t erpm = static_cast<int32_t>(std::lround(mechanicalRpm * static_cast<float>(config_.pole_pairs)));
    return setTargetErpm(erpm);
}

CANFrame InverterController::setPositionDeg(float positionDeg) {
    return emitFrame(Codec::encodeSetPosition(positionDeg, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setThrottlePercent(float percent) {
    return emitFrame(Codec::encodeSetRelativeCurrent(percent, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setBrakePercent(float percent) {
    return emitFrame(Codec::encodeSetRelativeBrakeCurrent(percent, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setDigitalOutput(uint8_t channel1To4, bool high) {
    if (channel1To4 >= 1 && channel1To4 <= 4) {
        uint8_t bit = static_cast<uint8_t>(1u << (channel1To4 - 1));
        if (high) {
            digitalOutputShadow_ |= bit;
        } else {
            digitalOutputShadow_ &= static_cast<uint8_t>(~bit);
        }
    }
    return emitFrame(Codec::encodeSetDigitalOutput(digitalOutputShadow_, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setDigitalOutputs(bool do1, bool do2, bool do3, bool do4) {
    digitalOutputShadow_ =
        (do1 ? (1u << 0) : 0u) |
        (do2 ? (1u << 1) : 0u) |
        (do3 ? (1u << 2) : 0u) |
        (do4 ? (1u << 3) : 0u);
    return emitFrame(Codec::encodeSetDigitalOutput(digitalOutputShadow_, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setMaxAcCurrentLimit(float maxAcApk) {
    return emitFrame(Codec::encodeSetMaxAcCurrent(maxAcApk, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setMaxAcBrakeCurrentLimit(float maxAcBrakeApk) {
    // DTI Manual Page 24: only negative currents [-850..0] are accepted.
    // Auto-negate magnitude so caller cannot accidentally trigger CAN_CMD_ERR (0x09).
    float negativeVal = std::isfinite(maxAcBrakeApk) ? -std::fabs(maxAcBrakeApk) : 0.0f;
    return emitFrame(Codec::encodeSetMaxAcBrakeCurrent(negativeVal, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setMaxDcCurrentLimit(float maxDcAdc) {
    return emitFrame(Codec::encodeSetMaxDcCurrent(maxDcAdc, config_.node_id, config_.id_mode));
}

CANFrame InverterController::setMaxDcBrakeCurrentLimit(float maxDcBrakeAdc) {
    // DTI Manual Page 25: only negative currents [-850..0] are accepted.
    // Auto-negate magnitude so caller cannot accidentally trigger CAN_CMD_ERR (0x09).
    float negativeVal = std::isfinite(maxDcBrakeAdc) ? -std::fabs(maxDcBrakeAdc) : 0.0f;
    return emitFrame(Codec::encodeSetMaxDcBrakeCurrent(negativeVal, config_.node_id, config_.id_mode));
}

InverterState InverterController::getState(uint64_t current_time_us) const {
    return receiver_.getState(config_.comm_timeout_ms, current_time_us);
}

bool InverterController::isOnline(uint64_t current_time_us) const {
    return receiver_.isConnected(config_.comm_timeout_ms, current_time_us);
}

bool InverterController::isDriveEnabled() const {
    return receiver_.getState(config_.comm_timeout_ms).drive_enable_status == DriveEnableState::ENABLED;
}

bool InverterController::hasFault() const {
    return receiver_.hasFault();
}

FaultCode InverterController::getFaultCode() const {
    return receiver_.getFaultCode();
}

const char* InverterController::getFaultDescription() const {
    return toString(receiver_.getFaultCode());
}

int32_t InverterController::getErpm() const {
    return receiver_.getState(config_.comm_timeout_ms).erpm;
}

float InverterController::getMechanicalRpm() const {
    return static_cast<float>(getErpm()) / static_cast<float>(config_.pole_pairs);
}

float InverterController::getDcVoltage() const {
    return receiver_.getState(config_.comm_timeout_ms).input_voltage_v;
}

float InverterController::getAcCurrent() const {
    return receiver_.getState(config_.comm_timeout_ms).ac_current_apk;
}

float InverterController::getDcCurrent() const {
    return receiver_.getState(config_.comm_timeout_ms).dc_current_adc;
}

float InverterController::getControllerTemp() const {
    return receiver_.getState(config_.comm_timeout_ms).controller_temp_c;
}

float InverterController::getMotorTemp() const {
    return receiver_.getState(config_.comm_timeout_ms).motor_temp_c;
}

ControlMode InverterController::getControlMode() const {
    return receiver_.getState(config_.comm_timeout_ms).control_mode;
}

LimitFlags InverterController::getLimits() const {
    return receiver_.getState(config_.comm_timeout_ms).limits;
}

DigitalIOStatus InverterController::getDigitalIO() const {
    return receiver_.getState(config_.comm_timeout_ms).io_status;
}

} // namespace DTI
