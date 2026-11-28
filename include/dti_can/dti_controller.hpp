#pragma once

#include "dti_codec.hpp"
#include "dti_receiver.hpp"
#include <functional>
#include <vector>

namespace DTI {

/**
 * @brief Configuration for InverterController
 */
struct InverterConfig {
    uint8_t   node_id{DEFAULT_NODE_ID};         // Inverter CAN Node ID (SID: 1..30, EID: 1..254)
    CanIdMode id_mode{DEFAULT_CAN_ID_MODE};     // Default: Standard 11-bit SID
    uint8_t   pole_pairs{1};                    // Motor pole pairs (for ERPM <-> mechanical RPM)
    uint64_t  comm_timeout_ms{500};             // Telemetry timeout for isOnline()
};

/**
 * @brief High-Level, Human-Friendly VCU Controller for DTI HV-500/HV-550/HV-850 Inverter
 *
 * Wraps low-level CAN encoding, decoding, operational clamping, sign conventions,
 * and DTI Manual V2.5 Section 4.3 Drive Enable flow into an intuitive API.
 *
 * Supports two VCU integration patterns:
 *  1. Direct frame-return style: call control methods and transmit the returned CANFrame(s).
 *  2. Callback style: pass a TxCallback in constructor / setTxCallback(), and control
 *     methods automatically transmit frames via the VCU CAN driver.
 */
class InverterController {
public:
    using TxCallback = std::function<bool(const CANFrame& frame)>;

    explicit InverterController(
        const InverterConfig& config = InverterConfig{},
        TxCallback txCallback = nullptr
    );

    // Non-copyable, non-movable (owns InverterReceiver with mutex)
    InverterController(const InverterController&) = delete;
    InverterController& operator=(const InverterController&) = delete;
    InverterController(InverterController&&) = delete;
    InverterController& operator=(InverterController&&) = delete;

    // ========================================================================
    // Configuration & Hardware Binding
    // ========================================================================

    void setTxCallback(TxCallback cb) { txCallback_ = std::move(cb); }
    const InverterConfig& getConfig() const { return config_; }

    // ========================================================================
    // CAN RX Entry Point (Call from VCU CAN RX handler / loop)
    // ========================================================================

    /**
     * @brief Feed an incoming CAN frame from the VCU bus into the controller.
     * @param frame Incoming CANFrame {id, dlc, data[8]}
     * @param timestamp_us Optional timestamp in microseconds (0 = steady_clock)
     * @return true if frame belonged to this inverter and was decoded
     */
    bool onCanReceive(const CANFrame& frame, uint64_t timestamp_us = 0);

    // ========================================================================
    // High-Level Lifecycle & Safety Flows (DTI Manual V2.5 Section 4.3)
    // ========================================================================

    /**
     * @brief Build (and optionally send) startup sequence:
     *        1. Set Max AC Current Limit (0x08)
     *        2. Set Max AC Brake Current Limit (0x09, auto-negated)
     *        3. Set Max DC Current Limit (0x0A)
     *        4. Set Max DC Brake Current Limit (0x0B, auto-negated)
     *        5. Enable Drive (0x0C = 1)
     */
    std::vector<CANFrame> buildStartupSequence(
        float maxAcApk,
        float maxAcBrakeApk,
        float maxDcAdc,
        float maxDcBrakeAdc
    );

    /**
     * @brief Enable Inverter Drive (0x0C = 1).
     * Must be sent before control commands and re-sent after any CAN timeout (Manual 4.3.2).
     */
    CANFrame enableDrive();

    /**
     * @brief Disable Inverter Drive (0x0C = 0).
     */
    CANFrame disableDrive();

    /**
     * @brief Emergency Stop: immediately commands 0 A AC current (0x01) and Disables Drive (0x0C = 0).
     */
    std::vector<CANFrame> emergencyStop();

    /**
     * @brief Returns true if VCU requested Drive Enable, inverter is online,
     *        and inverter currently reports Drive Disabled (e.g. after a CAN timeout).
     */
    bool needsDriveReEnable(uint64_t current_time_us = 0) const;

    /**
     * @brief Wrap a periodic control frame with automatic Drive Enable recovery (Manual 4.3.2).
     * If desired drive state is enabled and inverter reports disabled, prepends Drive Enable (0x0C = 1).
     */
    std::vector<CANFrame> withDriveEnableGuard(const CANFrame& controlFrame);

    // ========================================================================
    // High-Level Motion Control Commands (Must be sent periodically < timeout/2)
    // ========================================================================

    // Torque / AC Peak Current control (-850.0 ~ +850.0 Apk) -> 0x01
    CANFrame setAcCurrent(float currentApk);

    // Regenerative Brake AC Current (0.0 ~ +850.0 Apk, positive only) -> 0x02
    CANFrame setBrakeCurrent(float brakeApk);

    // Electrical Speed control (-100000 ~ +100000 ERPM) -> 0x03
    CANFrame setTargetErpm(int32_t erpm);

    // Mechanical Speed control (RPM, automatically multiplied by config_.pole_pairs) -> 0x03
    CANFrame setTargetRpm(float mechanicalRpm);

    // Motor Position hold (0.0 ~ 359.0 deg, encoder required) -> 0x04
    CANFrame setPositionDeg(float positionDeg);

    // Relative Torque / Throttle (-100.0% ~ +100.0%) -> 0x05
    CANFrame setThrottlePercent(float percent);

    // Relative Regenerative Brake (0.0% ~ 100.0%, positive only) -> 0x06
    CANFrame setBrakePercent(float percent);

    // ========================================================================
    // Digital Outputs (DO1..DO4) -> 0x07
    // ========================================================================

    // Set a single Digital Output channel (channel: 1..4) without changing other DOs
    CANFrame setDigitalOutput(uint8_t channel1To4, bool high);

    // Set all 4 Digital Outputs at once
    CANFrame setDigitalOutputs(bool do1, bool do2, bool do3, bool do4);

    // ========================================================================
    // Dynamic Protection Limits (BMS / Thermal Derating) -> 0x08..0x0B
    // ========================================================================

    // Max AC Drive Current (0.0 ~ 850.0 Apk) -> 0x08
    CANFrame setMaxAcCurrentLimit(float maxAcApk);

    // Max AC Brake Current (accepts positive magnitude e.g. 100A or negative -100A; sends negative [-850..0]) -> 0x09
    CANFrame setMaxAcBrakeCurrentLimit(float maxAcBrakeApk);

    // Max DC Discharge Current (0.0 ~ 850.0 Adc) -> 0x0A
    CANFrame setMaxDcCurrentLimit(float maxDcAdc);

    // Max DC Regen Charge Current (accepts positive magnitude e.g. 50A or negative -50A; sends negative [-850..0]) -> 0x0B
    CANFrame setMaxDcBrakeCurrentLimit(float maxDcBrakeAdc);

    // ========================================================================
    // Human-Friendly Telemetry & Status Getters
    // ========================================================================

    InverterState getState(uint64_t current_time_us = 0) const;
    bool          isOnline(uint64_t current_time_us = 0) const;
    bool          isDriveEnabled() const;
    bool          hasFault() const;
    FaultCode     getFaultCode() const;
    const char*   getFaultDescription() const;

    int32_t         getErpm() const;
    float           getMechanicalRpm() const;
    float           getDcVoltage() const;
    float           getAcCurrent() const;
    float           getDcCurrent() const;
    float           getControllerTemp() const;
    float           getMotorTemp() const;
    ControlMode     getControlMode() const;
    LimitFlags      getLimits() const;
    DigitalIOStatus getDigitalIO() const;

    // Access underlying receiver (e.g. to register onFault / onTelemetryUpdate callbacks)
    InverterReceiver& receiver() { return receiver_; }
    const InverterReceiver& receiver() const { return receiver_; }

private:
    InverterConfig   config_;
    InverterReceiver receiver_;
    TxCallback       txCallback_{nullptr};
    bool             desiredDriveEnabled_{false};
    uint8_t          digitalOutputShadow_{0};

    CANFrame emitFrame(const CANFrame& frame);
};

} // namespace DTI
