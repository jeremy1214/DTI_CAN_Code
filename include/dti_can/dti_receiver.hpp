#pragma once

#include "dti_codec.hpp"
#include <mutex>
#include <functional>

namespace DTI {

/**
 * @brief Thread-safe Inverter Telemetry Receiver & State Aggregator
 *
 * Aggregates all periodic telemetry broadcast packets from the DTI inverter into
 * a consolidated InverterState. Supports Standard 11-bit (SID) and Extended 29-bit (EID)
 * addressing, observer callbacks, and connection health monitoring.
 */
class InverterReceiver {
public:
    using TelemetryUpdateCallback = std::function<void(InverterPacketId pktId, const InverterState& state)>;
    using FaultCallback           = std::function<void(FaultCode fault, const char* desc)>;
    using FrameProcessedCallback  = std::function<void(const CANFrame& frame, bool decoded)>;

    explicit InverterReceiver(
        uint8_t filterNodeId = 0, // 0 = accept any valid node ID
        CanIdMode idMode = DEFAULT_CAN_ID_MODE
    );
    ~InverterReceiver() = default;

    // Non-copyable, non-movable (owns std::mutex)
    InverterReceiver(const InverterReceiver&) = delete;
    InverterReceiver& operator=(const InverterReceiver&) = delete;
    InverterReceiver(InverterReceiver&&) = delete;
    InverterReceiver& operator=(InverterReceiver&&) = delete;

    // ========================================================================
    // Frame Ingestion
    // ========================================================================

    /**
     * @brief Process an incoming CAN frame.
     * @param frame Raw CAN frame (id, dlc, data[8])
     * @param timestamp_us Optional timestamp in microseconds (0 = use steady_clock)
     * @return true if frame was recognized and decoded, false otherwise
     */
    bool processFrame(const CANFrame& frame, uint64_t timestamp_us = 0);

    /**
     * @brief Convenient helper to process raw CAN message fields.
     */
    bool processRaw(uint32_t canId, const uint8_t* data, uint8_t dlc, uint64_t timestamp_us = 0);

    // ========================================================================
    // State Access (Thread-Safe)
    // ========================================================================

    /**
     * @brief Retrieve a snapshot of the current inverter state.
     *        Automatically refreshes `is_connected` based on timeout_ms.
     */
    InverterState getState(uint64_t timeout_ms = 500, uint64_t current_time_us = 0) const;

    /**
     * @brief Reset all internal state fields to default.
     */
    void resetState();

    /**
     * @brief Check whether inverter telemetry is active within given timeout.
     * @param timeout_ms Timeout threshold in milliseconds (default 500 ms)
     * @param current_time_us Current system time in us (0 to use steady_clock)
     */
    bool isConnected(uint64_t timeout_ms = 500, uint64_t current_time_us = 0) const;

    /**
     * @brief Returns true if inverter is reporting any fault.
     */
    bool hasFault() const;

    /**
     * @brief Get active fault code.
     */
    FaultCode getFaultCode() const;

    /**
     * @brief Get / set filter node ID (0 means accepting all valid node IDs).
     */
    uint8_t getFilterNodeId() const;
    void setFilterNodeId(uint8_t nodeId);

    /**
     * @brief Get / set CAN ID addressing mode (SID vs EID).
     */
    CanIdMode getCanIdMode() const;
    void setCanIdMode(CanIdMode mode);

    // ========================================================================
    // Callbacks Registration (Thread-Safe)
    // ========================================================================
    void onTelemetryUpdate(TelemetryUpdateCallback cb);
    void onFault(FaultCallback cb);
    void onFrameProcessed(FrameProcessedCallback cb);

    static uint64_t getCurrentTimeUs();

private:
    mutable std::mutex      mutex_;
    uint8_t                 filterNodeId_{0};
    CanIdMode               idMode_{DEFAULT_CAN_ID_MODE};
    InverterState           state_{};
    FaultCode               lastFaultCode_{FaultCode::NONE};

    TelemetryUpdateCallback onTelemetryUpdate_{nullptr};
    FaultCallback           onFault_{nullptr};
    FrameProcessedCallback  onFrameProcessed_{nullptr};
};

} // namespace DTI
