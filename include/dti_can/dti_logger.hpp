#pragma once

#include "dti_types.hpp"
#include <string>
#include <fstream>
#include <mutex>

namespace DTI {

/**
 * @brief Telemetry and CAN Frame Logger (Optional PC/Linux utility)
 *
 * Supports:
 * 1. Telemetry State CSV logging (engineering units: RPM, V, A, deg, °C, etc.)
 * 2. Raw CAN Frame CSV logging (ID, DLC, raw bytes, timestamp, packet description)
 * 3. Real-time Console Monitor formatting
 */
class Logger {
public:
    enum class LogMode {
        TELEMETRY_CSV,  // Logs aggregated physical state variables
        RAW_CAN_CSV,    // Logs raw CAN frames with hex bytes and packet names
        BOTH            // Logs both formats into separate files
    };

    Logger();
    ~Logger();

    // Non-copyable, non-movable (owns std::mutex)
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;
    Logger(Logger&&) = delete;
    Logger& operator=(Logger&&) = delete;

    // ========================================================================
    // File Management
    // ========================================================================

    bool start(const std::string& baseFilePath, LogMode mode = LogMode::TELEMETRY_CSV, bool autoFlush = true);
    void stop();
    bool isRunning() const;

    // ========================================================================
    // Logging Functions
    // ========================================================================

    void logState(const InverterState& state);
    void logRawFrame(
        const CANFrame& frame,
        uint64_t timestamp_us = 0,
        CanIdMode mode = DEFAULT_CAN_ID_MODE
    );
    void flush();

    // ========================================================================
    // Real-time Console Dashboard Display
    // ========================================================================

    static std::string formatDashboard(const InverterState& state);
    static void printDashboard(const InverterState& state, bool clearScreen = false);

private:
    mutable std::mutex mutex_;
    bool               isRunning_{false};
    bool               autoFlush_{true};
    LogMode            mode_{LogMode::TELEMETRY_CSV};
    std::ofstream      telemetryFile_;
    std::ofstream      rawCanFile_;
    uint64_t           startEpochUs_{0};

    void stopUnlocked();
    void writeTelemetryHeader();
    void writeRawCanHeader();
};

} // namespace DTI
