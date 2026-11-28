#include "dti_can/dti_can.hpp"
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>

static void printTxFrame(const DTI::CANFrame& f, const char* label) {
    std::cout << " [VCU TX] " << std::left << std::setw(32) << label << std::right
              << " | ID: 0x" << std::hex << std::uppercase << std::setw(3) << std::setfill('0') << f.id
              << " | DLC: " << std::dec << static_cast<int>(f.dlc) << " | Data:";
    for (uint8_t i = 0; i < f.dlc; ++i) {
        std::cout << " " << std::hex << std::uppercase << std::setw(2) << std::setfill('0')
                  << static_cast<int>(f.data[i]);
    }
    std::cout << std::dec << std::setfill(' ') << std::endl;
}

/**
 * @brief Demonstration showing how a VCU main program controls a DTI HV-500 Inverter
 *        using DTI::InverterController without needing to know low-level CAN details.
 */
int main() {
    std::cout << "================================================================" << std::endl;
    std::cout << "   DTI HV-500 Inverter VCU Integration Demo (Standard 11-bit)   " << std::endl;
    std::cout << "================================================================\n" << std::endl;

    // 1. Configure Inverter (Node ID 4, 11-bit SID matching hv500_can2_map_v25_SID.dbc)
    DTI::InverterConfig cfg{};
    cfg.node_id         = 4;
    cfg.id_mode         = DTI::CanIdMode::STANDARD_11BIT;
    cfg.pole_pairs      = 5;   // e.g. 5 pole-pair PMSM motor
    cfg.comm_timeout_ms = 500;

    // Bind VCU's hardware CAN TX function (only accepts struct CANFrame {id, dlc, data[8]})
    DTI::InverterController inverter(cfg, [](const DTI::CANFrame& txFrame) {
        // In real VCU firmware, call your CAN driver here: canBusSend(txFrame);
        uint8_t pktId = 0, nodeId = 0;
        DTI::Codec::extractPacketAndNodeId(txFrame.id, pktId, nodeId);
        printTxFrame(txFrame, DTI::toString(static_cast<DTI::VcuPacketId>(pktId)));
        return true;
    });

    // Optional fault callback
    inverter.receiver().onFault([](DTI::FaultCode fault, const char* desc) {
        std::cout << "[ALERT] Inverter Fault: " << desc << " (0x"
                  << std::hex << static_cast<int>(fault) << std::dec << ")" << std::endl;
    });

    // 2. Startup Sequence: set BMS/motor limits + Drive Enable (Manual Section 4.3.2)
    std::cout << "--- Step 1: VCU Startup Sequence (Limits + Drive Enable) ---" << std::endl;
    inverter.buildStartupSequence(
        200.0f, // Max AC drive current: 200 Apk
        100.0f, // Max AC brake current: auto-converted to -100 Apk
        150.0f, // Max DC discharge current: 150 Adc
        50.0f   // Max DC regen charge current: auto-converted to -50 Adc
    );

    // 3. Simulate receiving telemetry CAN frames from Inverter (Node 4, Standard 11-bit IDs)
    std::cout << "\n--- Step 2: Simulated Inverter Telemetry RX (11-bit SID) ---" << std::endl;
    {
        // 0x20 General Data 1 (ID = 0x404 = 1028): 15000 ERPM (= 3000 RPM), 45.0% Duty, 380 V
        DTI::CANFrame gd1{DTI::Codec::makeStandardCanId(0x20, 4), 8, {0}};
        DTI::Codec::writeInt32BE(&gd1.data[0], 15000);
        DTI::Codec::writeInt16BE(&gd1.data[4], 450);
        DTI::Codec::writeInt16BE(&gd1.data[6], 380);
        inverter.onCanReceive(gd1);

        // 0x21 General Data 2 (ID = 0x424 = 1060): 80.5 Apk AC, 40.2 Adc DC
        DTI::CANFrame gd2{DTI::Codec::makeStandardCanId(0x21, 4), 8, {0}};
        DTI::Codec::writeInt16BE(&gd2.data[0], 805);
        DTI::Codec::writeInt16BE(&gd2.data[2], 402);
        inverter.onCanReceive(gd2);

        // 0x22 General Data 3 (ID = 0x444 = 1092): Ctrl 42.0 C, Motor 55.5 C, No Fault
        DTI::CANFrame gd3{DTI::Codec::makeStandardCanId(0x22, 4), 8, {0}};
        DTI::Codec::writeInt16BE(&gd3.data[0], 420);
        DTI::Codec::writeInt16BE(&gd3.data[2], 555);
        gd3.data[4] = 0x00;
        inverter.onCanReceive(gd3);

        // 0x24 General Data 5 (ID = 0x484 = 1156): Throttle 40%, DO1 active (0x10), Drive Enabled, V2.5
        DTI::CANFrame gd5{DTI::Codec::makeStandardCanId(0x24, 4), 8, {40, 0, 0x10, 1, 0x00, 0x00, 0xFF, 25}};
        inverter.onCanReceive(gd5);
    }

    // Read human-friendly status
    std::cout << " Online        : " << (inverter.isOnline() ? "YES" : "NO") << std::endl;
    std::cout << " Drive Enabled : " << (inverter.isDriveEnabled() ? "YES" : "NO") << std::endl;
    std::cout << " Mechanical RPM: " << inverter.getMechanicalRpm() << " RPM (ERPM=" << inverter.getErpm() << ")" << std::endl;
    std::cout << " DC Voltage    : " << inverter.getDcVoltage() << " V" << std::endl;
    std::cout << " Temps (Inv/M) : " << inverter.getControllerTemp() << " C / " << inverter.getMotorTemp() << " C" << std::endl;
    std::cout << " Fault         : " << inverter.getFaultDescription() << std::endl;

    // 4. Periodic VCU Control Commands (call every 10ms in VCU main loop, faster than timeout/2)
    std::cout << "\n--- Step 3: Human-Friendly VCU Control Commands ---" << std::endl;
    inverter.setAcCurrent(45.0f);         // Command 45.0 Apk torque current
    inverter.setBrakeCurrent(20.0f);      // Command 20.0 Apk regen brake
    inverter.setTargetRpm(3000.0f);       // Command 3000 mechanical RPM (15000 ERPM)
    inverter.setDigitalOutput(1, true);   // Turn ON DO1 (e.g. cooling fan / pump)

    // 5. Emergency Stop / Shutdown
    std::cout << "\n--- Step 4: Safe Shutdown / Emergency Stop ---" << std::endl;
    inverter.emergencyStop();

    return 0;
}
