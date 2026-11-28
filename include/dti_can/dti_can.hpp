#pragma once

/**
 * @file dti_can.hpp
 * @brief Master header for DTI HV-500/HV-550/HV-850 Inverter CAN Library (Manual V2.5)
 *
 * Provides:
 * - Minimal POD CANFrame { uint32_t id; uint8_t dlc; uint8_t data[8]; }
 * - Stateless CAN Codec (11-bit SID default & 29-bit EID)
 * - Thread-safe InverterReceiver state aggregator
 * - High-level human-friendly InverterController for VCU main programs
 * - Optional CSV Logger & terminal dashboard
 */

#include "dti_types.hpp"
#include "dti_codec.hpp"
#include "dti_receiver.hpp"
#include "dti_controller.hpp"
#include "dti_logger.hpp"
