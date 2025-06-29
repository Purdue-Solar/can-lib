/**
 * @file can_ids.hpp
 * @author Purdue Solar Racing (Aidan Orr)
 * @brief Base CAN IDs for custom PSR CAN messages
 * @version 0.1
 * @date 2024-02-19
 *
 * @copyright Copyright (c) 2024
 *
 */

#pragma once

#include <cstdint>
namespace PSR::CAN
{

// 5 Bit Can Type
struct CanType
{
	static constexpr uint8_t MPPT             = 0x0;
	static constexpr uint8_t BMS              = 0x1;
	static constexpr uint8_t MOTOR_CONTROLLER = 0x2;
	static constexpr uint8_t DISPLAY          = 0x3;
	static constexpr uint8_t DISTRIBUTION     = 0x4;
	static constexpr uint8_t PERIPHERALS      = 0x5;
	static constexpr uint8_t STEERING         = 0x6;
	static constexpr uint8_t TELEMETRY        = 0x7;
	static constexpr uint8_t GENERIC          = 0x1F;
};

struct CanIdBase
{
	static constexpr uint8_t MPPT             = CanType::MPPT << 4;
	static constexpr uint8_t BMS              = CanType::BMS << 4;
	static constexpr uint8_t MOTOR_CONTROLLER = CanType::MOTOR_CONTROLLER << 4;
	static constexpr uint8_t DISPLAY          = CanType::DISPLAY << 4;
	static constexpr uint8_t DISTRIBUTION     = CanType::DISTRIBUTION << 4;
	static constexpr uint8_t PERIPHERALS      = CanType::PERIPHERALS << 4;
	static constexpr uint8_t TELEMETRY        = CanType::TELEMETRY << 4;
	static constexpr uint8_t STEERING         = CanType::STEERING << 4;
};

struct GenericMessage
{
	// Generic message rate in milliseconds
	static constexpr uint32_t GenericRate = 2000;

	// Generic message IDs
	static constexpr uint8_t HEARTBEAT         = 0x00;
	static constexpr uint8_t VOLTAGE_CURRENT_0 = 0x01;
	static constexpr uint8_t VOLTAGE_CURRENT_1 = 0x02;
	static constexpr uint8_t VOLTAGE_CURRENT_2 = 0x03;
	static constexpr uint8_t VOLTAGE_CURRENT_3 = 0x04;

	static constexpr uint8_t ERRORS_0 = 0x20;
	static constexpr uint8_t ERRORS_1 = 0x21;
	static constexpr uint8_t ERRORS_2 = 0x22;
	static constexpr uint8_t ERRORS_3 = 0x23;

	static constexpr uint8_t RESET = 0x3F;
};

/// @brief Represents a CAN ID
/// @details The CAN ID is a 29 bit identifier that is used to identify the source and destination of a CAN message. The ID is divided into several fields:
/// - Dst: 8 bit destination ID (0xFF for broadcast)
/// - Src: 8 bit source ID (0xFF for broadcast)
/// - Message: 6 bit message ID (0x3F for broadcast)
/// - Type: 5 bit device type (0x1F for generic)
/// - Priority: 2 bit priority (lower is higher priority)
union CanId
{
	struct
	{
		uint32_t Dst : 8;      // 8 bit destination ID
		uint32_t Src : 8;      // 8 bit source ID
		uint32_t Message : 6;  // 6 bit message ID
		uint32_t Type : 5;     // 5 bit device type
		uint32_t Priority : 2; // 2 bit priority, lower is higher priority
	};
	uint32_t Value;

	static constexpr uint8_t DstOffset      = 0;
	static constexpr uint8_t SrcOffset      = 8;
	static constexpr uint8_t MessageOffset  = 16;
	static constexpr uint8_t TypeOffset     = 22;
	static constexpr uint8_t PriorityOffset = 27;

	static constexpr uint8_t MulticastDestination = 0xFF;

	constexpr CanId() : Value(0) {}

	constexpr CanId(uint32_t value) : Value(value) {}

	constexpr CanId(uint8_t dst, uint8_t src, uint8_t message, uint8_t type, uint8_t priority) : Dst(dst), Src(src), Message(message), Type(type), Priority(priority) {}

	static constexpr CanId FromValue(uint32_t value)
	{
		return CanId(value);
	}

	static constexpr uint32_t FromParts(uint8_t dst, uint8_t src, uint8_t message, uint8_t type, uint8_t priority)
	{
		return CanId(dst, src, message, type, priority).Value;
	}

	static constexpr CanId DstMask()
	{
		CanId id = { 0 };
		id.Dst   = 0xFF;
		return id;
	}

	static constexpr CanId SrcMask()
	{
		CanId id = { 0 };
		id.Src   = 0xFF;
		return id;
	}

	static constexpr CanId MessageMask()
	{
		CanId id   = { 0 };
		id.Message = 0x3F;
		return id;
	}

	static constexpr CanId TypeMask()
	{
		CanId id = { 0 };
		id.Type  = 0x1F;
		return id;
	}

	static constexpr CanId PriorityMask()
	{
		CanId id    = { 0 };
		id.Priority = 0x3;
		return id;
	}

	constexpr bool operator==(const CanId& other) const
	{
		return Value == other.Value;
	}

	constexpr bool operator!=(const CanId& other) const
	{
		return Value != other.Value;
	}

	constexpr CanId operator|(const CanId& other) const
	{
		CanId id = { 0 };
		id.Value = Value | other.Value;
		return id;
	}

	constexpr CanId operator&(const CanId& other) const
	{
		CanId id = { 0 };
		id.Value = Value & other.Value;
		return id;
	}

	constexpr operator uint32_t() const
	{
		return Value;
	}
};

/// @brief Represents a CAN message priority
struct Priority
{
	constexpr static uint32_t Highest = 0;
	constexpr static uint32_t High    = 1;
	constexpr static uint32_t Normal  = 2;
	constexpr static uint32_t Low     = 3;
};

} // namespace PSR
