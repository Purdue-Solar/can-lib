/**
 * @file can_lib.h
 * @author Purdue Solar Racing (Aidan Orr)
 * @brief Multi-target CAN library for Purdue Solar Racing
 * @version 1.0
 *
 * @copyright Copyright (c) 2023
 *
 */

#pragma once

#ifndef STM32_PROCESSOR
#error "A STM32 processor is not selected"
#endif

#include "can_include.hpp"

#include <cstdbool>
#include <stdint.h>
#include <functional>
#include <tuple>
#include <vector>


namespace PSR::CAN
{

/**
 * @brief Represents a CAN payload in many ways
 * @remark Assumes little endian byte ordering
 */
union Payload
{
	uint64_t Value; // Payload reprented as a 64 bit number
	struct
	{
		uint32_t Lower; // Lower 32 bits of the payload
		uint32_t Upper; // Upper 32 bits of the payload
	};
	uint32_t Words[2];     // Payload represented as an array of 32 bit words
	uint16_t HalfWords[4]; // Payload represented as an array of 16 bit words
	uint8_t Bytes[8];      // Payload represented as an array of bytes

	/**
	 * @brief Construct a new Payload object
	 */
	constexpr Payload() : Value(0) {}
};

/**
 * @brief Represents a CAN filter type
 *
 */
enum class FilterType : uint8_t
{
	RANGE,
	DUAL,
	ID_MASK
};

/**
 * @brief Represents a CAN filter
 */
struct Filter
{
	uint32_t Id; // 11 or 29 bit CAN Identifier
	union
	{
		uint32_t Id2;  // Upper bound for range filter
		uint32_t Mask; // Mask for the filter
	};
	FilterType Type; // Type of filter
	bool IsExtended; // Whether the filter is an extended or standard frame
};

/**
 * @brief Represents a CAN Frame
 */
struct Frame
{
	uint32_t Id;          // 11 or 29 bit CAN Identifier
	bool IsRTR;           // Remote Transmission Request
	bool IsExtended;      // Whether the frame is an extended or standard frame
	bool IsFilterMatched; // Whether the frame matched a filter (only used when receiving frames)
	uint32_t FilterIndex; // The filter that matched the frame (only used when receiving frames)
	uint32_t Length;      // Length of payload in bytes
	Payload Data;         // CAN Payload

	/**
	 * @brief Construct a new Frame object
	 */
	constexpr Frame() : Id(0), IsRTR(false), IsExtended(false), IsFilterMatched(false), FilterIndex(0), Length(0), Data() {}
};

class CanBus;

/**
 * @brief Defines a general callback for CAN
 *
 * @param frame The received CAN frame
 * @return void
 */
using Callback = std::function<void(CanBus&, const Frame&)>;

/**
 * @brief Wrapper class for CAN communication
 */
class CanBus
{
  public:
	static constexpr uint32_t STD_ID_MASK = 0x7FF;
	static constexpr uint32_t EXT_ID_MASK = 0x1FFFFFFF;

#if PSR_CAN_MODE == 2
	typedef FDCAN_HandleTypeDef Interface;
#elif PSR_CAN_MODE == 1
	typedef CAN_HandleTypeDef Interface;
#endif

	struct RxCallbackStore
	{
		PSR::CAN::Callback Function;
		FilterType Type;
		bool IsExtended;
		uint32_t FilterNumber;
	};

	static constexpr size_t FdcanCount = [](){
		size_t count = 0;

	#ifdef FDCAN1_BASE
		count++;
	#endif
	#ifdef FDCAN2_BASE
		count++;
	#endif

		return count;
	}();

	struct RegisteredInterface
	{
		CanBus* Can;
		Interface* Handle;
	};

	static std::array<RegisteredInterface, FdcanCount> RegisteredInterfaces;
	static size_t InterfaceCount;

public:
#if PSR_CAN_MODE == 2
	static constexpr uint32_t RX_FIFO0 = FDCAN_RX_FIFO0;
	static constexpr uint32_t RX_FIFO1 = FDCAN_RX_FIFO1;
#elif PSR_CAN_MODE == 1
	static constexpr uint32_t RX_FIFO0 = CAN_RX_FIFO0;
	static constexpr uint32_t RX_FIFO1 = CAN_RX_FIFO1;
#endif

	static constexpr uint32_t MAX_FILTERS = 8;

	// Static Private Definitions
  private:
#if PSR_CAN_MODE == 2
	static void RxCallbackFifo0(CanBus::Interface* hcan, uint32_t rxFifo0ITs);
	static void RxCallbackFifo1(CanBus::Interface* hcan, uint32_t rxFifo0ITs);
#elif PSR_CAN_MODE == 1
	static void RxCallbackFifo0(CanBus::Interface* hcan);
	static void RxCallbackFifo1(CanBus::Interface* hcan);
#endif
	static void RxCallback(CanBus::Interface* hcan, uint32_t fifo);

	// Private Instance Definitions
  private:
	Interface* _interface;                        // The handle to the CAN interface
	std::vector<RxCallbackStore> _fifo0Callbacks; // The callbacks for FIFO 0
	std::vector<RxCallbackStore> _fifo1Callbacks; // The callbacks for FIFO 1

	bool initialized = false; ///< @brief Whether the CAN interface was initialized correctly

	static void EmptyFunction(const CanBus*) {}

	// Public Instance Definitions
  public:
	std::function<void(const CanBus*)> TxStartEvent = EmptyFunction; // The event to call when a transmission starts
	std::function<void(const CanBus*)> TxEndEvent   = EmptyFunction; // The event to call when a transmission completes
	std::function<void(const CanBus*)> TxErrorEvent = EmptyFunction; // The event to call when a transmission errors
	std::function<void(const CanBus*)> RxStartEvent = EmptyFunction; // The event to call when a reception starts
	std::function<void(const CanBus*)> RxEndEvent   = EmptyFunction; // The event to call when a reception completes
	std::function<void(const CanBus*)> RxErrorEvent = EmptyFunction; // The event to call when a reception errors

  public:
	CanBus() : _interface(nullptr), _fifo0Callbacks(), _fifo1Callbacks() {}

	/**
	 * @brief Create a new CAN object
	 *
	 * @param interface A handle to the CAN interface
	 */
	CanBus(Interface* interface);

	/**
	 * @brief Initialize CAN communication
	 *
	 * @return bool Whether the CAN interface was initialized correctly
	 */
	bool Init();

	/**
	 * @brief Transmit a CAN frame
	 *
	 * @param frame The frame data to send
	 * @return bool Whether the frame was transmitted correctly
	 */
	bool Transmit(const PSR::CAN::Frame& frame) const;

	/**
	 * @brief Add a callback that receives frames that match a specific filter.
	 *
	 * @param callback A function pointer to the callback to add.
	 * @param filter The filter to match frames against.
	 * @param fifo The number of the FIFO buffer to receive from
	 * @return bool Whether the callback was added correctly.
	 */
	bool AddRxCallback(PSR::CAN::Callback callback, const PSR::CAN::Filter& filter, uint32_t fifo);

	/**
	 * @brief Poll whether a new frame is available.
	 *
	 * @param frame The received frame. Only modified if the function returns true.
	 * @return bool Whether a new frame is available
	 */
	bool Receive(PSR::CAN::Frame& frame) const;
};

} // namespace PSR::CAN
