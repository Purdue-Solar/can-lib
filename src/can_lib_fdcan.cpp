/**
 * @file can_lib_fdcan.cpp
 * @author Purdue Solar Racing (Aidan Orr)
 * @brief STM32 FDCAN implementation file
 * @version 2.1
 *
 * @copyright Copyright (c) 2024
 *
 */

#ifndef STM32_PROCESSOR
#error "A STM32 processor is not selected"
#else

#include "can_include.hpp"
#include "can_lib.hpp"

#include "errors.hpp"
#include "interrupt_queue.hpp"

#include <cmath>
#ifdef PRINT_DEBUG
#include <cstdio>
#endif

#if PSR_CAN_MODE == 2

namespace PSR::CAN
{

std::array<CanBus::RegisteredInterface, CanBus::FdcanCount> CanBus::RegisteredInterfaces = {};
size_t CanBus::InterfaceCount                                                            = 0;

CanBus::CanBus(CanBus::Interface* interface) : _interface(interface), _fifo0Callbacks(), _fifo1Callbacks()
{
	interface->RxFifo0Callback = CanBus::RxCallbackFifo0;
	interface->RxFifo1Callback = CanBus::RxCallbackFifo1;
}

bool CanBus::Init()
{
	if (this->initialized)
		return true;

	bool alreadyRegistered = false;
	for (size_t i = 0; i < InterfaceCount; i++)
	{
		if (RegisteredInterfaces[i].Handle == this->_interface)
		{
			alreadyRegistered = true;
			break;
		}
	}

	if (alreadyRegistered)
	{
		ErrorMessage::SetMessage("CanBus: Interface already registered to a wrapper");
		return false;
	}

	if (InterfaceCount >= FdcanCount)
	{
		ErrorMessage::SetMessage("CanBus: Too many interfaces registered");
		return false;
	}

	RegisteredInterfaces[InterfaceCount].Can    = this;
	RegisteredInterfaces[InterfaceCount].Handle = this->_interface;
	InterfaceCount++;

	HAL_FDCAN_Stop(this->_interface);

	if (!this->_fifo0Callbacks.empty())
	{
		if (HAL_FDCAN_ActivateNotification(this->_interface, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
		{
			ErrorMessage::SetMessage("CanBus: Failed to activate FIFO0 notification");
			return false;
		}
	}
	if (!this->_fifo1Callbacks.empty())
	{
		if (HAL_FDCAN_ActivateNotification(this->_interface, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) != HAL_OK)
		{
			ErrorMessage::SetMessage("CanBus: Failed to activate FIFO1 notification");
			return false;
		}
	}

	this->_interface->RxFifo0Callback = CanBus::RxCallbackFifo0;
	this->_interface->RxFifo1Callback = CanBus::RxCallbackFifo1;

	this->_interface->Init.AutoRetransmission = ENABLE;
	this->_interface->Init.TransmitPause      = DISABLE;

	this->_interface->Init.StdFiltersNbr = 0;
	this->_interface->Init.ExtFiltersNbr = 0;

	if (HAL_FDCAN_Init(this->_interface) != HAL_OK)
	{
		ErrorMessage::SetMessage("CanBus: Failed to initialize");
		return false;
	}
	if (HAL_FDCAN_ConfigGlobalFilter(this->_interface, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
	{
		ErrorMessage::SetMessage("CanBus: Failed to configure global filter");
		return false;
	}
	if (HAL_FDCAN_Start(this->_interface) != HAL_OK)
	{
		ErrorMessage::SetMessage(("CanBus: Failed to start"));
		return false;
	}

#ifdef PRINT_DEBUG
	printf("\tInitialized CanBus.\n");
#endif

	this->initialized = true;

	return true;
}

static void PrintFrameInfo(const PSR::CAN::Frame& frame, const char* prefix)
{
#ifdef PRINT_DEBUG
	printf("CAN %s: (", prefix);

	if (frame.IsExtended)
		printf("Id: %8lX, ", frame.Id);
	else
		printf("Id: %3lX, ", frame.Id);

	printf("Len: %ld, Data:", frame.Length);
	for (size_t i = 0; i < frame.Length; i++)
		printf(" %X%X", frame.Data.Bytes[i] >> 4, frame.Data.Bytes[i] & 0xF);

	printf(")\n");
#endif
}

static const char* GetErrorFormatString(uint32_t errorFlags)
{
	switch (errorFlags)
	{
	case HAL_FDCAN_ERROR_NONE:
		return nullptr; // No error, no message needed
	case HAL_FDCAN_ERROR_TIMEOUT:
		return "CanBus - %s: Timeout error";
	case HAL_FDCAN_ERROR_NOT_INITIALIZED:
		return "CanBus - %s: Not initialized error";
	case HAL_FDCAN_ERROR_NOT_READY:
		return "CanBus - %s: Not ready error";
	case HAL_FDCAN_ERROR_NOT_STARTED:
		return "CanBus - %s: Not started error";
	case HAL_FDCAN_ERROR_NOT_SUPPORTED:
		return "CanBus - %s: Mode not supported error";
	case HAL_FDCAN_ERROR_PARAM:
		return "CanBus - %s: Parameter error";
	case HAL_FDCAN_ERROR_PENDING:
		return "CanBus - %s: Pending operation error";
	case HAL_FDCAN_ERROR_RAM_ACCESS:
		return "CanBus - %s: Message RAM access error";
	case HAL_FDCAN_ERROR_FIFO_EMPTY:
		return "CanBus - %s: FIFO empty error";
	case HAL_FDCAN_ERROR_FIFO_FULL:
		return "CanBus - %s: FIFO full error";
	case HAL_FDCAN_ERROR_LOG_OVERFLOW:
		return "CanBus - %s: Overflow of CAN error logging counter";
	default:
		return "CanBus - %s: Unknown error";
	}
}

static void TrySetCanErrorMessage(const CanBus::Interface* interface, const char* operation)
{
	constexpr size_t bufferSize    = 128;
	const char* messageFormat = GetErrorFormatString(HAL_FDCAN_GetError(interface));

	if (messageFormat != nullptr)
	{
		std::shared_ptr<char[]> buffer = std::make_shared<char[]>(bufferSize);
		snprintf(buffer.get(), bufferSize, messageFormat, operation);

		ErrorMessage::SetMessage(buffer);
	}
}

bool CanBus::Transmit(const PSR::CAN::Frame& frame) const
{
	constexpr uint32_t timeout = 20;

	this->TxStartEvent(this);
	FDCAN_TxHeaderTypeDef txHeader;

#ifdef PRINT_DEBUG
	PrintFrameInfo(frame, "TX");
#endif

	uint32_t tickStart = HAL_GetTick();
	while (HAL_FDCAN_GetTxFifoFreeLevel(this->_interface) == 0)
	{
		uint32_t tick = HAL_GetTick();
		if ((tick - tickStart) > timeout)
		{
			ErrorMessage::SetMessage("CanBus: Timeout waiting for free TX FIFO");
			return false;
		}
		else{
			HAL_FDCAN_AbortTxRequest(this->_interface, 0xFFFFFFFF); // abort all
		}
	}

	txHeader.Identifier          = frame.Id & (frame.IsExtended ? CanBus::EXT_ID_MASK : CanBus::STD_ID_MASK);
	txHeader.IdType              = frame.IsExtended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
	txHeader.TxFrameType         = frame.IsRTR ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
	txHeader.DataLength          = frame.Length & 0xF;
	txHeader.ErrorStateIndicator = FDCAN_ESI_PASSIVE;
	txHeader.BitRateSwitch       = FDCAN_BRS_OFF;
	txHeader.FDFormat            = FDCAN_CLASSIC_CAN;
	txHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
	txHeader.MessageMarker       = 0;

	bool status = HAL_FDCAN_AddMessageToTxFifoQ(this->_interface, &txHeader, (uint8_t*)frame.Data.Bytes);
	if (!status)
	{
		TrySetCanErrorMessage(this->_interface, "Transmit");
		this->TxErrorEvent(this);
	}

	this->TxEndEvent(this);
	return status;
}

/**
 * @brief Try to receive a frame from the interface and update a reference to a frame
 *
 * @param hcan A pointer to the CAN interface
 * @param frame The frame to be updated with the received frame
 * @param fifo The number of the FIFO buffer to receive from
 * @return bool Whether there was a frame available and it was successfully translated.
 */
static bool TranslateNextFrame(FDCAN_HandleTypeDef* hfdcan, PSR::CAN::Frame& frame, uint32_t fifo)
{
	if (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo) == 0)
	{
		return false;
	}

	FDCAN_RxHeaderTypeDef rxHeader;
	HAL_StatusTypeDef status = HAL_FDCAN_GetRxMessage(hfdcan, fifo, &rxHeader, frame.Data.Bytes);

	// Only modify frame if the message is received properly
	if (status == HAL_OK)
	{
		bool isExtended       = rxHeader.IdType == FDCAN_EXTENDED_ID;
		frame.Id              = rxHeader.Identifier & (isExtended ? CanBus::EXT_ID_MASK : CanBus::STD_ID_MASK);
		frame.Length          = rxHeader.DataLength;
		frame.IsRTR           = rxHeader.RxFrameType == FDCAN_REMOTE_FRAME;
		frame.IsExtended      = isExtended;
		frame.IsFilterMatched = rxHeader.IsFilterMatchingFrame == 0;
		frame.FilterIndex     = rxHeader.FilterIndex;

		return true;
	}

	return false;
}

bool CanBus::Receive(PSR::CAN::Frame& frame) const
{
	this->RxStartEvent(this);

	bool status = TranslateNextFrame(this->_interface, frame, CanBus::RX_FIFO0) || TranslateNextFrame(this->_interface, frame, CanBus::RX_FIFO1);
	if (!status)
	{
		TrySetCanErrorMessage(this->_interface, "Receive");
		this->RxErrorEvent(this);
	}
	else
	{
#ifdef PRINT_DEBUG
		PrintFrameInfo(frame, "RX");
#endif
	}

	this->RxEndEvent(this);
	return status;
}

// Hack to enable comparison of function pointers
template <typename T, typename... U> size_t getAddress(std::function<T(U...)> f)
{
	typedef T(fnType)(U...);
	fnType** fnPointer = f.template target<fnType*>();
	return (size_t)*fnPointer;
}

bool CanBus::AddRxCallback(Callback callback, const Filter& filter, uint32_t fifo)
{
	HAL_FDCAN_Stop(this->_interface);
	HAL_FDCAN_Init(this->_interface);

	FDCAN_FilterTypeDef fdcanFilter;

	switch (filter.Type)
	{
	case PSR::CAN::FilterType::RANGE:
		fdcanFilter.FilterType = FDCAN_FILTER_RANGE;
		fdcanFilter.FilterID1  = filter.Id;
		fdcanFilter.FilterID2  = filter.Id2;
		break;
	case PSR::CAN::FilterType::DUAL:
		fdcanFilter.FilterType = FDCAN_FILTER_DUAL;
		fdcanFilter.FilterID1  = filter.Id;
		fdcanFilter.FilterID2  = filter.Id2;
		break;
	case PSR::CAN::FilterType::ID_MASK:
		fdcanFilter.FilterType = FDCAN_FILTER_MASK;
		fdcanFilter.FilterID1  = filter.Id;
		fdcanFilter.FilterID2  = filter.Mask;
		break;
	default:
		return false;
	}

	int currentFilterIndex = 0;
	if (!filter.IsExtended)
	{
		currentFilterIndex = this->_interface->Init.StdFiltersNbr;

		if (currentFilterIndex >= 28)
		{
			ErrorMessage::SetMessage("CanBus - AddRxCallback: Too many standard filters configured");
			return false;
		}

		this->_interface->Init.StdFiltersNbr++;
		HAL_FDCAN_Init(this->_interface);

		fdcanFilter.IdType       = FDCAN_STANDARD_ID;
		fdcanFilter.FilterIndex  = currentFilterIndex;
		fdcanFilter.FilterConfig = fifo == CanBus::RX_FIFO0 ? FDCAN_FILTER_TO_RXFIFO0_HP : FDCAN_FILTER_TO_RXFIFO1_HP;
	}
	else
	{
		currentFilterIndex = this->_interface->Init.ExtFiltersNbr;

		if (currentFilterIndex >= 8)
		{
			ErrorMessage::SetMessage("CanBus - AddRxCallback: Too many extended filters configured");
			return false;
		}

		this->_interface->Init.ExtFiltersNbr++;
		HAL_FDCAN_Init(this->_interface);

		fdcanFilter.IdType       = FDCAN_EXTENDED_ID;
		fdcanFilter.FilterIndex  = currentFilterIndex;
		fdcanFilter.FilterConfig = fifo == CanBus::RX_FIFO0 ? FDCAN_FILTER_TO_RXFIFO0_HP : FDCAN_FILTER_TO_RXFIFO1_HP;
	}

	if (HAL_FDCAN_ConfigFilter(this->_interface, &fdcanFilter) != HAL_OK)
	{
		TrySetCanErrorMessage(this->_interface, "AddRxCallback");
		return false;
	}

	CanBus::RxCallbackStore store;
	store.Function     = callback;
	store.Type         = filter.Type;
	store.IsExtended   = filter.IsExtended;
	store.FilterNumber = currentFilterIndex;

	switch (fifo)
	{
	case CanBus::RX_FIFO0:
		this->_fifo0Callbacks.push_back(store);
		break;
	case CanBus::RX_FIFO1:
		this->_fifo1Callbacks.push_back(store);
		break;
	default:
		return false;
		break;
	}

	if (!this->_fifo0Callbacks.empty())
		HAL_FDCAN_ActivateNotification(this->_interface, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	if (!this->_fifo1Callbacks.empty())
		HAL_FDCAN_ActivateNotification(this->_interface, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);

	bool status = HAL_FDCAN_Start(this->_interface) == HAL_OK;

	if (!status)
	{
		TrySetCanErrorMessage(this->_interface, "AddRxCallback");
		ErrorMessage::WrapMessage("CanBus - AddRxCallback: Failed to start interface after adding callback");
		return false;
	}

	return true;
}

void CanBus::RxCallback(CanBus::Interface* hcan, uint32_t fifo)
{
	if (fifo != CanBus::RX_FIFO0 && fifo != CanBus::RX_FIFO1)
		return;

	for (size_t i = 0; i < CanBus::InterfaceCount; i++)
	{
		CanBus* canbus       = CanBus::RegisteredInterfaces[i].Can;
		Interface* interface = CanBus::RegisteredInterfaces[i].Handle;

		if (interface == hcan)
		{
			if (canbus->RxStartEvent)
				canbus->RxStartEvent(canbus);

			PSR::CAN::Frame frame;
			if (TranslateNextFrame(hcan, frame, fifo))
			{
#ifdef PRINT_DEBUG
				PrintFrameInfo(frame, "RX");
#endif
				if (fifo == CanBus::RX_FIFO0)
				{
					for (auto& callback : canbus->_fifo0Callbacks)
					{
						if (callback.FilterNumber == frame.FilterIndex && callback.IsExtended == frame.IsExtended)
						{
							auto function = [canbus, frame, callback]() { callback.Function(*canbus, frame); };
							InterruptQueue::AddInterrupt(function);
						}
					}
				}
				else if (fifo == CanBus::RX_FIFO1)
				{
					for (auto& callback : canbus->_fifo1Callbacks)
					{
						if (callback.FilterNumber == frame.FilterIndex && callback.IsExtended == frame.IsExtended)
						{
							auto function = [canbus, frame, callback]() { callback.Function(*canbus, frame); };
							InterruptQueue::AddInterrupt(function);
						}
					}
				}
			}
			else
			{
#ifdef PRINT_DEBUG
				printf("CAN RX Error.\n");
#endif
				if (canbus->RxErrorEvent)
					canbus->RxErrorEvent(canbus);
			}

			if (canbus->RxEndEvent)
				canbus->RxEndEvent(canbus);
		}
	}
}

void CanBus::RxCallbackFifo0(FDCAN_HandleTypeDef* hfdcan, uint32_t rxFifo0ITs)
{
	RxCallback(hfdcan, CanBus::RX_FIFO0);
}

void CanBus::RxCallbackFifo1(FDCAN_HandleTypeDef* hfdcan, uint32_t rxFifo1ITs)
{
	RxCallback(hfdcan, CanBus::RX_FIFO1);
}

} // namespace PSR::CAN

#endif

#endif // defined(STM32_PROCESSOR)
