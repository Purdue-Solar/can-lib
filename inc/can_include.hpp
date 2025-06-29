#pragma once

// STM32 Includes
#include "stm32_includer.h"
#include STM32_INCLUDE(STM32_PROCESSOR, hal.h)
#include STM32_INCLUDE(STM32_PROCESSOR, hal_def.h)
#include STM32_INCLUDE(STM32_PROCESSOR, hal_conf.h)

#if defined(HAL_FDCAN_MODULE_ENABLED)
#if !defined(USE_HAL_FDCAN_REGISTER_CALLBACKS) || USE_HAL_FDCAN_REGISTER_CALLBACKS == 0
#error "FDCAN callbacks must be enabled"
#endif
#define PSR_CAN_MODE 2
#elif defined(HAL_CAN_MODULE_ENABLED)
#if !defined(USE_HAL_CAN_REGISTER_CALLBACKS) || USE_HAL_CAN_REGISTER_CALLBACKS == 0
#error "CAN callbacks must be enabled"
#endif
#define PSR_CAN_MODE 1
#else
#define PSR_CAN_MODE 0
#error "HAL CAN or FDCAN module is not enabled"
#endif

#if PSR_CAN_MODE == 2
#include STM32_INCLUDE(STM32_PROCESSOR, hal_fdcan.h)
#elif PSR_CAN_MODE == 1
#include STM32_INCLUDE(STM32_PROCESSOR, hal_can.h)
#endif