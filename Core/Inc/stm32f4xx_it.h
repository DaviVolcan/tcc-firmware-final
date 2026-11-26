/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.h
  * @brief   This file contains the headers of the interrupt handlers.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STM32F4xx_IT_H
#define __STM32F4xx_IT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>


#ifndef CONTROL_ISR_PROFILE
#define CONTROL_ISR_PROFILE 0
#endif
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
#if CONTROL_ISR_PROFILE

typedef struct
{
    uint32_t enabled;
    uint32_t adcCount;
    uint32_t controlCount;
    uint32_t maxCycles;
    uint32_t controlMaxCycles;
    uint32_t overDeadlineCount;
    uint32_t controlOverDeadlineCount;
    uint32_t entryGapMinCycles;
    uint32_t entryGapMaxCycles;
    uint32_t entryGapLateCount;
    uint32_t lastEntryCycles;
    uint32_t controlGapMinCycles;
    uint32_t controlGapMaxCycles;
    uint32_t controlGapLateCount;
    uint32_t lastControlEntryCycles;
    uint32_t runAdcCount;
    uint32_t runControlCount;
    uint32_t runMaxCycles;
    uint32_t runControlMaxCycles;
    uint32_t runOverDeadlineCount;
    uint32_t runControlOverDeadlineCount;
    uint32_t runFirstEntryCycles;
    uint32_t runLastEntryCycles;
    uint32_t runEntryGapMaxCycles;
    uint32_t runEntryGapLateCount;
    uint32_t runFirstControlEntryCycles;
    uint32_t runLastControlEntryCycles;
    uint32_t runControlGapMinCycles;
    uint32_t runControlGapMaxCycles;
    uint32_t runControlGapLateCount;
} ControlIsrProfileStats;

extern volatile ControlIsrProfileStats ControlIsrProfile;
#endif
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void DebugMon_Handler(void);
void EXTI2_IRQHandler(void);
void DMA1_Stream0_IRQHandler(void);
void DMA1_Stream5_IRQHandler(void);
void ADC_IRQHandler(void);
void SPI3_IRQHandler(void);
void TIM6_DAC_IRQHandler(void);
/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __STM32F4xx_IT_H */
