/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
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

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sysview.h"
#if CONTROL_ISR_PROFILE
#include "foc.h"
#include "state_machine.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
#if CONTROL_ISR_PROFILE

volatile ControlIsrProfileStats ControlIsrProfile;
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;
extern DMA_HandleTypeDef hdma_spi3_rx;
extern DMA_HandleTypeDef hdma_spi3_tx;
extern SPI_HandleTypeDef hspi3;
extern TIM_HandleTypeDef htim6;

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles EXTI line2 interrupt.
  */
void EXTI2_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI2_IRQn 0 */

  /* USER CODE END EXTI2_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(nFAULT_Pin);
  /* USER CODE BEGIN EXTI2_IRQn 1 */

  /* USER CODE END EXTI2_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream0 global interrupt.
  */
void DMA1_Stream0_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream0_IRQn 0 */

  /* USER CODE END DMA1_Stream0_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_spi3_rx);
  /* USER CODE BEGIN DMA1_Stream0_IRQn 1 */

  /* USER CODE END DMA1_Stream0_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream5 global interrupt.
  */
void DMA1_Stream5_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream5_IRQn 0 */

  /* USER CODE END DMA1_Stream5_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_spi3_tx);
  /* USER CODE BEGIN DMA1_Stream5_IRQn 1 */

  /* USER CODE END DMA1_Stream5_IRQn 1 */
}

/**
  * @brief This function handles ADC1, ADC2 and ADC3 global interrupts.
  */
void ADC_IRQHandler(void)
{
  /* USER CODE BEGIN ADC_IRQn 0 */
#if CONTROL_ISR_PROFILE
  const uint32_t profileEnabled = ControlIsrProfile.enabled;
  uint32_t profileStart = 0u;
  uint32_t profileTick = 0u;
  uint32_t profileRun = 0u;
  if (profileEnabled != 0u)
  {
    profileStart = DWT->CYCCNT;
    profileTick = Foc_GetTick();
    profileRun = (StateMachine_GetState() == STATE_RUN);
  }
#endif
  
#if SYSVIEW_TRACE_ADC_ISR
  SYSVIEW_ISR_ENTER();
#endif
  /* USER CODE END ADC_IRQn 0 */
  HAL_ADC_IRQHandler(&hadc1);
  HAL_ADC_IRQHandler(&hadc2);
  HAL_ADC_IRQHandler(&hadc3);
  /* USER CODE BEGIN ADC_IRQn 1 */
#if SYSVIEW_TRACE_ADC_ISR
  SYSVIEW_ISR_EXIT();
#endif
#if CONTROL_ISR_PROFILE
  if (profileEnabled != 0u)
  {
    const uint32_t controlCalled = (Foc_GetTick() != profileTick);
    if (ControlIsrProfile.adcCount != 0u)
    {
      const uint32_t gap = profileStart - ControlIsrProfile.lastEntryCycles;
      if (ControlIsrProfile.adcCount == 1u || gap < ControlIsrProfile.entryGapMinCycles)
        ControlIsrProfile.entryGapMinCycles = gap;
      if (gap > ControlIsrProfile.entryGapMaxCycles)
        ControlIsrProfile.entryGapMaxCycles = gap;
      if (gap >= 10500u)
        ++ControlIsrProfile.entryGapLateCount;
    }
    ControlIsrProfile.lastEntryCycles = profileStart;
    ++ControlIsrProfile.adcCount;

    if (controlCalled != 0u)
    {
      if (ControlIsrProfile.controlCount != 0u)
      {
        const uint32_t gap = profileStart - ControlIsrProfile.lastControlEntryCycles;
        if (ControlIsrProfile.controlCount == 1u || gap < ControlIsrProfile.controlGapMinCycles)
          ControlIsrProfile.controlGapMinCycles = gap;
        if (gap > ControlIsrProfile.controlGapMaxCycles)
          ControlIsrProfile.controlGapMaxCycles = gap;
        if (gap >= 31500u)
          ++ControlIsrProfile.controlGapLateCount;
      }
      ControlIsrProfile.lastControlEntryCycles = profileStart;
      ++ControlIsrProfile.controlCount;
    }

    if (profileRun != 0u)
    {
      if (ControlIsrProfile.runAdcCount == 0u)
        ControlIsrProfile.runFirstEntryCycles = profileStart;
      else
      {
        const uint32_t gap = profileStart - ControlIsrProfile.runLastEntryCycles;
        if (gap > ControlIsrProfile.runEntryGapMaxCycles)
          ControlIsrProfile.runEntryGapMaxCycles = gap;
        if (gap >= 10500u)
          ++ControlIsrProfile.runEntryGapLateCount;
      }
      ControlIsrProfile.runLastEntryCycles = profileStart;
      ++ControlIsrProfile.runAdcCount;

      if (controlCalled != 0u)
      {
        if (ControlIsrProfile.runControlCount == 0u)
          ControlIsrProfile.runFirstControlEntryCycles = profileStart;
        else
        {
          const uint32_t gap = profileStart - ControlIsrProfile.runLastControlEntryCycles;
          if (ControlIsrProfile.runControlCount == 1u || gap < ControlIsrProfile.runControlGapMinCycles)
            ControlIsrProfile.runControlGapMinCycles = gap;
          if (gap > ControlIsrProfile.runControlGapMaxCycles)
            ControlIsrProfile.runControlGapMaxCycles = gap;
          if (gap >= 31500u)
            ++ControlIsrProfile.runControlGapLateCount;
        }
        ControlIsrProfile.runLastControlEntryCycles = profileStart;
        ++ControlIsrProfile.runControlCount;
      }
    }

    
    const uint32_t elapsed = DWT->CYCCNT - profileStart;
    if (elapsed > ControlIsrProfile.maxCycles)
      ControlIsrProfile.maxCycles = elapsed;
    if (elapsed >= 7000u)
      ++ControlIsrProfile.overDeadlineCount;
    if (controlCalled != 0u)
    {
      if (elapsed > ControlIsrProfile.controlMaxCycles)
        ControlIsrProfile.controlMaxCycles = elapsed;
      if (elapsed >= 7000u)
        ++ControlIsrProfile.controlOverDeadlineCount;
    }
    if (profileRun != 0u)
    {
      if (elapsed > ControlIsrProfile.runMaxCycles)
        ControlIsrProfile.runMaxCycles = elapsed;
      if (elapsed >= 7000u)
        ++ControlIsrProfile.runOverDeadlineCount;
      if (controlCalled != 0u)
      {
        if (elapsed > ControlIsrProfile.runControlMaxCycles)
          ControlIsrProfile.runControlMaxCycles = elapsed;
        if (elapsed >= 7000u)
          ++ControlIsrProfile.runControlOverDeadlineCount;
      }
    }
  }
#endif
  /* USER CODE END ADC_IRQn 1 */
}

/**
  * @brief This function handles SPI3 global interrupt.
  */
void SPI3_IRQHandler(void)
{
  /* USER CODE BEGIN SPI3_IRQn 0 */

  /* USER CODE END SPI3_IRQn 0 */
  HAL_SPI_IRQHandler(&hspi3);
  /* USER CODE BEGIN SPI3_IRQn 1 */

  /* USER CODE END SPI3_IRQn 1 */
}

/**
  * @brief This function handles TIM6 global interrupt, DAC1 and DAC2 underrun error interrupts.
  */
void TIM6_DAC_IRQHandler(void)
{
  /* USER CODE BEGIN TIM6_DAC_IRQn 0 */

  /* USER CODE END TIM6_DAC_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6);
  /* USER CODE BEGIN TIM6_DAC_IRQn 1 */

  /* USER CODE END TIM6_DAC_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
