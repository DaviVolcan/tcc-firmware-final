#ifndef APP_H
#define APP_H

#include "main.h"

void App_Init(ADC_HandleTypeDef *hadc1, ADC_HandleTypeDef *hadc2,
              ADC_HandleTypeDef *hadc3, TIM_HandleTypeDef *htim1,
              IWDG_HandleTypeDef *hiwdg);

void App_Run(void);

#endif
