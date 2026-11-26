#ifndef APP_BOOT_H
#define APP_BOOT_H

#include "main.h"

void AppBoot_Run(ADC_HandleTypeDef *hadc1, ADC_HandleTypeDef *hadc2,
                  ADC_HandleTypeDef *hadc3, TIM_HandleTypeDef *htim1);

#endif
