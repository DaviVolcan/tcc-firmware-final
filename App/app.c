#include "app.h"

#include "app_boot.h"
#include "app_task.h"

void App_Init(ADC_HandleTypeDef *hadc1, ADC_HandleTypeDef *hadc2,
              ADC_HandleTypeDef *hadc3, TIM_HandleTypeDef *htim1,
              IWDG_HandleTypeDef *hiwdg)
{
    AppBoot_Run(hadc1, hadc2, hadc3, htim1);
    AppTask_Init(hiwdg);
}

void App_Run(void)
{
    AppTask_Run();
}
