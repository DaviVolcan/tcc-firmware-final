#include "sysview.h"

#include "SEGGER_SYSVIEW.h"
#include "stm32f4xx.h"

#define SYSVIEW_APP_NAME "TCC_Firmware"
#define SYSVIEW_DEVICE_NAME "STM32F405RG Cortex-M4"

#define SYSVIEW_RAM_BASE 0x20000000U

extern const SEGGER_SYSVIEW_OS_API SYSVIEW_X_OS_TraceAPI;

static void SysView_SendSystemDesc(void)
{
    SEGGER_SYSVIEW_SendSysDesc("N=" SYSVIEW_APP_NAME ",D=" SYSVIEW_DEVICE_NAME ",O=FreeRTOS");
    SEGGER_SYSVIEW_SendSysDesc("I#15=SysTick");

    SEGGER_SYSVIEW_SendSysDesc("I#34=ADC (FOC)");

    SEGGER_SYSVIEW_NameMarker(SYSVIEW_MARKER_FOC, "FOC");
}

void SysView_Init(void)
{

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    SEGGER_SYSVIEW_Init(SystemCoreClock, SystemCoreClock,
                         &SYSVIEW_X_OS_TraceAPI, SysView_SendSystemDesc);
    SEGGER_SYSVIEW_SetRAMBase(SYSVIEW_RAM_BASE);
}
