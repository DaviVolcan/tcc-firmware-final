#include "app_boot.h"

#include "SEGGER_RTT.h"
#include "bench_debug.h"
#include "brake.h"
#include "current_loop.h"
#include "current_profile.h"
#include "drv8301.h"
#include "encoder.h"
#include "foc.h"
#include "motor_calib.h"
#include "openloop_vf.h"
#include "pwm.h"
#include "rtt_transport.h"
#include "sensor_data.h"
#include "speed_loop.h"
#include "speed_capture.h"
#include "speed_profile.h"
#include "state_machine.h"
#include "step_capture.h"
#include "sysview.h"
#include "telemetry.h"

#define DCCAL_SETTLE_MS 10u

void AppBoot_Run(ADC_HandleTypeDef *hadc1, ADC_HandleTypeDef *hadc2,
                  ADC_HandleTypeDef *hadc3, TIM_HandleTypeDef *htim1)
{

    (void)htim1;

    HAL_NVIC_DisableIRQ(EXTI2_IRQn);

    __HAL_DBGMCU_FREEZE_IWDG();
    SEGGER_RTT_Init();
    RttTransport_Init();
    Telemetry_Init();

    SysView_Init();

    Pwm_Init();
    Brake_Init();
    StateMachine_Init();
    MotorCalib_Init();
    OpenloopVf_Init();
    CurrentLoop_Init();
    CurrentProfile_Init();
    SpeedLoop_Init();
    SpeedProfile_Init();
    StepCapture_Init();
    SpeedCapture_Init();

    const Drv8301_Config drvConfig = {
        .gate_current = DRV8301_GATE_CURRENT_0_25A,
        .pwm_mode     = DRV8301_PWM_MODE_6_INPUTS,
        .ocp_mode     = DRV8301_OCP_MODE_LATCH_SHUTDOWN,
        .oc_adj_set   = DRV8301_OC_ADJ_0_123V,
        .gain         = DRV8301_GAIN_80VV,
        .dc_cal_ch1   = false,
        .dc_cal_ch2   = false,
    };
    if (!Drv8301_Init(&drvConfig))
    {

        SEGGER_RTT_WriteString(0, "drv8301: init falhou\n");
        StateMachine_TriggerFault(FAULT_CAUSE_INIT);
    }

    SensorData_Init(Drv8301_GainToVV(drvConfig.gain));

    Pwm_StartAdcTrigger();

    Foc_Init();

    HAL_NVIC_SetPriority(ADC_IRQn, 5, 0);

    HAL_ADCEx_InjectedStart_IT(hadc1);
    HAL_ADCEx_InjectedStart(hadc2);
    HAL_ADCEx_InjectedStart(hadc3);

    if (StateMachine_GetState() != STATE_FAULT)
    {
        if (Drv8301_SetDcCal(true))
        {
            HAL_Delay(DCCAL_SETTLE_MS);
            SEGGER_RTT_WriteString(0, "sensor_data: calibracao DC_CAL (so amp+ADC)\n");
            SensorData_CalibrateOffsets();
            if (!Drv8301_SetDcCal(false))
            {

                SEGGER_RTT_WriteString(0, "drv8301: DC_CAL nao desligou\n");
                StateMachine_TriggerFault(FAULT_CAUSE_INIT);
            }
            HAL_Delay(DCCAL_SETTLE_MS);
        }
        else
        {

            (void)Drv8301_SetDcCal(false);
            SEGGER_RTT_WriteString(0,
                "sensor_data: DC_CAL indisponivel - so calibracao de cadeia completa\n");
        }
        SEGGER_RTT_WriteString(0, "sensor_data: calibracao cadeia completa (operacional)\n");
        SensorData_CalibrateOffsets();
    }

    Encoder_Init();

    HAL_NVIC_EnableIRQ(EXTI2_IRQn);

    if (StateMachine_GetState() != STATE_FAULT)
    {

        BenchDebug_ArmCalibRepeat();
    }
}
