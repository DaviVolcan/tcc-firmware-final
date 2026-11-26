#include "app_task.h"

#include <stdbool.h>
#include <stddef.h>

#include "brake.h"
#include "cmsis_os.h"
#include "drv8301.h"
#include "SEGGER_RTT.h"
#include "encoder.h"
#include "foc.h"
#include "motor_calib.h"
#include "protections.h"
#include "sensor_data.h"
#include "state_machine.h"
#include "speed_capture.h"
#include "step_capture.h"
#include "telemetry.h"
#if FOC_RUN_MODE == FOC_RUN_MODE_SPEED
#include "speed_loop.h"
#endif

volatile uint32_t liveWatchCounter = 0;

#ifndef APP_TASK_TELEMETRY_BURST
#define APP_TASK_TELEMETRY_BURST 1u
#endif

#define APP_TASK_FOC_TICKS_PER_ITERATION 8u

_Static_assert(APP_TASK_TELEMETRY_BURST >= 1u &&
               APP_TASK_FOC_TICKS_PER_ITERATION % APP_TASK_TELEMETRY_BURST == 0u,
               "APP_TASK_TELEMETRY_BURST precisa dividir os 8 ticks da iteracao (1, 2, 4 ou 8)");

static IWDG_HandleTypeDef *s_hiwdg = NULL;

void AppTask_Init(IWDG_HandleTypeDef *hiwdg)
{
    s_hiwdg = hiwdg;
}

void AppTask_Run(void)
{

    static uint32_t tempSampleCount = 0;

    static float lastEncAngle = 0.0f;

    static uint32_t lastFocTick = 0;

    static uint32_t lastBurstOverruns = 0;
    for(;;)
    {
        liveWatchCounter++;
        HAL_IWDG_Refresh(s_hiwdg);

        if (Drv8301_ConsumeFaultPending())
        {
            if (!Drv8301_HandleFault())
            {
                Drv8301_RequeueFaultPending();
            }
        }
        SensorData_Signals sd;

        if (++tempSampleCount >= 100)
        {
            tempSampleCount = 0;
            SensorData_SampleTemperatures(&sd);
        }
        SensorData_Sample(&sd);

        uint32_t sampleTick;

        if (StateMachine_GetState() != STATE_RUN)
        {
            bool encOk = Encoder_ReadAngle(&lastEncAngle);
            MotorCalib_SetEncoderAngle(lastEncAngle, encOk);
        }

        StateMachine_FaultCause protCause = Protections_CheckBusVoltage(sd.vbus);
        if (protCause != FAULT_CAUSE_NONE)
        {
            StateMachine_TriggerFault(protCause);
        }
        protCause = Protections_CheckOvercurrent(sd.ib, sd.ic);
        if (protCause != FAULT_CAUSE_NONE)
        {
            StateMachine_TriggerFault(protCause);
        }
        protCause = Protections_CheckOvertemperature(sd.m0Temp, sd.auxTemp);
        if (protCause != FAULT_CAUSE_NONE)
        {
            StateMachine_TriggerFault(protCause);

            Brake_Inhibit();
        }

        uint32_t focTick = Foc_GetTick();
        if (focTick == lastFocTick)
        {
            Brake_ForceOff();
        }
        lastFocTick = focTick;

        if (Foc_ConsumeEncoderFault())
        {
            StateMachine_TriggerFault(FAULT_CAUSE_ENCODER);
        }
        StateMachine_Update();

        uint32_t burstOverruns = Encoder_GetBurstOverrunCount();
        if (burstOverruns != lastBurstOverruns)
        {
            SEGGER_RTT_printf(0, "encoder: %u rajada(s) estouraram o tick\n",
                              (unsigned)burstOverruns);
            lastBurstOverruns = burstOverruns;
        }

        bool inRun = (StateMachine_GetState() == STATE_RUN);
        MotorCalib_AppliedOutputs calibOut = MotorCalib_GetAppliedOutputs();

        Foc_RunDebug runDebug;
        do
        {
            sampleTick = Foc_GetTick();
            runDebug = Foc_GetRunDebug();
        } while (sampleTick != Foc_GetTick());

        float thetaEncElecRad = inRun
            ? Foc_ElecAngle(Encoder_GetRunAngleRad(), MotorCalib_GetResults().encoderOffsetRad)
            : 0.0f;

        Telemetry_Signals sig = {
            .ib = sd.ib,
            .ic = sd.ic,
            .vbus = sd.vbus,
            .m0Temp = sd.m0Temp,
            .auxTemp = sd.auxTemp,
            .state = (uint8_t)StateMachine_GetState(),
            .faultCause = (uint8_t)StateMachine_GetFaultCause(),
            .fault_sr1 = Drv8301_GetLastFault().raw_status1,
            .fault_cnt = Drv8301_GetFaultCount(),
            .encAngle = inRun ? Encoder_GetRunAngleRad() : lastEncAngle,
            .encEf = Encoder_GetLastEf() ? 1u : 0u,
            .encErrCount = Encoder_GetErrorCount(),
            .dutyA = inRun ? runDebug.dutyA : calibOut.dutyA,
            .dutyB = inRun ? runDebug.dutyB : calibOut.dutyB,
            .dutyC = inRun ? runDebug.dutyC : calibOut.dutyC,
            .voltA = inRun ? runDebug.voltA : calibOut.voltA,
            .voltB = inRun ? runDebug.voltB : calibOut.voltB,
            .voltC = inRun ? runDebug.voltC : calibOut.voltC,
            .thetaCmdRad = inRun ? runDebug.thetaCmdRad : 0.0f,
            .thetaEncElecRad = thetaEncElecRad,
            .fromMeasurementAlpha = inRun ? runDebug.fromMeasurementAlpha : 0.0f,
            .fromMeasurementBeta = inRun ? runDebug.fromMeasurementBeta : 0.0f,
            .commandedAlpha = inRun ? runDebug.commandedAlpha : 0.0f,
            .commandedBeta = inRun ? runDebug.commandedBeta : 0.0f,
            .measuredD = inRun ? runDebug.measuredD : 0.0f,
            .measuredQ = inRun ? runDebug.measuredQ : 0.0f,
            .idRef = inRun ? runDebug.idRef : 0.0f,
            .iqRef = inRun ? runDebug.iqRef : 0.0f,
            .vd = inRun ? runDebug.vd : 0.0f,
            .vq = inRun ? runDebug.vq : 0.0f,
            .omegaE = inRun ? runDebug.omegaE : 0.0f,
            .saturated = (inRun && runDebug.saturated) ? 1u : 0u,
            .brakeDuty = Brake_GetDuty(),
            .omegaRef = inRun ? runDebug.omegaRef : 0.0f,
            .runNumber = (StateMachine_GetRunCount() > 0xFFFFu) ? 0xFFFFu
                                                                : (uint16_t)StateMachine_GetRunCount(),
#if FOC_RUN_MODE == FOC_RUN_MODE_SPEED
            .controller = inRun ? SpeedLoop_GetController() : 0xFFu,
#else
            .controller = 0xFFu,
#endif
        };

        Telemetry_Signals dumpSig;
        uint32_t dumpTick;

        if ((!inRun && StepCapture_NextDumpRecord(&dumpSig, &dumpTick)) ||
            SpeedCapture_NextDumpRecord(&dumpSig, &dumpTick, inRun))
        {
            Telemetry_Sample(&dumpSig, dumpTick, true);
        }
        else
        {
            Telemetry_Sample(&sig, sampleTick, false);
            for (uint32_t burst = 1u; burst < APP_TASK_TELEMETRY_BURST; burst++)
            {
                Telemetry_Sample(&sig,
                                 sampleTick + burst * (APP_TASK_FOC_TICKS_PER_ITERATION /
                                                       APP_TASK_TELEMETRY_BURST),
                                 false);
            }
        }
        osDelay(1);
    }
}
