#include "sensor_data.h"

#include <stdbool.h>
#include <stdio.h>

#include "SEGGER_RTT.h"
#include "foc.h"
#include "main.h"
#include "ntc.h"

#ifndef SENSOR_DATA_ADC_VREF
#define SENSOR_DATA_ADC_VREF 3.3f
#endif
#ifndef SENSOR_DATA_ADC_MAX_CODE
#define SENSOR_DATA_ADC_MAX_CODE 4095.0f
#endif

#ifndef SENSOR_DATA_VBUS_R_TOP_OHM
#define SENSOR_DATA_VBUS_R_TOP_OHM 18000.0f
#endif
#ifndef SENSOR_DATA_VBUS_R_BOTTOM_OHM
#define SENSOR_DATA_VBUS_R_BOTTOM_OHM 1000.0f
#endif
#ifndef SENSOR_DATA_VBUS_GAIN_CORR
#define SENSOR_DATA_VBUS_GAIN_CORR 1.0f
#endif
#ifndef SENSOR_DATA_VBUS_OFFSET_V
#define SENSOR_DATA_VBUS_OFFSET_V 0.0f
#endif

#ifndef SENSOR_DATA_IB_SHUNT_OHM
#define SENSOR_DATA_IB_SHUNT_OHM 0.000541f
#endif
#ifndef SENSOR_DATA_IC_SHUNT_OHM
#define SENSOR_DATA_IC_SHUNT_OHM 0.000575f
#endif
#define SENSOR_DATA_OFFSET_DEFAULT_CODE 2048.0f

#ifndef SENSOR_DATA_OFFSET_CALIB_SAMPLES
#define SENSOR_DATA_OFFSET_CALIB_SAMPLES 200u
#endif
#ifndef SENSOR_DATA_OFFSET_CALIB_SAMPLE_DELAY_MS
#define SENSOR_DATA_OFFSET_CALIB_SAMPLE_DELAY_MS 1u
#endif

#ifndef SENSOR_DATA_OFFSET_PLAUSIBLE_MIN
#define SENSOR_DATA_OFFSET_PLAUSIBLE_MIN 1536.0f
#endif
#ifndef SENSOR_DATA_OFFSET_PLAUSIBLE_MAX
#define SENSOR_DATA_OFFSET_PLAUSIBLE_MAX 2560.0f
#endif

static volatile uint32_t latestVbusRaw;
static volatile uint32_t latestIbRaw;
static volatile uint32_t latestIcRaw;
static volatile uint32_t latestM0TempRaw;
static volatile uint32_t latestAuxTempRaw;

static float ibOffsetCode;
static float icOffsetCode;
static float shuntAmpGainVv;

static float latestM0TempC;
static float latestAuxTempC;

void SensorData_Init(float shunt_amp_gain_vv)
{
    shuntAmpGainVv = shunt_amp_gain_vv;
    ibOffsetCode = SENSOR_DATA_OFFSET_DEFAULT_CODE;
    icOffsetCode = SENSOR_DATA_OFFSET_DEFAULT_CODE;
    latestVbusRaw = 0;
    latestIbRaw = 0;
    latestIcRaw = 0;
    latestM0TempRaw = 0;
    latestAuxTempRaw = 0;
    latestM0TempC = 0.0f;
    latestAuxTempC = 0.0f;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1)
    {
        latestVbusRaw = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
        latestIbRaw = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
        latestIcRaw = HAL_ADCEx_InjectedGetValue(&hadc3, ADC_INJECTED_RANK_1);
        latestM0TempRaw = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
        latestAuxTempRaw = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);

        Foc_OnJeoc();
    }
}

void SensorData_CalibrateOffsets(void)
{
    uint32_t sumIb = 0;
    uint32_t sumIc = 0;
    for (uint32_t i = 0; i < SENSOR_DATA_OFFSET_CALIB_SAMPLES; ++i)
    {
        HAL_Delay(SENSOR_DATA_OFFSET_CALIB_SAMPLE_DELAY_MS);
        sumIb += latestIbRaw;
        sumIc += latestIcRaw;
    }
    float avgIb = (float)sumIb / (float)SENSOR_DATA_OFFSET_CALIB_SAMPLES;
    float avgIc = (float)sumIc / (float)SENSOR_DATA_OFFSET_CALIB_SAMPLES;
    bool ibOk = (avgIb >= SENSOR_DATA_OFFSET_PLAUSIBLE_MIN) && (avgIb <= SENSOR_DATA_OFFSET_PLAUSIBLE_MAX);
    bool icOk = (avgIc >= SENSOR_DATA_OFFSET_PLAUSIBLE_MIN) && (avgIc <= SENSOR_DATA_OFFSET_PLAUSIBLE_MAX);
    if (ibOk)
    {
        ibOffsetCode = avgIb;
    }
    if (icOk)
    {
        icOffsetCode = avgIc;
    }

    char line[96];
    int len = snprintf(line, sizeof(line), "sensor_data: offset ib=%.2f%s ic=%.2f%s\n",
                       (double)avgIb, ibOk ? "" : " IMPLAUSIVEL(mantido)",
                       (double)avgIc, icOk ? "" : " IMPLAUSIVEL(mantido)");
    if (len > 0)
    {
        SEGGER_RTT_WriteString(0, line);
    }
}

void SensorData_Sample(SensorData_Signals* out)
{
    const float codeToVolts = SENSOR_DATA_ADC_VREF / SENSOR_DATA_ADC_MAX_CODE;
    out->vbus = (float)latestVbusRaw * codeToVolts *
                    ((SENSOR_DATA_VBUS_R_TOP_OHM + SENSOR_DATA_VBUS_R_BOTTOM_OHM) /
                     SENSOR_DATA_VBUS_R_BOTTOM_OHM) *
                    SENSOR_DATA_VBUS_GAIN_CORR +
                SENSOR_DATA_VBUS_OFFSET_V;
    out->ib = ((float)latestIbRaw - ibOffsetCode) * codeToVolts /
              (SENSOR_DATA_IB_SHUNT_OHM * shuntAmpGainVv);
    out->ic = ((float)latestIcRaw - icOffsetCode) * codeToVolts /
              (SENSOR_DATA_IC_SHUNT_OHM * shuntAmpGainVv);
    out->m0Temp = latestM0TempC;
    out->auxTemp = latestAuxTempC;
}

void SensorData_SampleTemperatures(SensorData_Signals* out)
{
    const float codeToVolts = SENSOR_DATA_ADC_VREF / SENSOR_DATA_ADC_MAX_CODE;

    latestM0TempC = Ntc_VoltageToCelsius((float)latestM0TempRaw * codeToVolts);
    latestAuxTempC = Ntc_VoltageToCelsius((float)latestAuxTempRaw * codeToVolts);

    out->m0Temp = latestM0TempC;
    out->auxTemp = latestAuxTempC;
}
