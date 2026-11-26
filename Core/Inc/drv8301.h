

#ifndef DRV8301_H
#define DRV8301_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    DRV8301_GATE_CURRENT_1_7A = 0,
    DRV8301_GATE_CURRENT_0_7A,
    DRV8301_GATE_CURRENT_0_25A,
} Drv8301_GateCurrent;

typedef enum
{
    DRV8301_PWM_MODE_6_INPUTS = 0,
    DRV8301_PWM_MODE_3_INPUTS,
} Drv8301_PwmMode;

typedef enum
{
    DRV8301_OCP_MODE_CURRENT_LIMIT = 0,
    DRV8301_OCP_MODE_LATCH_SHUTDOWN,
    DRV8301_OCP_MODE_REPORT_ONLY,
    DRV8301_OCP_MODE_DISABLED,
} Drv8301_OcpMode;

typedef enum
{
    DRV8301_GAIN_10VV = 0,
    DRV8301_GAIN_20VV,
    DRV8301_GAIN_40VV,
    DRV8301_GAIN_80VV,
} Drv8301_Gain;

typedef enum
{
    DRV8301_OC_ADJ_0_060V = 0, DRV8301_OC_ADJ_0_068V, DRV8301_OC_ADJ_0_076V,
    DRV8301_OC_ADJ_0_086V,     DRV8301_OC_ADJ_0_097V, DRV8301_OC_ADJ_0_109V,
    DRV8301_OC_ADJ_0_123V,     DRV8301_OC_ADJ_0_138V, DRV8301_OC_ADJ_0_155V,
    DRV8301_OC_ADJ_0_175V,     DRV8301_OC_ADJ_0_197V, DRV8301_OC_ADJ_0_222V,
    DRV8301_OC_ADJ_0_250V,     DRV8301_OC_ADJ_0_282V, DRV8301_OC_ADJ_0_317V,
    DRV8301_OC_ADJ_0_358V,     DRV8301_OC_ADJ_0_403V, DRV8301_OC_ADJ_0_454V,
    DRV8301_OC_ADJ_0_511V,     DRV8301_OC_ADJ_0_576V, DRV8301_OC_ADJ_0_648V,
    DRV8301_OC_ADJ_0_730V,     DRV8301_OC_ADJ_0_822V, DRV8301_OC_ADJ_0_926V,
    DRV8301_OC_ADJ_1_043V,     DRV8301_OC_ADJ_1_175V, DRV8301_OC_ADJ_1_324V,
    DRV8301_OC_ADJ_1_491V,
    DRV8301_OC_ADJ_1_679V,
    DRV8301_OC_ADJ_1_892V,
    DRV8301_OC_ADJ_2_131V,
    DRV8301_OC_ADJ_2_400V,
} Drv8301_OcAdjSet;

typedef struct
{
    Drv8301_GateCurrent gate_current;
    Drv8301_PwmMode     pwm_mode;
    Drv8301_OcpMode     ocp_mode;
    Drv8301_OcAdjSet    oc_adj_set;
    Drv8301_Gain        gain;
    bool                dc_cal_ch1;
    bool                dc_cal_ch2;
} Drv8301_Config;

typedef struct
{
    uint16_t raw_status1;
    uint16_t raw_status2;
    bool fault, gvdd_uv, pvdd_uv, otsd, otw;
    bool fetha_oc, fetla_oc, fethb_oc, fetlb_oc, fethc_oc, fetlc_oc;
    bool gvdd_ov;
} Drv8301_FaultInfo;

bool Drv8301_Init(const Drv8301_Config* config);

bool Drv8301_HandleFault(void);

bool Drv8301_ConsumeFaultPending(void);

void Drv8301_RequeueFaultPending(void);

Drv8301_FaultInfo Drv8301_GetLastFault(void);

bool Drv8301_IsFaultActive(void);

uint32_t Drv8301_GetFaultCount(void);

float Drv8301_GainToVV(Drv8301_Gain gain);

bool Drv8301_SetDcCal(bool enable);

#endif
