#include "drv8301.h"

#include <stddef.h>

#include "SEGGER_RTT.h"
#include "encoder.h"
#include "main.h"

#define DRV8301_REG_STATUS1  0x0u
#define DRV8301_REG_STATUS2  0x1u
#define DRV8301_REG_CONTROL1 0x2u
#define DRV8301_REG_CONTROL2 0x3u

#define DRV8301_RW_WRITE 0u
#define DRV8301_RW_READ  1u
#define DRV8301_DATA_MASK 0x07FFu

#define DRV8301_SPI_TIMEOUT_MS 10u

#define DRV8301_SPI_READY_DELAY_MS 10u

#define DRV8301_EN_GATE_RESET_DELAY_MS 2u

#define DRV8301_WRITE_RETRY_MAX 3

static Drv8301_FaultInfo lastFault;

static Drv8301_Config activeConfig;
static bool activeConfigValid;

static volatile uint32_t faultCount;

static volatile bool faultPending;

static uint16_t Drv8301_BuildWord(uint16_t rw, uint16_t addr, uint16_t data)
{
    return (uint16_t)((rw << 15) | ((addr & 0xFu) << 11) | (data & DRV8301_DATA_MASK));
}

static bool Drv8301_Transfer(uint16_t tx, uint16_t* rx)
{
    uint16_t rxLocal = 0xFFFFu;
    HAL_GPIO_WritePin(M0_nCS_GPIO_Port, M0_nCS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, (uint8_t*)&tx,
                                                       (uint8_t*)&rxLocal, 1,
                                                       DRV8301_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(M0_nCS_GPIO_Port, M0_nCS_Pin, GPIO_PIN_SET);
    if (rx != NULL)
    {
        *rx = rxLocal;
    }
    return status == HAL_OK;
}

static bool Drv8301_ReadRegister(uint16_t addr, uint16_t* data)
{
    uint16_t cmd = Drv8301_BuildWord(DRV8301_RW_READ, addr, 0);
    uint16_t rx;
    if (!Drv8301_Transfer(cmd, NULL) || !Drv8301_Transfer(cmd, &rx))
    {
        return false;
    }
    *data = rx & DRV8301_DATA_MASK;
    return true;
}

static bool Drv8301_WriteRegister(uint16_t addr, uint16_t data)
{
    return Drv8301_Transfer(Drv8301_BuildWord(DRV8301_RW_WRITE, addr, data), NULL);
}

static uint16_t Drv8301_BuildControl1(const Drv8301_Config* config)
{
    return (uint16_t)((uint16_t)config->gate_current |
                      ((uint16_t)config->pwm_mode << 3) |
                      ((uint16_t)config->ocp_mode << 4) |
                      ((uint16_t)config->oc_adj_set << 6));
}

static uint16_t Drv8301_BuildControl2(const Drv8301_Config* config)
{
    return (uint16_t)(((uint16_t)config->gain << 2) |
                      ((config->dc_cal_ch1 ? 1u : 0u) << 4) |
                      ((config->dc_cal_ch2 ? 1u : 0u) << 5));
}

static Drv8301_FaultInfo Drv8301_DecodeStatus(uint16_t s1, uint16_t s2)
{
    Drv8301_FaultInfo f = {
        .raw_status1 = s1,
        .raw_status2 = s2,
        .fault    = (s1 >> 10) & 1u,
        .gvdd_uv  = (s1 >> 9) & 1u,
        .pvdd_uv  = (s1 >> 8) & 1u,
        .otsd     = (s1 >> 7) & 1u,
        .otw      = (s1 >> 6) & 1u,
        .fetha_oc = (s1 >> 5) & 1u,
        .fetla_oc = (s1 >> 4) & 1u,
        .fethb_oc = (s1 >> 3) & 1u,
        .fetlb_oc = (s1 >> 2) & 1u,
        .fethc_oc = (s1 >> 1) & 1u,
        .fetlc_oc = (s1 >> 0) & 1u,
        .gvdd_ov  = (s2 >> 7) & 1u,
    };
    return f;
}

static void Drv8301_LogStatus(const char* prefix, const Drv8301_FaultInfo* f)
{
    SEGGER_RTT_printf(0, "%s: sr1=0x%04x sr2=0x%04x", prefix,
                      f->raw_status1, f->raw_status2);
    if (f->fault)    { SEGGER_RTT_WriteString(0, " FAULT"); }
    if (f->gvdd_uv)  { SEGGER_RTT_WriteString(0, " GVDD_UV"); }
    if (f->pvdd_uv)  { SEGGER_RTT_WriteString(0, " PVDD_UV"); }
    if (f->otsd)     { SEGGER_RTT_WriteString(0, " OTSD"); }
    if (f->otw)      { SEGGER_RTT_WriteString(0, " OTW"); }
    if (f->fetha_oc) { SEGGER_RTT_WriteString(0, " FETHA_OC"); }
    if (f->fetla_oc) { SEGGER_RTT_WriteString(0, " FETLA_OC"); }
    if (f->fethb_oc) { SEGGER_RTT_WriteString(0, " FETHB_OC"); }
    if (f->fetlb_oc) { SEGGER_RTT_WriteString(0, " FETLB_OC"); }
    if (f->fethc_oc) { SEGGER_RTT_WriteString(0, " FETHC_OC"); }
    if (f->fetlc_oc) { SEGGER_RTT_WriteString(0, " FETLC_OC"); }
    if (f->gvdd_ov)  { SEGGER_RTT_WriteString(0, " GVDD_OV"); }
    SEGGER_RTT_WriteString(0, "\n");
}

bool Drv8301_Init(const Drv8301_Config* config)
{

    HAL_GPIO_WritePin(M0_nCS_GPIO_Port, M0_nCS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(EN_GATE_GPIO_Port, EN_GATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(DRV8301_EN_GATE_RESET_DELAY_MS);
    HAL_GPIO_WritePin(EN_GATE_GPIO_Port, EN_GATE_Pin, GPIO_PIN_SET);
    HAL_Delay(DRV8301_SPI_READY_DELAY_MS);

    uint16_t s1;
    uint16_t s2;
    if (!Drv8301_ReadRegister(DRV8301_REG_STATUS1, &s1) ||
        !Drv8301_ReadRegister(DRV8301_REG_STATUS2, &s2))
    {
        SEGGER_RTT_WriteString(0, "drv8301: falha de SPI lendo status inicial\n");
        return false;
    }
    lastFault = Drv8301_DecodeStatus(s1, s2);
    Drv8301_LogStatus("drv8301 init", &lastFault);
    SEGGER_RTT_printf(0, "drv8301: device id=%u\n", (unsigned)(s2 & 0xFu));

    uint16_t cr1 = Drv8301_BuildControl1(config);
    uint16_t cr2 = Drv8301_BuildControl2(config);
    for (int attempt = 0; attempt < DRV8301_WRITE_RETRY_MAX; ++attempt)
    {
        uint16_t rb1;
        uint16_t rb2;
        bool ok = Drv8301_WriteRegister(DRV8301_REG_CONTROL1, cr1) &&
                  Drv8301_WriteRegister(DRV8301_REG_CONTROL2, cr2) &&
                  Drv8301_ReadRegister(DRV8301_REG_CONTROL1, &rb1) &&
                  Drv8301_ReadRegister(DRV8301_REG_CONTROL2, &rb2);
        if (ok && rb1 == cr1 && rb2 == cr2)
        {
            SEGGER_RTT_printf(0, "drv8301: config ok (cr1=0x%04x cr2=0x%04x)\n",
                              cr1, cr2);
            activeConfig = *config;
            activeConfigValid = true;
            return true;
        }
    }
    SEGGER_RTT_WriteString(0, "drv8301: read-back da config divergente\n");
    return false;
}

bool Drv8301_HandleFault(void)
{
    if (!Encoder_ReserveSpi3ForBlockingAccess())
    {
        SEGGER_RTT_WriteString(0,
            "drv8301: SPI3 ocupado (DMA do encoder) - fault fica pro proximo tick\n");
        return false;
    }

    uint16_t s1;
    uint16_t s2;
    bool readOk = Drv8301_ReadRegister(DRV8301_REG_STATUS1, &s1) &&
                  Drv8301_ReadRegister(DRV8301_REG_STATUS2, &s2);
    Encoder_ReleaseSpi3();

    if (!readOk)
    {
        SEGGER_RTT_WriteString(0, "drv8301 FAULT: falha de SPI lendo status\n");
        return true;
    }
    lastFault = Drv8301_DecodeStatus(s1, s2);
    Drv8301_LogStatus("drv8301 FAULT", &lastFault);
    if ((s1 & DRV8301_DATA_MASK) == 0u && !lastFault.gvdd_ov)
    {
        SEGGER_RTT_WriteString(0,
            "drv8301: nenhum bit de status setado - provavel DVDD_UV\n");
    }
    return true;
}

Drv8301_FaultInfo Drv8301_GetLastFault(void)
{
    return lastFault;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == nFAULT_Pin)
    {
        faultCount++;
        faultPending = true;
    }
}

bool Drv8301_ConsumeFaultPending(void)
{
    if (faultPending)
    {
        faultPending = false;
        return true;
    }
    return false;
}

void Drv8301_RequeueFaultPending(void)
{
    faultPending = true;
}

float Drv8301_GainToVV(Drv8301_Gain gain)
{
    switch (gain)
    {
    case DRV8301_GAIN_20VV: return 20.0f;
    case DRV8301_GAIN_40VV: return 40.0f;
    case DRV8301_GAIN_80VV: return 80.0f;
    case DRV8301_GAIN_10VV:
    default:                return 10.0f;
    }
}

bool Drv8301_SetDcCal(bool enable)
{
    if (!activeConfigValid)
    {
        SEGGER_RTT_WriteString(0, "drv8301: SetDcCal antes de Init valido\n");
        return false;
    }
    Drv8301_Config cfg = activeConfig;
    cfg.dc_cal_ch1 = enable;
    cfg.dc_cal_ch2 = enable;
    uint16_t cr2 = Drv8301_BuildControl2(&cfg);
    for (int attempt = 0; attempt < DRV8301_WRITE_RETRY_MAX; ++attempt)
    {
        uint16_t rb2;
        if (Drv8301_WriteRegister(DRV8301_REG_CONTROL2, cr2) &&
            Drv8301_ReadRegister(DRV8301_REG_CONTROL2, &rb2) && rb2 == cr2)
        {
            activeConfig = cfg;
            return true;
        }
    }
    SEGGER_RTT_printf(0, "drv8301: read-back do DC_CAL divergente (cr2=0x%04x)\n", cr2);
    return false;
}

bool Drv8301_IsFaultActive(void)
{
    return HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_RESET;
}

uint32_t Drv8301_GetFaultCount(void)
{
    return faultCount;
}
