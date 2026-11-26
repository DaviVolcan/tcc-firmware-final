#include "encoder.h"

#include <math.h>
#include <stddef.h>

#include "SEGGER_RTT.h"
#include "encoder_angle.h"
#include "main.h"
#include "speed_loop.h"
#include "velocity_pll.h"

#define AS5047P_REG_ANGLECOM 0x3FFFu

#define AS5047P_REG_DIAAGC   0x3FFCu
#define AS5047P_REG_MAG      0x3FFDu

#define AS5047P_FRAME_PAR_MASK  (1u << 15)
#define AS5047P_FRAME_RW_MASK   (1u << 14)
#define AS5047P_FRAME_DATA_MASK 0x3FFFu

#define ENCODER_SPI_TIMEOUT_MS 10u

static uint32_t errorCount;
static bool lastEf;

static EncoderAngle_RunState runState;
static uint16_t runTxCmd;
static uint16_t runRxFrame;
static volatile bool spi3ReservedForTask;

static bool runArmed;

static bool runArmedWarningLogged;

static uint32_t runStaleTicks;

static uint16_t runBurst[ENCODER_OVERSAMPLE];
static volatile uint8_t runBurstIndex;
static volatile bool runBurstActive;
static uint32_t burstOverrunCount;

static uint32_t runTickCount;
static uint32_t runBurstStartTick;
static uint32_t runLastSampleTick;

static VelocityPll_State pllPure;
static VelocityPll_State pllFf;

static volatile float runIqA;
static volatile uint8_t velocitySource = ENCODER_VELOCITY_SOURCE;

_Static_assert(2.0f * VELOCITY_PLL_BW_RADS * ENCODER_RUN_DT_S < 1.0f,
               "VELOCITY_PLL_BW_RADS alto demais para ENCODER_RUN_DT_S");
_Static_assert(2.0f * VELOCITY_PLL_FF_BW_RADS * ENCODER_RUN_DT_S < 1.0f,
               "VELOCITY_PLL_FF_BW_RADS alto demais para ENCODER_RUN_DT_S");

#if ENCODER_JITTER_TEST
static uint32_t jitterLastLatchCycles;
static bool jitterHaveLatch;
static float jitterLastUs;
static float jitterWorstUs;
static uint32_t jitterCallCount;

static void Encoder_JitterOnLatch(uint32_t nowCycles)
{
    if (jitterHaveLatch)
    {
        const float tickCycles = (float)SystemCoreClock / 8000.0f;
        const float interval = (float)(nowCycles - jitterLastLatchCycles);
        const float ticks = floorf(interval / tickCycles + 0.5f);
        const float devUs = (interval - ticks * tickCycles) / ((float)SystemCoreClock / 1e6f);
        jitterLastUs = devUs;
        if (fabsf(devUs) > fabsf(jitterWorstUs))
        {
            jitterWorstUs = devUs;
        }
    }
    jitterLastLatchCycles = nowCycles;
    jitterHaveLatch = true;
}

float Encoder_GetJitterDiagUs(void)
{
    jitterCallCount++;
    return ((jitterCallCount % 800u) < 8u) ? jitterWorstUs : jitterLastUs;
}
#endif

static uint32_t csHighSinceCycles;

static void Encoder_CsHigh(void)
{
    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
    csHighSinceCycles = DWT->CYCCNT;
}

static void Encoder_CsLow(void)
{
    const uint32_t minCycles = (ENCODER_CS_HIGH_MIN_NS * (SystemCoreClock / 1000000u)) / 1000u;
    while ((DWT->CYCCNT - csHighSinceCycles) < minCycles)
    {
    }
    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_RESET);
}

static uint16_t AS5047P_BuildReadCommand(uint16_t addr)
{
    uint16_t frame = (uint16_t)(AS5047P_FRAME_RW_MASK | (addr & AS5047P_FRAME_DATA_MASK));
    bool needsParity = (__builtin_popcount(frame) % 2) != 0;
    return (uint16_t)(frame | (needsParity ? AS5047P_FRAME_PAR_MASK : 0u));
}

static bool Encoder_Transfer(uint16_t tx, uint16_t* rx)
{
    uint16_t rxLocal = 0xFFFFu;
    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, (uint8_t*)&tx,
                                                       (uint8_t*)&rxLocal, 1,
                                                       ENCODER_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
    if (rx != NULL)
    {
        *rx = rxLocal;
    }
    return status == HAL_OK;
}

static bool AS5047P_ReadRaw(uint16_t addr, uint16_t* rawFrame)
{
    uint16_t cmd = AS5047P_BuildReadCommand(addr);
    uint16_t rx;
    if (!Encoder_Transfer(cmd, NULL) || !Encoder_Transfer(cmd, &rx))
    {
        return false;
    }
    *rawFrame = rx;
    return true;
}

static void Encoder_CheckMagnet(void)
{
    if (!Encoder_ReserveSpi3ForBlockingAccess())
    {
        SEGGER_RTT_WriteString(0, "encoder: SPI3 ocupado, diagnostico do ima nao lido\n");
        return;
    }
    uint16_t diagFrame = 0u;
    uint16_t magFrame = 0u;
    bool readOk = AS5047P_ReadRaw(AS5047P_REG_DIAAGC, &diagFrame) &&
                  AS5047P_ReadRaw(AS5047P_REG_MAG, &magFrame);
    Encoder_ReleaseSpi3();

    uint16_t diagData = 0u;
    uint16_t magData = 0u;
    bool ef = false;
    if (!readOk || !EncoderAngle_DecodeRegister(diagFrame, &diagData, &ef) ||
        !EncoderAngle_DecodeRegister(magFrame, &magData, &ef))
    {
        errorCount++;
        SEGGER_RTT_WriteString(0, "encoder: falha ao ler DIAAGC/MAG (SPI ou parity/EF)\n");
        return;
    }

    EncoderAngle_Diag diag = EncoderAngle_ParseDiag(diagData);
    SEGGER_RTT_printf(0, "encoder: ima AGC=%u/255 MAG=%u MAGL=%u MAGH=%u COF=%u LF=%u -> %s\n",
                      (unsigned)diag.agc, (unsigned)magData, (unsigned)diag.magLow,
                      (unsigned)diag.magHigh, (unsigned)diag.cordicOverflow,
                      (unsigned)diag.offsetLoopReady,
                      EncoderAngle_DiagSignalOk(&diag) ? "OK"
                      : diag.magLow                    ? "CAMPO FRACO (ima longe, angulo mais ruidoso)"
                      : diag.magHigh                   ? "CAMPO FORTE (ima perto, mais nao-linearidade)"
                      : diag.cordicOverflow            ? "COF (angulo nao confiavel)"
                                                       : "LF pendente (offset interno nao terminou)");
}

void Encoder_Init(void)
{

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    VelocityPll_Init(&pllPure, VELOCITY_PLL_BW_RADS, 0.0f, 0.0f);

    VelocityPll_Init(&pllFf, VELOCITY_PLL_FF_BW_RADS,
                     SPEED_LOOP_KT_NM_PER_A / ENCODER_PLL_FF_INERTIA_KGM2,
                     VELOCITY_PLL_FF_HP_HZ);

    float angle = 0.0f;
    if (Encoder_ReadAngle(&angle))
    {
        SEGGER_RTT_printf(0, "encoder: init ok, angle=%d mrad\n",
                          (int)(angle * 1000.0f));
    }
    else
    {
        SEGGER_RTT_WriteString(0,
            "encoder: sondagem inicial falhou (SPI ou parity/EF)\n");
    }

    SEGGER_RTT_printf(0, "encoder: %u leitura(s) por tick em RUN (ENCODER_OVERSAMPLE)\n",
                      (unsigned)ENCODER_OVERSAMPLE);
    Encoder_CheckMagnet();
}

bool Encoder_ReadAngle(float* angle_rad)
{

    if (!Encoder_ReserveSpi3ForBlockingAccess())
    {
        errorCount++;
        return false;
    }

    uint16_t rawFrame;
    bool readOk = AS5047P_ReadRaw(AS5047P_REG_ANGLECOM, &rawFrame);
    Encoder_ReleaseSpi3();

    if (!readOk)
    {
        errorCount++;
        return false;
    }
    if (!EncoderAngle_DecodeFrame(rawFrame, angle_rad, &lastEf))
    {
        errorCount++;
        return false;
    }
    return true;
}

uint32_t Encoder_GetErrorCount(void)
{
    return errorCount;
}

bool Encoder_GetLastEf(void)
{
    return lastEf;
}

static bool Encoder_StartRunDmaTransfer(void)
{

    if (hspi3.hdmatx->State != HAL_DMA_STATE_READY)
    {
        HAL_DMA_IRQHandler(hspi3.hdmatx);
        HAL_NVIC_ClearPendingIRQ(DMA1_Stream5_IRQn);
    }
    Encoder_CsLow();
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(&hspi3, (uint8_t*)&runTxCmd,
                                                            (uint8_t*)&runRxFrame, 1);
    if (status == HAL_OK)
    {
        return true;
    }
    errorCount++;
    if (status == HAL_ERROR)
    {

        Encoder_CsHigh();
        (void)HAL_DMA_Abort(hspi3.hdmarx);
        CLEAR_BIT(hspi3.Instance->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
        hspi3.State = HAL_SPI_STATE_READY;
    }
    return false;
}

static void Encoder_StartBurst(void)
{
    runBurstIndex = 0u;
    runBurstStartTick = runTickCount;
    runBurstActive = true;
    if (!Encoder_StartRunDmaTransfer())
    {
        runBurstActive = false;
    }
}

static void Encoder_FinishBurst(void)
{
    const uint8_t n = runBurstIndex;
    float angle;
    bool ef = false;
#if ENCODER_BURST_USE_LAST
    const uint8_t good = EncoderAngle_BurstToAngle(&runBurst[n - 1u], 1u, &angle, &ef);
    errorCount += (uint32_t)(1u - good);
#else
    const uint8_t good = EncoderAngle_BurstToAngle(runBurst, n, &angle, &ef);
    errorCount += (uint32_t)(n - good);
#endif
    if (good > 0u)
    {
        const float dtSec = (float)(runBurstStartTick - runLastSampleTick) * ENCODER_RUN_DT_S;
        EncoderAngle_RunStateUpdate(&runState, angle, dtSec);
        VelocityPll_Update(&pllPure, angle, runIqA, dtSec);
        VelocityPll_Update(&pllFf, angle, runIqA, dtSec);
        runLastSampleTick = runBurstStartTick;
        runStaleTicks = 0u;
    }
    lastEf = ef;
    runBurstActive = false;
}

void Encoder_BeginRunSampling(void)
{

    if (!Encoder_ReserveSpi3ForBlockingAccess())
    {
        SEGGER_RTT_WriteString(0,
            "encoder: SPI3 ocupado ao iniciar sampling de STATE_RUN - "
            "pipeline nao armado, chamador deve tentar de novo\n");
        runArmed = false;
        return;
    }
    EncoderAngle_RunStateInit(&runState);
    VelocityPll_Reset(&pllPure);
    VelocityPll_Reset(&pllFf);
    runIqA = 0.0f;
    velocitySource = ENCODER_VELOCITY_SOURCE;
    runTxCmd = AS5047P_BuildReadCommand(AS5047P_REG_ANGLECOM);
    runStaleTicks = 0u;
    runArmedWarningLogged = false;
    runBurstActive = false;
    runBurstIndex = 0u;
    runTickCount = 0u;
    runLastSampleTick = 0u;
#if ENCODER_JITTER_TEST
    jitterHaveLatch = false;
    jitterLastUs = 0.0f;
    jitterWorstUs = 0.0f;
#endif

    (void)Encoder_Transfer(runTxCmd, NULL);
    csHighSinceCycles = DWT->CYCCNT;
    Encoder_ReleaseSpi3();

    Encoder_StartBurst();
    const uint32_t start = DWT->CYCCNT;
    const uint32_t timeoutCycles = ENCODER_ARM_BURST_TIMEOUT_US * (SystemCoreClock / 1000000u);
    while (runBurstActive && (DWT->CYCCNT - start) < timeoutCycles)
    {
    }
    runArmed = true;
}

void Encoder_OnControlTick(void)
{
    runStaleTicks++;
    runTickCount++;

    if (!runArmed)
    {

        if (!runArmedWarningLogged)
        {
            SEGGER_RTT_WriteString(0,
                "encoder: Encoder_OnControlTick() chamado sem "
                "Encoder_BeginRunSampling() - pipeline nao armado\n");
            runArmedWarningLogged = true;
        }
        return;
    }

    if (runBurstActive)
    {
        burstOverrunCount++;
        return;
    }
    if (spi3ReservedForTask)
    {
        return;
    }
    Encoder_StartBurst();
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi)
{
    if (hspi->Instance != SPI3)
    {
        return;
    }
    Encoder_CsHigh();
    if (!runBurstActive)
    {
        return;
    }
#if ENCODER_JITTER_TEST
    if (runBurstIndex == 0u)
    {
        Encoder_JitterOnLatch(csHighSinceCycles);
    }
#endif
    runBurst[runBurstIndex] = runRxFrame;
    runBurstIndex++;

    if (runBurstIndex < ENCODER_OVERSAMPLE && !spi3ReservedForTask)
    {
        if (Encoder_StartRunDmaTransfer())
        {
            return;
        }
    }
    Encoder_FinishBurst();
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi)
{
    if (hspi->Instance == SPI3)
    {
        Encoder_CsHigh();
        errorCount++;

        runBurstActive = false;

        HAL_DMA_Abort(hspi3.hdmatx);
        HAL_DMA_Abort(hspi3.hdmarx);
    }
}

float Encoder_GetRunAngleRad(void)
{
    return runState.lastAngleRad;
}

float Encoder_GetRunVelocityRadPerSec(void)
{
    switch (velocitySource)
    {
    case ENCODER_VELOCITY_SOURCE_PLL:
        return pllPure.omegaRadPerSec;
    case ENCODER_VELOCITY_SOURCE_PLL_FF:
        return pllFf.omegaRadPerSec;
    default:
        return runState.velocityRadPerSec;
    }
}

void Encoder_SetRunIq(float iqA)
{
    runIqA = iqA;
}

void Encoder_SetVelocitySource(uint8_t source)
{
    if (source <= ENCODER_VELOCITY_SOURCE_PLL_FF)
    {
        velocitySource = source;
    }
}

void Encoder_SetVelocityLpfPoles(uint8_t poles)
{
    EncoderAngle_RunStateSetPoles(&runState, poles);
}

uint32_t Encoder_GetRunStaleTicks(void)
{
    return runStaleTicks;
}

uint32_t Encoder_GetBurstOverrunCount(void)
{
    return burstOverrunCount;
}

bool Encoder_ReserveSpi3ForBlockingAccess(void)
{
    spi3ReservedForTask = true;
    uint32_t start = DWT->CYCCNT;
    uint32_t timeoutCycles = ENCODER_SPI3_RESERVE_TIMEOUT_US * (SystemCoreClock / 1000000u);
    while (HAL_SPI_GetState(&hspi3) != HAL_SPI_STATE_READY)
    {
        if ((DWT->CYCCNT - start) >= timeoutCycles)
        {
            spi3ReservedForTask = false;
            return false;
        }
    }
    return true;
}

void Encoder_ReleaseSpi3(void)
{
    spi3ReservedForTask = false;
}
