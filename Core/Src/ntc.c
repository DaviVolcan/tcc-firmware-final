#include "ntc.h"

#include <math.h>

float Ntc_VoltageToCelsius(float v_node)
{
    float r_ntc = NTC_SUPPLY_V * NTC_R_FIXED_OHM / v_node - NTC_R_FIXED_OHM;
    float inv_t = 1.0f / 298.15f + logf(r_ntc / NTC_R25_OHM) / NTC_BETA_K;
    return (1.0f / inv_t) - 273.15f;
}
