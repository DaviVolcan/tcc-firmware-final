

#ifndef NTC_H
#define NTC_H

#ifndef NTC_SUPPLY_V
#define NTC_SUPPLY_V 3.3f
#endif
#ifndef NTC_R_FIXED_OHM
#define NTC_R_FIXED_OHM 3300.0f
#endif
#ifndef NTC_R25_OHM
#define NTC_R25_OHM 10000.0f
#endif
#ifndef NTC_BETA_K
#define NTC_BETA_K 3434.0f
#endif
#ifndef NTC_M0_SHUTDOWN_C
#define NTC_M0_SHUTDOWN_C 50.0f
#endif
#ifndef NTC_AUX_SHUTDOWN_C
#define NTC_AUX_SHUTDOWN_C 50.0f
#endif

float Ntc_VoltageToCelsius(float v_node);

#endif
