

#ifndef SENSOR_DATA_H
#define SENSOR_DATA_H

typedef struct
{
    float vbus;
    float ib;
    float ic;
    float m0Temp;
    float auxTemp;
} SensorData_Signals;

void SensorData_Init(float shunt_amp_gain_vv);

void SensorData_CalibrateOffsets(void);

void SensorData_Sample(SensorData_Signals* out);

void SensorData_SampleTemperatures(SensorData_Signals* out);

#endif
