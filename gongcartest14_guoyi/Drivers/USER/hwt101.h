#ifndef __HWT101_H
#define __HWT101_H

#include <stdbool.h>
#include "stm32f4xx_hal.h"

typedef struct {
    float accel_g[3];//加速度
    float gyro_dps[3];//角速度
    float roll_deg;
    float pitch_deg;
    float yaw_deg;//偏航角
    float temperature_c;//温度
    uint32_t last_update_ms;//记录上一个任何数据发过来的时间
    uint32_t yaw_update_ms;//记录上一次更新角度的时间
    bool yaw_valid;//yaw有效标志
} HWT101_Data;

HAL_StatusTypeDef HWT101_Init(UART_HandleTypeDef *huart);
bool HWT101_GetData(HWT101_Data *data);
bool HWT101_ZeroYaw(void);
void HWT101_CalibrateGyroBias(uint16_t samples);
float get_hwt101data(void);

#endif
