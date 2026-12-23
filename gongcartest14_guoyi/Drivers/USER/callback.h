/*
 * 三、callback.h
 * 用下面的内容替换整个文件。
 */

#ifndef __CALLBACK_H
#define __CALLBACK_H

#include "main.h"
#include <stdbool.h>

typedef enum {
    MODE_STOP = 0,//停止
		MODE_REMOTE,//上位机控制
    MODE_AUTO,//自动
    MODE_VISUAL,
    MODE_GRAB
} CarMode;

typedef enum {
    APP_WAIT_START = 0,  /* 启动初始化阶段；随后交给上位机控制 */
    APP_AUTO_FIRST,      /* 本地自动第一段 */
    APP_AUTO_SECOND,     /* 本地自动第二段 */
    APP_PICKUP_CONTROL,  /* VLink手动驾驶、抓取 */
    APP_RETURN_HOME,     /* 自主导航到下方安全区 */
    APP_DROP_WAIT,       /* 舵机放置动作等待 */
    APP_ZONE_BACKUP,     /* 放置后后退 */
    APP_ZONE_TURN,       /* 放置后掉头 */
    APP_SCAN_APPROACH,   /* 自主前往扫描点 */
    APP_SCAN,            /* 原地持续旋转扫描 */
    APP_HANDOFF,         /* 停车并清空旧指令 */
    APP_UPPER_CONTROL,   /* 旭日派接管 */
    APP_UPPER_MOVE,      /* 上位机指定距离/角度的一次性运动 */
    APP_EMERGENCY_STOP,  /* 串口急停，收到正常帧后解除 */
    APP_HALTED           /* 强制停车或故障；复位后重新开始 */
} AppStage;

extern volatile AppStage app_stage;
extern volatile CarMode car_mode;

extern volatile float current_speed1;
extern volatile float current_speed2;

extern volatile uint8_t auto_sequence_active;
extern volatile uint8_t auto_imu_fault_latched;
extern volatile uint8_t upper_control_enabled;

extern float global_x;
extern float global_y;
extern float global_yaw;

bool Control_StartMission(int start_side);

void Control_Task(void);
void Control_SendTelemetry(void);

void oled_show(void);
void uart_show(void);

bool motor_stop_mode(void);
bool angle_stop_mode(float target_angle,
                     float current_angle,
                     float tolerance);

#endif
