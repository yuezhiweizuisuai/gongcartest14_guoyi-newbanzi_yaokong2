#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdbool.h>
#include "main.h"
#include "tim.h"

typedef struct {
    float kp;
    float ki;
    float kd;
    float change_i;
		float last_last_error;
    float error;
    float last_error;
    float max_change_i;
    float output;
    float max_output;
    int target;
} PID;

typedef enum {
    MOTOR_ID_1 = 0,
    MOTOR_ID_2
} MotorId;

typedef enum {
    MOTOR_PID_SPEED = 1,//速度
    MOTOR_PID_DISTANCE = 2,//距离
    MOTOR_PID_ANGLE = 3//角度
} MotorPidLoop;

#define MOTOR_PWM_PERIOD 9999//PWM周期
#define MOTOR_PWM_MAX 7000//PWM最大值
#define MOTOR_FRICTION_VELOCITY_START_RPM 8.0f//摩擦补偿前馈速度
#define MOTOR_CONTROL_PERIOD_SECONDS 0.01f//电机控制周期
#define MOTOR_AUTO_MAX_SPEED_RPM 200.0f//自动最大速度
#define MOTOR_ENCODER_COUNTS_PER_REV 53760.0f//编码器每转脉冲数
#define MOTOR_TIM htim1
#define MOTOR1_CHANNEL TIM_CHANNEL_1
#define MOTOR2_CHANNEL TIM_CHANNEL_2
#define MOTOR1_ENCODER_TIM htim3
#define MOTOR2_ENCODER_TIM htim5
//#define MOTOR1_ENCODER_CHANNEL TIM_CHANNEL_1
//#define MOTOR2_ENCODER_CHANNEL TIM_CHANNEL_2
#define WHEEL_DIAMETER 0.060f 

extern int32_t start_Encoder_L;
extern int32_t start_Encoder_R; 
void Motor_Init(void);
void Motor_EmergencyStop(void);
void Motor_Brake(void);
void Set_Motor1_PWM(int pwm);
void Set_Motor2_PWM(int pwm);
/* Call once each control interval before reading speed or encoder feedback. */
void Motor_UpdateFeedback(void);
float Motor_GetSpeedRPM(MotorId motor_id);
void Motor_ResetEncoders(void);
void Motor_ResetAutoControl(void);
void Reset_Motor1_Encoder(void);
void Reset_Motor2_Encoder(void);
int32_t Motor_GetEncoderCount(MotorId motor_id);
void pid_init(PID *pid, float p, float i, float d, float maxI, float maxOut, int target);
void pid_reset(PID *pid);
float pid_position(PID *pid, float target, float current);
void speed_pid_init(void);
bool Motor_SetPIDGains(MotorPidLoop loop, float kp, float ki, float kd);
PID *get_speed_pid1(void);
PID *get_speed_pid2(void);
PID motor_speed_control1(int target_speed, float current_speed);
PID motor_speed_control2(int target_speed, float current_speed);
void Motor_RemoteDrive(int target_left, int target_right,
                       float current_left, float current_right,
                       float yaw_deg, float yaw_rate_dps, bool yaw_valid);
void Motor_RemoteHeadingDrive(int target_speed, float target_yaw_deg,
                              float current_left, float current_right,
                              float yaw_deg, float yaw_rate_dps,
                              bool yaw_valid);
/* target_angle is a signed relative turn; max_speed_rpm limits this segment's drive speed. */
int Auto_Drive_Task(int target_dist, float target_angle, float max_speed_rpm);
void motor_stop(void);

/* Fault detection: wheel blocked or encoder lost. */
uint8_t Motor_HasFault(void);
void Motor_ClearFault(void);

#endif
