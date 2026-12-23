#ifndef __UART_H
#define __UART_H

#include <stdbool.h>
#include <stdint.h>
#include "usart.h"
#include "hwt101.h"

#define UART UART_HANDLE_ALIAS

/* Wire protocol: AA 55 | LEN | TYPE | payload | CRC16/MODBUS LE | 0D 0A */
#define UART_FRAME_HEAD1       0xAAU//帧头1
#define UART_FRAME_HEAD2       0x55U//帧头2
#define UART_FRAME_TAIL1       0x0DU//帧尾1
#define UART_FRAME_TAIL2       0x0AU//帧尾2
#define UART_TYPE_CONTROL      0x01U//控制帧
#define UART_TYPE_EVENT        0x81U//事件帧
#define UART_TYPE_TELEMETRY    0x82U//遥测帧
#define UART_CTRL_PAYLOAD_LEN  22U//控制帧载荷长度
#define UART_CTRL_FRAME_LEN    30U//控制帧长度
#define UART_TELE_PAYLOAD_LEN  20U//遥测帧载荷长度
#define UART_TELE_FRAME_LEN    28U//遥测帧长度
#define UART_EVENT_PAYLOAD_LEN 5U//事件帧载荷长度
#define UART_EVENT_FRAME_LEN   13U//事件帧长度
#define UART_ACTION_SLOTS      3U//动作槽位数
#define UART_MOVE_DEFAULT_SPEED_RPM 150U

/* Action numbers in the control payload. */
enum {
    UART_ACT_NOP = 0, UART_ACT_STOP = 1, UART_ACT_FORWARD = 2,//前进
    UART_ACT_BACKWARD = 3, UART_ACT_FWD_LEFT = 4, UART_ACT_FWD_RIGHT = 5,//前进左转，前进右转
    UART_ACT_SPIN_LEFT = 6, UART_ACT_SPIN_RIGHT = 7,//原地左转，原地右转
    UART_ACT_BOTH_UP = 8, UART_ACT_BOTH_DOWN = 9,//舵机抬起，舵机放下
    UART_ACT_LEFT_UP = 10, UART_ACT_LEFT_DOWN = 11,//左舵机抬起，左舵机放下
    UART_ACT_RIGHT_UP = 12, UART_ACT_RIGHT_DOWN = 13,//右舵机抬起，右舵机放下
    UART_ACT_CLIMB_PUSH = 14, UART_ACT_RAW_DIFF = 15,//爬坡推杆，原始差速
    UART_ACT_LEFT_ANGLE = 16, UART_ACT_RIGHT_ANGLE = 17,//左舵机角度，右舵机角度
    UART_ACT_MIDDLE_ANGLE = 18,//中舵机角度
    UART_ACT_SPEED_HEADING = 19,//速度航向
    UART_ACT_GRAB_COMPLETE = 20,//抓取完成
    UART_ACT_MOVE_MM_DEG = 21,//a=距离mm, b=角度(0.1度), slot flags=速度rpm
    UART_ACT_VELOCITY = 30//速度
};

/* SPEED_HEADING slot: a = signed center RPM, b = target yaw in 0.1-degree units. */
typedef struct {
    uint8_t act;//动作号
    uint8_t flags;//标志位
    int16_t a;//参数a
    int16_t b;//参数b
} UartAction;


typedef struct {
    uint8_t seq;//序列号
    uint8_t flags;//标志位
    uint8_t n;//动作数
    UartAction slots[UART_ACTION_SLOTS];//动作槽位

    uint8_t mode;//模式
    int motor1_speed;//左轮速度
    int motor2_speed;//右轮速度
    int32_t target_dist;//目标距离
    float target_angle;//目标角度
    int16_t vision_error_x;//视觉误差X
    int servo_angle;//舵机角度

    uint8_t left_servo_valid;//左舵机有效
    uint8_t right_servo_valid;//右舵机有效
    uint8_t middle_servo_valid;//中舵机有效
    int left_servo_angle;//左舵机角度
    int right_servo_angle;//右舵机角度
    int middle_servo_angle;//中舵机角度

    uint8_t direct_speed_command;//直接速度命令标志

    uint8_t motor_speed_valid;//轮速有效标志
    uint8_t heading_command_valid;//航向命令有效标志
    uint8_t grab_complete;  //抓取完成标志
    float target_heading_deg;//目标航向角度
    uint8_t move_valid;
    int16_t move_distance_mm;
    float move_angle_deg;
    uint16_t move_speed_rpm;
    uint8_t velocity_valid;
    int16_t velocity_mm_s;
    int16_t yaw_rate_dps10;

} UpstreamCommand;

#define UART_MODE_STOP   0U//停止模式
#define UART_MODE_REMOTE 1U//远程模式
#define UPSTREAM_FRAME_SIZE UART_CTRL_FRAME_LEN//上游帧大小
#define UPSTREAM_FRAME_HEADER_1 UART_FRAME_HEAD1//上游帧头1
#define UPSTREAM_FRAME_HEADER_2 UART_FRAME_HEAD2//上游帧头2
#define UPSTREAM_FRAME_TAIL UART_FRAME_TAIL1//上游帧尾
#define UPSTREAM_MODE_STOP UART_MODE_STOP
#define UPSTREAM_MODE_REMOTE UART_MODE_REMOTE
#define UPSTREAM_MODE_POINT_TO_POINT 2U
#define UPSTREAM_MODE_VISUAL 3U
#define UPSTREAM_MODE_GRAB 4U

#define UART_TUNING_HEADER           0x56U
#define UART_TUNING_PACKET_SIZE     12U
#define UART_TUNING_SET_SPEED_PID   1U
#define UART_TUNING_SET_DISTANCE_PID 2U
#define UART_TUNING_SET_ANGLE_PID   3U

#define UART_HANDLE_ALIAS huart1

void UART_Init(void);
uint8_t Command_GetCommand(uint8_t *command, uint16_t cmd_capacity);
bool Process_Control_Packet(const uint8_t *data, uint16_t length);
UpstreamCommand Get_UpstreamCommand(void);
uint8_t Process_Tuning_Packet(const uint8_t *data, uint16_t length);

HAL_StatusTypeDef UART_SendTelemetry(uint32_t tick_ms, float x_m, float y_m,
                                     float yaw_deg, float left_rpm,
                                     float right_rpm, uint8_t mode,
                                     uint8_t status);
HAL_StatusTypeDef UART_SendEvent(uint8_t ack_seq, uint8_t event,
                                 uint8_t code, int16_t value);
uint8_t UART_GetLastAcceptedSeq(void);

HAL_StatusTypeDef UART_SendStartMode(int direction, int safe);
HAL_StatusTypeDef UART_SendGyroData(const HWT101_Data *data);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
HAL_StatusTypeDef UART_DiscardPendingRx(void);
void UART1_RxErrorRecover(void);
void UART_HealthCheck(void);
#endif

