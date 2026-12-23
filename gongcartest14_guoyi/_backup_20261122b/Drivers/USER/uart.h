#ifndef __UART_H
#define __UART_H

#include <stdbool.h>
#include <stdint.h>
#include "usart.h"
#include "hwt101.h"

#define UART UART_HANDLE_ALIAS

/* Wire protocol: AA 55 | LEN | TYPE | payload | CRC16/MODBUS LE | 0D 0A */
#define UART_FRAME_HEAD1       0xAAU//Ö¡Í·1
#define UART_FRAME_HEAD2       0x55U//Ö¡Í·2
#define UART_FRAME_TAIL1       0x0DU//Ö¡Î²1
#define UART_FRAME_TAIL2       0x0AU//Ö¡Î²2
#define UART_TYPE_CONTROL      0x01U//¿ØÖÆÖ¡
#define UART_TYPE_EVENT        0x81U//ÊÂ¼þÖ¡
#define UART_TYPE_TELEMETRY    0x82U//Ò£²âÖ¡
#define UART_CTRL_PAYLOAD_LEN  22U//¿ØÖÆÖ¡ÔØºÉ³¤¶È
#define UART_CTRL_FRAME_LEN    30U//¿ØÖÆÖ¡³¤¶È
#define UART_TELE_PAYLOAD_LEN  20U//Ò£²âÖ¡ÔØºÉ³¤¶È
#define UART_TELE_FRAME_LEN    28U//Ò£²âÖ¡³¤¶È
#define UART_EVENT_PAYLOAD_LEN 5U//ÊÂ¼þÖ¡ÔØºÉ³¤¶È
#define UART_EVENT_FRAME_LEN   13U//ÊÂ¼þÖ¡³¤¶È
#define UART_ACTION_SLOTS      3U//¶¯×÷²ÛÎ»Êý

/* Action numbers in the control payload. */
enum {
    UART_ACT_NOP = 0, UART_ACT_STOP = 1, UART_ACT_FORWARD = 2,//Ç°½ø
    UART_ACT_BACKWARD = 3, UART_ACT_FWD_LEFT = 4, UART_ACT_FWD_RIGHT = 5,//Ç°½ø×ó×ª£¬Ç°½øÓÒ×ª
    UART_ACT_SPIN_LEFT = 6, UART_ACT_SPIN_RIGHT = 7,//Ô­µØ×ó×ª£¬Ô­µØÓÒ×ª
    UART_ACT_BOTH_UP = 8, UART_ACT_BOTH_DOWN = 9,//¶æ»úÌ§Æð£¬¶æ»ú·ÅÏÂ
    UART_ACT_LEFT_UP = 10, UART_ACT_LEFT_DOWN = 11,//×ó¶æ»úÌ§Æð£¬×ó¶æ»ú·ÅÏÂ
    UART_ACT_RIGHT_UP = 12, UART_ACT_RIGHT_DOWN = 13,//ÓÒ¶æ»úÌ§Æð£¬ÓÒ¶æ»ú·ÅÏÂ
    UART_ACT_CLIMB_PUSH = 14, UART_ACT_RAW_DIFF = 15,//ÅÀÆÂÍÆ¸Ë£¬Ô­Ê¼²îËÙ
    UART_ACT_LEFT_ANGLE = 16, UART_ACT_RIGHT_ANGLE = 17,//ï¿½ï¿½ï¿½ï¿½ï¿½Ç¶È£ï¿½ï¿½Ò¶ï¿½ï¿½ï¿½Ç¶ï¿½
    UART_ACT_MIDDLE_ANGLE = 18,
    UART_ACT_SPEED_HEADING = 19,
    UART_ACT_GRAB_COMPLETE = 20
};

/* SPEED_HEADING slot: a = signed center RPM, b = target yaw in 0.1-degree units. */
typedef struct {
    uint8_t act;
    uint8_t flags;
    int16_t a;
    int16_t b;
} UartAction;


typedef struct {
    uint8_t seq;
    uint8_t flags;
    uint8_t n;
    UartAction slots[UART_ACTION_SLOTS];

    uint8_t mode;
    int motor1_speed;
    int motor2_speed;
    int32_t target_dist;
    float target_angle;
    int16_t vision_error_x;
    int servo_angle;

    uint8_t left_servo_valid;
    uint8_t right_servo_valid;
    uint8_t middle_servo_valid;
    int left_servo_angle;
    int right_servo_angle;
    int middle_servo_angle;

    uint8_t direct_speed_command;

    uint8_t motor_speed_valid;
    uint8_t heading_command_valid;
    uint8_t grab_complete;
    float target_heading_deg;
} UpstreamCommand;

#define UART_MODE_STOP   0U//Í£Ö¹Ä£Ê½
#define UART_MODE_REMOTE 1U//Ô¶³ÌÄ£Ê½
#define UPSTREAM_FRAME_SIZE UART_CTRL_FRAME_LEN//ÉÏÓÎÖ¡´óÐ¡
#define UPSTREAM_FRAME_HEADER_1 UART_FRAME_HEAD1//ÉÏÓÎÖ¡Í·1
#define UPSTREAM_FRAME_HEADER_2 UART_FRAME_HEAD2//ÉÏÓÎÖ¡Í·2
#define UPSTREAM_FRAME_TAIL UART_FRAME_TAIL1//ÉÏÓÎÖ¡Î²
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
#endif

