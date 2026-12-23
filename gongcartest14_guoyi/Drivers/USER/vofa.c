#include "vofa.h"
#include "callback.h"
#include "motor.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

#define VOFA_RX_LINE_SIZE 48U
#define VOFA_TELEMETRY_PERIOD_MS 50U

extern int target_speed_1;
extern int target_speed_2;
extern int debug_pwm1;
extern int debug_pwm2;

static char rx_line[VOFA_RX_LINE_SIZE];
static uint8_t rx_line_length;
static uint8_t rx_line_overflow;
static int command_status;
static uint32_t last_telemetry_tick;

static uint8_t parse_gain(const char **text, float *value)
{
    const char *p = *text;
    uint32_t whole = 0U;
    float fraction = 0.0f;
    float scale = 0.1f;
    uint8_t digits = 0U;

    while (*p >= '0' && *p <= '9') {
        whole = whole * 10U + (uint32_t)(*p - '0');
        if (whole > 20U) return 0U;
        ++digits;
        ++p;
    }

    if (*p == '.') {
        ++p;
        while (*p >= '0' && *p <= '9') {
            fraction += (float)(*p - '0') * scale;
            scale *= 0.1f;
            ++digits;
            ++p;
        }
    }

    if (digits == 0U) return 0U;

    *value = (float)whole + fraction;
    *text = p;
    return 1U;
}

static void process_line(void)
{
    const char *p = rx_line;
    float kp;
    float ki;
    float kd;

    if (*p++ != 'S' || *p++ != ',' ||
        !parse_gain(&p, &kp) || *p++ != ',' ||
        !parse_gain(&p, &ki) || *p++ != ',' ||
        !parse_gain(&p, &kd) || *p != '\0' ||
        !Motor_SetPIDGains(MOTOR_PID_SPEED, kp, ki, kd)) {
        command_status = -1;
        return;
    }

    command_status = 1;
}

static void receive_byte(uint8_t byte)
{
    if (byte == '\r') return;

    if (byte == '\n') {
        if (rx_line_overflow != 0U) {
            command_status = -1;
        } else if (rx_line_length > 0U) {
            rx_line[rx_line_length] = '\0';
            process_line();
        }
        rx_line_length = 0U;
        rx_line_overflow = 0U;
        return;
    }

    if (rx_line_overflow != 0U) return;
    if (rx_line_length >= (VOFA_RX_LINE_SIZE - 1U)) {
        rx_line_overflow = 1U;
        return;
    }

    rx_line[rx_line_length++] = (char)byte;
}

void Vofa_Init(void)
{
    rx_line_length = 0U;
    rx_line_overflow = 0U;
    command_status = 0;
    last_telemetry_tick = HAL_GetTick();
}

void Vofa_Task(void)
{
    uint8_t byte;
    HAL_StatusTypeDef result;
    uint32_t now;

    do {
        result = HAL_UART_Receive(&huart3, &byte, 1U, 0U);
        if (result == HAL_OK) {
            receive_byte(byte);
        } else if (result != HAL_TIMEOUT) {
            command_status = -2;
            break;
        }
    } while (result == HAL_OK);

    now = HAL_GetTick();
    if ((uint32_t)(now - last_telemetry_tick) >= VOFA_TELEMETRY_PERIOD_MS) {
        char line[128];
        int length;
        uint32_t primask = __get_PRIMASK();
        int target1;
        int target2;
        int pwm1;
        int pwm2;
        float actual1;
        float actual2;
        float kp;
        float ki;
        float kd;
        PID *pid1;

        last_telemetry_tick = now;
        __disable_irq();
        target1 = target_speed_1;
        target2 = target_speed_2;
        actual1 = current_speed1;
        actual2 = current_speed2;
        pwm1 = debug_pwm1;
        pwm2 = debug_pwm2;
        pid1 = get_speed_pid1();
        kp = pid1->kp;
        ki = pid1->ki;
        kd = pid1->kd;
        if (primask == 0U) __enable_irq();

        length = snprintf(line, sizeof(line),
                          "%d,%.2f,%.2f,%d,%d,%.2f,%.2f,%d,%.3f,%.3f,%.3f,%d\n",
                          target1, (double)actual1, (double)(target1 - actual1), pwm1,
                          target2, (double)actual2, (double)(target2 - actual2), pwm2,
                          (double)kp, (double)ki, (double)kd, command_status);
        if (length <= 0 || (size_t)length >= sizeof(line)) {
            command_status = -2;
            return;
        }

        if (HAL_UART_Transmit(&huart3, (uint8_t *)line,
                              (uint16_t)length, 10U) != HAL_OK) {
            command_status = -2;
        }
    }
}
