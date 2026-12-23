#include "servo.h"

static int servo_angle[3];

extern volatile int debug_actual_left_servo_angle;
extern volatile int debug_actual_right_servo_angle;
extern volatile int debug_actual_middle_servo_angle;

/*
 * Power-on rest posture.
 * 0 = disabled: the servos stay limp until the upper computer sends an angle.
 * Enable only after checking that the arm cannot jam at these angles,
 * otherwise a servo will stall and overheat while holding.
 */
#define SERVO_HOME_ENABLE 1
#if (SERVO_HOME_ENABLE != 0)
static const int servo_home_deg[3] = { 246, 19, 130 };
#endif

/* Keep the existing left/right outputs on CH2/CH3; route the middle servo to PA15/CH1. */
static const uint32_t servo_channels[3] = {
    TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_1
};

void Servo_Init(void) {
//    __HAL_TIM_SET_PRESCALER(&SERVO_TIM, 84 - 1);
//    __HAL_TIM_SET_AUTORELOAD(&SERVO_TIM, 20000 - 1);//这两行在cubemax配置之后就不需要了
    for (int i = 0; i < 3; ++i) HAL_TIM_PWM_Start(&SERVO_TIM, servo_channels[i]);//开启每个定时器通道
}

/* Mechanical travel of each servo in degrees, mapped to the 500..2500 us
 * window: 180 = standard servo, 270 = 270-degree servo.  Changing a value
 * rescales that servo, so re-check the arm positions afterwards. */
static const uint16_t servo_travel_deg[3] = { 270U, 270U, 270U };

void Set_Servo_Angle(int servo_id, int angle) {
    uint32_t duty;
    uint32_t travel;

    if (servo_id < 1 || servo_id > 3) return;
    if (angle < 0) angle = 0;            /* negative is meaningless */

    travel = servo_travel_deg[servo_id - 1];
    duty = 500U + (uint32_t)angle * 2000U / travel;
    if (duty > 2500U) duty = 2500U;      /* never leave the safe pulse window */

    __HAL_TIM_SET_COMPARE(&SERVO_TIM, servo_channels[servo_id - 1], duty);
    servo_angle[servo_id - 1] = angle;

    if (servo_id == 1) debug_actual_left_servo_angle = angle;
    if (servo_id == 2) debug_actual_right_servo_angle = angle;
    if (servo_id == 3) debug_actual_middle_servo_angle = angle;
}

void Servo_Home(void) {
#if (SERVO_HOME_ENABLE != 0)
    for (int i = 0; i < 3; ++i) Set_Servo_Angle(i + 1, servo_home_deg[i]);
#endif
}

int Get_Servo_Angle(int servo_id) {//看舵机角度
    if (servo_id < 1 || servo_id > 3) return 0;
    return servo_angle[servo_id - 1];
}

