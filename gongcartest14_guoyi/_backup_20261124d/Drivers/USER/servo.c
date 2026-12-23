#include "servo.h"

static int servo_angle[3];

/*
 * Power-on rest posture.
 * 0 = disabled: the servos stay limp until the upper computer sends an angle.
 * Enable only after checking that the arm cannot jam at these angles,
 * otherwise a servo will stall and overheat while holding.
 */
#define SERVO_HOME_ENABLE 0
#if (SERVO_HOME_ENABLE != 0)
static const int servo_home_deg[3] = { 90, 90, 90 };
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

void Set_Servo_Angle(int servo_id, int angle) {//设置角度
    if (servo_id < 1 || servo_id > 3) return;//检验舵机id
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;//限幅
    uint32_t duty = 500U + (uint32_t)angle * 2000U / 180U;//把角度转化成占空比
    __HAL_TIM_SET_COMPARE(&SERVO_TIM, servo_channels[servo_id - 1], duty);//设置占空比
    servo_angle[servo_id - 1] = angle;//把角度赋值给各自的舵机id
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

