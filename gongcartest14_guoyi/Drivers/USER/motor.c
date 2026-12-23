#include "motor.h"
#include "hwt101.h"
#include "callback.h"
#include <math.h>
/*电机初始化 限幅 控制电机 电机获取 电机更新速度 电机速度显示 */
static PID speed_pid1;
static PID speed_pid2;
static float motor_speed_rpm[2];
static uint8_t motor_initialized;
static volatile int32_t motor1_encoder_count;
static volatile int32_t motor2_encoder_count;
static uint16_t motor1_encoder_previous;
static uint16_t motor2_encoder_previous;
static int32_t speed_last_count[2];//速度采样计数
extern int target_speed_1, target_speed_2;
static PID distance_pid;         // 距离环
static PID angle_pid;            // 角度环
static float base_speed = 0.0f;  // 距离环算出的基础速度
static float auto_ramped_speed;//距离环算出的加减速后的速度
static float auto_yaw_rate_lpf;//陀螺仪角速度低通滤波值，用于角度环阻尼
static float turn_adjust = 0.0f; // 角度环算出的转向修正
static uint8_t auto_heading_aligned;//自动航向已对准标志：1=已稳定对准目标角度，0=未对准
static uint8_t auto_align_stable_count;//自动对齐稳定计数
static int64_t auto_distance_origin;//自动对齐时的编码器平均值
static float auto_yaw_previous_deg;//上一次控制周期记录下的陀螺仪角度
static float auto_yaw_travel_deg;//自动模式下，累计行驶过的角度总和
static uint8_t auto_yaw_initialized;//累计角度初始化标志
static uint8_t remote_heading_active;//远程对齐标志
static uint8_t remote_heading_command_active;//遥控航向控制激活标志
static float remote_target_yaw;//远程对齐目标角度
#define ARRIVE_DISTANCE_TOLERANCE_PULSES 6000//脉冲允许误差
#define ARRIVE_SPEED_TOLERANCE_RPM 5.0f//电机速度运行误差（到点硬刹前速度更低，避免翘车）
#define ARRIVE_ANGLE_TOLERANCE_DEG 3.0f//转向允许角度误差
#define DISTANCE_APPROACH_START_MM   100.0f  //100mm开始减速粗跑距离限制
#define DISTANCE_DECEL_MM_S2           200.0f//停车减速的速度可加到400-600
#define DISTANCE_APPROACH_RPM        50.0f   //快到达目标给的速度
#define AUTO_SPEED_RAMP_RPM_PER_CYCLE 15.0f//自动加减速每周期变化量
#define AUTO_ALIGN_ANGLE_TOLERANCE_DEG 1.5f//自动对齐角度误差
#define AUTO_ALIGN_YAW_RATE_TOLERANCE_DPS 5.0f//自动对齐角速度误差
#define AUTO_ALIGN_STABLE_CYCLES 5U//自动对齐稳定周期数
#define ANGLE_TURN_SPEED_LIMIT 80.0f//角度环转向速度限制
#define ANGLE_DRIVE_CORRECTION_LIMIT 25.0f
#define ANGLE_TURN_BLEND_START_RPM 5.0f//转向
#define ANGLE_TURN_BLEND_END_RPM 15.0f//5到15之间平滑增大
#define ANGLE_GYRO_DAMPING 0.8f//角速度阻尼
#define REMOTE_STRAIGHT_MIN_RPM 10.0f//远程直行最小速度
#define REMOTE_STRAIGHT_DIFF_RPM 5.0f//远程直行最大速度差
#define REMOTE_TURN_ACCEL_RPM_PER_CYCLE 12.0f
#define REMOTE_TURN_BASE_RATIO 0.8f
#define REMOTE_STOP_SPEED_RPM 2.0f
#define ANGLE_TURN_LIMIT_PER_RPM 0.20f//在基础速度下转弯（弧线）的比例（100*0.2=20）
#define ANGLE_TURN_LIMIT_MIN     5.0f//克服摩檫力最小的转弯速度
#define ANGLE_ERROR_DEADBAND_DEG 1.0f//角度环误差死区
#define ANGLE_DAMPING            0.8f//角度环阻尼
#define STOP_BRAKE_FF 2000
#define MOTOR1_FRICTION_FF 1500//电机1摩擦补偿
#define MOTOR2_FRICTION_FF 1500//电机2摩擦补偿
#define MOTOR_MOVING_FRICTION_FF 500//电机运动摩擦补偿
#define MOTOR_FRICTION_VELOCITY_MOVING_RPM 20.0f//电机摩擦补偿速度
volatile int32_t debug_encoder1_count;
volatile int32_t debug_encoder2_count;
int debug_pwm1, debug_pwm2;
#define MOTOR_STALL_PWM_MIN      5000//电机堵转最小PWM
#define MOTOR_STALL_SPEED_RPM      5.0f//电机堵转最小速度
#define MOTOR_STALL_CYCLES      200U//电机堵转周期数
static uint16_t motor_stall_cycles[2];//电机堵转周期数
static uint8_t  motor_fault_mask;//电机故障标志

uint8_t Motor_HasFault(void) { return motor_fault_mask; }

void Motor_ClearFault(void)//清除故障标志
{
    motor_fault_mask = 0U;
    motor_stall_cycles[0] = 0U;
    motor_stall_cycles[1] = 0U;
}

static void motor_check_stall(void)
{
    int pwm[2];
    int i;

    pwm[0] = debug_pwm1;
    pwm[1] = debug_pwm2;

    for (i = 0; i < 2; ++i) {
        if ((pwm[i] >= MOTOR_STALL_PWM_MIN || pwm[i] <= -MOTOR_STALL_PWM_MIN) &&
					fabsf(motor_speed_rpm[i]) < MOTOR_STALL_SPEED_RPM) {//pwm大于堵转最小限度并且速度小于堵转速度
            if (motor_stall_cycles[i] < MOTOR_STALL_CYCLES) motor_stall_cycles[i]++;//堵转周期到达一定时间才算堵转
            if (motor_stall_cycles[i] >= MOTOR_STALL_CYCLES) {//堵转了
                motor_fault_mask |= (uint8_t)(1U << i);//置标志位
            }
        } else {
            motor_stall_cycles[i] = 0U;//没堵转
        }
    }
}
int a,b,c;

/* ---- command shaping + body-velocity mode ---------------------------- */
#define REMOTE_ACCEL_RPM_PER_CYCLE    12.0f   //最大上升的速度
#define STOP_RAMP_RPM_PER_CYCLE       20.0f   //停车斜坡: 每10ms减20RPM(~0.68g)
#define STOP_HARD_BRAKE_RPM           20.0f   //降到20RPM以下改用短路硬刹
#define WHEEL_BASE_MM               195.0f   //两个轮子中心之间的距离
#define VEL_V_MAX_MM_S              600.0f//最大线速度
#define VEL_W_MAX_DPS               180.0f//最大角速度
#define VEL_ACCEL_MM_S2             900.0f//最大线加速度
#define VEL_W_ACCEL_DPS2           1200.0f//最大角加速度
#define VEL_RPM_MAX                 200.0f//最大电机转速
#define VEL_DEADBAND_MM_S             5.0f//速度死区
#define VEL_YAW_CORR_MAX             50.0f//最大角速度修正
#define VEL_YAW_KP                    1.8f//yaw rate PID kp
#define VEL_YAW_KI                    0.05f//yaw rate PID ki

static float   remote_slew_l;//左右轮平滑加速
static float   remote_slew_r;
static float   remote_turn_slew;
static float   motor_stop_ramp_l;
static float   motor_stop_ramp_r;
static uint8_t motor_stop_ramp_active;
static float   vel_v_cmd;//线速度
static float   vel_w_cmd;//角速度
static uint8_t vel_inited;//速度初始化标志
static PID     vel_yaw_pid;//角速度pid

static float slew_to(float *state, float target, float step)//平滑
{
    float d = target - *state;//目标速度与目前速度的差

    if (d >  step) d =  step;//限幅速度最大只能加12rpm
    if (d < -step) d = -step;
    *state += d;//这一次要加到的速度
    return *state;
}

void Motor_ResetSlew(void)//重置平滑
{
    remote_slew_l = 0.0f;
    remote_slew_r = 0.0f;
    remote_turn_slew = 0.0f;
    motor_stop_ramp_active = 0U;
}

void Motor_ResetVelocity(void)//重置
{
    vel_v_cmd = 0.0f;//线速度
    vel_w_cmd = 0.0f;//角速度
    pid_reset(&vel_yaw_pid);//重置角度pid
    Motor_ResetSlew();//重置平滑
}

static void vel_lazy_init(void)//在上位机发送线速度角速度时初始化
{
    if (vel_inited == 0U) {
        vel_inited = 1U;
        vel_v_cmd  = 0.0f;
        vel_w_cmd  = 0.0f;
        pid_init(&vel_yaw_pid, VEL_YAW_KP, VEL_YAW_KI, 0.0f, 200.0f, 60.0f, 0);
    }
}

/*
 * v  : body forward speed, mm/s
 * w  : yaw rate, deg/s (positive = the same direction that makes
 *      Motor_RemoteHeadingDrive add +turn to the left wheel)
 * The yaw-rate feedback uses the IMU so wheel slip / slope cannot spoil it.
 */
void Motor_VelocityDrive(float v_mm_s, float w_dps,
                         float current_left, float current_right,
                         float yaw_rate_dps, bool yaw_valid)//线速度+角速度的混合控制（既能画弧线，也能原地自转）
{
    float step_v, step_w, d, corr = 0.0f;
    float half_l, v_l, v_r, rpm_l, rpm_r;

    motor_stop_ramp_active = 0U;
    vel_lazy_init();//线\角速度初始化

    if (v_mm_s >  VEL_V_MAX_MM_S) v_mm_s =  VEL_V_MAX_MM_S;//限幅
    if (v_mm_s < -VEL_V_MAX_MM_S) v_mm_s = -VEL_V_MAX_MM_S;
    if (w_dps  >  VEL_W_MAX_DPS)  w_dps  =  VEL_W_MAX_DPS;
    if (w_dps  < -VEL_W_MAX_DPS)  w_dps  = -VEL_W_MAX_DPS;
	if (fabsf(v_mm_s) < VEL_DEADBAND_MM_S) v_mm_s = 0.0f;//线速度小于速度死区就直接结束

    step_v = VEL_ACCEL_MM_S2  * MOTOR_CONTROL_PERIOD_SECONDS;//加速度*时间=最大线速度（单个周期）
    step_w = VEL_W_ACCEL_DPS2 * MOTOR_CONTROL_PERIOD_SECONDS;//最大角速度

    d = v_mm_s - vel_v_cmd;//如果差小于最大的线速度按照差来否则按照限幅来
    if (d >  step_v) d =  step_v;//限幅
    if (d < -step_v) d = -step_v;
    vel_v_cmd += d;//加线速度

    d = w_dps - vel_w_cmd;//如果差小于最大的角速度按照差来否则按照限幅来
    if (d >  step_w) d =  step_w;
    if (d < -step_w) d = -step_w;
    vel_w_cmd += d;//加角速度

    if (yaw_valid) {//yaw有效
        corr = pid_position(&vel_yaw_pid, vel_w_cmd, yaw_rate_dps);//转弯时修正角速度
        if (corr >  VEL_YAW_CORR_MAX) corr =  VEL_YAW_CORR_MAX;//最大角速度限幅
        if (corr < -VEL_YAW_CORR_MAX) corr = -VEL_YAW_CORR_MAX;
    } else {
				pid_reset(&vel_yaw_pid);//陀螺仪无效pid就不输出
    }

    half_l = 0.5f * WHEEL_BASE_MM;
    v_l = vel_v_cmd + (vel_w_cmd * (3.1415926f / 180.0f)) * half_l;//向前的速度加上转弯的速度=真实速度
    v_r = vel_v_cmd - (vel_w_cmd * (3.1415926f / 180.0f)) * half_l;

    rpm_l = v_l * 60.0f / (3.1415926f * WHEEL_DIAMETER * 1000.0f) + corr;//把速度转换成rpm再加pid的修正
    rpm_r = v_r * 60.0f / (3.1415926f * WHEEL_DIAMETER * 1000.0f) - corr;

    if (rpm_l >  VEL_RPM_MAX) rpm_l =  VEL_RPM_MAX;//限幅
    if (rpm_l < -VEL_RPM_MAX) rpm_l = -VEL_RPM_MAX;
    if (rpm_r >  VEL_RPM_MAX) rpm_r =  VEL_RPM_MAX;
    if (rpm_r < -VEL_RPM_MAX) rpm_r = -VEL_RPM_MAX;

    remote_slew_l = rpm_l;
    remote_slew_r = rpm_r;

    motor_speed_control1((int)rpm_l, current_left);//给pwm
    motor_speed_control2((int)rpm_r, current_right);
}

void Motor_CoastStop(float current_left, float current_right)//平滑控制减速
{
    /* Start the ramp from the measured speed, so it works for the auto path
     * too (remote_slew is only updated by the remote drive functions). */
    if (motor_stop_ramp_active == 0U) {
        motor_stop_ramp_l = current_left;
        motor_stop_ramp_r = current_right;
        motor_stop_ramp_active = 1U;
    }

    motor_stop_ramp_l = slew_to(&motor_stop_ramp_l, 0.0f, STOP_RAMP_RPM_PER_CYCLE);
    motor_stop_ramp_r = slew_to(&motor_stop_ramp_r, 0.0f, STOP_RAMP_RPM_PER_CYCLE);

    /* Ramp down to STOP_HARD_BRAKE_RPM, then short-brake: the remaining
     * velocity is small enough that the body does not pitch. */
    if (fabsf(current_left) < STOP_HARD_BRAKE_RPM &&
        fabsf(current_right) < STOP_HARD_BRAKE_RPM) {
        motor_stop_ramp_active = 0U;
        Motor_Brake();
        return;
    }

    motor_speed_control1((int)motor_stop_ramp_l, current_left);
    motor_speed_control2((int)motor_stop_ramp_r, current_right);
}


void Motor_Init(void) {//初始化
    motor_initialized = 1U;
    __HAL_TIM_SET_PRESCALER(&MOTOR_TIM, 16 - 1);
    __HAL_TIM_SET_AUTORELOAD(&MOTOR_TIM, MOTOR_PWM_PERIOD);
    HAL_TIM_PWM_Start(&MOTOR_TIM, MOTOR1_CHANNEL);
    HAL_TIM_PWM_Start(&MOTOR_TIM, MOTOR2_CHANNEL);
    HAL_TIM_Encoder_Start(&MOTOR1_ENCODER_TIM, TIM_CHANNEL_ALL);
		HAL_TIM_Encoder_Start(&MOTOR2_ENCODER_TIM, TIM_CHANNEL_ALL);
    Set_Motor1_PWM(0);
    Set_Motor2_PWM(0);
    Motor_ResetEncoders();
    speed_pid_init();
}

void Motor_EmergencyStop(void) {//上电先置零
    if (motor_initialized == 0U) return;

    Set_Motor1_PWM(0);
    Set_Motor2_PWM(0);
    remote_heading_active = 0U;
    remote_heading_command_active = 0U;
    pid_reset(&speed_pid1);
    pid_reset(&speed_pid2);
    pid_reset(&angle_pid);
}

static int clamp_pwm(int pwm) {//限幅
    if (pwm > MOTOR_PWM_MAX) return MOTOR_PWM_MAX;
    if (pwm < -MOTOR_PWM_MAX) return -MOTOR_PWM_MAX;
    return pwm;
}

static float wrap_angle_delta(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* TB6612FNG: PA8=PWMA, PD10/PD11=AIN1/AIN2. */
void Set_Motor1_PWM(int pwm) {//设置pwm
    int magnitude;

    pwm = clamp_pwm(pwm);
    magnitude = pwm < 0 ? -pwm : pwm;

    if (pwm > 0) {
        HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR1_CHANNEL, magnitude);
    } else if (pwm < 0) {
        HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR1_CHANNEL, magnitude);
    } else {
        HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR1_CHANNEL, 0U);
    }
    debug_pwm1 = pwm;
}

/* TB6612FNG: PA9=PWMB, PC8/PC9=BIN1/BIN2. */
void Set_Motor2_PWM(int pwm) {
    int magnitude;

    pwm = clamp_pwm(pwm);
    magnitude = pwm < 0 ? -pwm : pwm;

    if (pwm > 0) {
        HAL_GPIO_WritePin(MOTOR_R_IN1_GPIO_Port, MOTOR_R_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_GPIO_Port, MOTOR_R_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR2_CHANNEL, magnitude);
    } else if (pwm < 0) {
        HAL_GPIO_WritePin(MOTOR_R_IN1_GPIO_Port, MOTOR_R_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_GPIO_Port, MOTOR_R_IN2_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR2_CHANNEL, magnitude);
    } else {
        HAL_GPIO_WritePin(MOTOR_R_IN1_GPIO_Port, MOTOR_R_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_GPIO_Port, MOTOR_R_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR2_CHANNEL, 0U);
    }
    debug_pwm2 = pwm;
}

float Motor_GetSpeedRPM(MotorId motor_id) {//获得电机转速
    if (motor_id != MOTOR_ID_1 && motor_id != MOTOR_ID_2) return 0.0f;
		return motor_speed_rpm[motor_id];//返回电机的转速
}

static void Motor1_UpdateEncoderCount(void) {//编码器更新值
    uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&MOTOR1_ENCODER_TIM);//获得定时器3的脉冲值
	//这属于硬件读值直接读取tim3寄存器的值
    int32_t delta = (int32_t)current - (int32_t)motor1_encoder_previous;//本次-上次=这个周期内转了多少脉冲
    if (delta > INT16_MAX) delta -= 65536;//处理正向溢出
    else if (delta < INT16_MIN) delta += 65536;//处理反向溢出
		motor1_encoder_count -= delta;//累加也就是编码器开机到现在的所有值
    debug_encoder1_count = motor1_encoder_count;
		motor1_encoder_previous = current;//电机现在的值传递给上一次
}

static void Motor2_UpdateEncoderCount(void) {//编码器更新值
    uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&MOTOR2_ENCODER_TIM);//获得定时器5的值
    int32_t delta = (int32_t)current - (int32_t)motor2_encoder_previous;
    if (delta > INT16_MAX) delta -= 65536;
    else if (delta < INT16_MIN) delta += 65536;
    motor2_encoder_count += delta;
    debug_encoder2_count = motor2_encoder_count;
    motor2_encoder_previous = current;
}


static void reset_encoder_state(MotorId motor_id) {//编码器初始化
    if (motor_id == MOTOR_ID_1) {
        __HAL_TIM_SET_COUNTER(&MOTOR1_ENCODER_TIM, 0U);
        motor1_encoder_count = 0;
        motor1_encoder_previous = 0U;
        speed_last_count[MOTOR_ID_1] = 0;
        motor_speed_rpm[MOTOR_ID_1] = 0.0f;
        debug_encoder1_count = 0;
    } else {
        __HAL_TIM_SET_COUNTER(&MOTOR2_ENCODER_TIM, 0U);
        motor2_encoder_count = 0;
        motor2_encoder_previous = 0U;
        speed_last_count[MOTOR_ID_2] = 0;
        motor_speed_rpm[MOTOR_ID_2] = 0.0f;
        debug_encoder2_count = 0;
    }
}

void Motor_ResetEncoders(void) {//编码器初始化调用
    uint32_t primask = __get_PRIMASK();//看到现在启动多长时间
    __disable_irq();//关中断
    reset_encoder_state(MOTOR_ID_1);
    reset_encoder_state(MOTOR_ID_2);
    if (primask == 0U) __enable_irq();//开中断
}

void Reset_Motor1_Encoder(void) {//编码器1初始化调用
    uint32_t primask = __get_PRIMASK();//看到现在启动多长时间
    __disable_irq();//关中断
    reset_encoder_state(MOTOR_ID_1);
    if (primask == 0U) __enable_irq();
}

void Reset_Motor2_Encoder(void) {//编码器2初始化调用
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    reset_encoder_state(MOTOR_ID_2);
    if (primask == 0U) __enable_irq();
}

void Motor_UpdateFeedback(void) {//更新电机一个周期平均速度
    Motor1_UpdateEncoderCount();
    Motor2_UpdateEncoderCount();

    motor_check_stall();

    int32_t count1 = motor1_encoder_count;
    int32_t count2 = motor2_encoder_count;
    int32_t delta1 = count1 - speed_last_count[MOTOR_ID_1];//一个周期期间的速度数
    int32_t delta2 = count2 - speed_last_count[MOTOR_ID_2];
		speed_last_count[MOTOR_ID_1] = count1;//保留上一个速度
    speed_last_count[MOTOR_ID_2] = count2;
    motor_speed_rpm[MOTOR_ID_1] = (float)delta1 * 60.0f /
																	(MOTOR_ENCODER_COUNTS_PER_REV * MOTOR_CONTROL_PERIOD_SECONDS);//计算电机速度
    motor_speed_rpm[MOTOR_ID_2] = (float)delta2 * 60.0f /
                                  (MOTOR_ENCODER_COUNTS_PER_REV * MOTOR_CONTROL_PERIOD_SECONDS);
}

int32_t Motor_GetEncoderCount(MotorId motor_id) {//获得编码器的数
    if (motor_id == MOTOR_ID_1) return motor1_encoder_count;
    if (motor_id == MOTOR_ID_2) return motor2_encoder_count;
    return 0;
}



void pid_init(PID *pid, float p, float i, float d, float maxI, float maxOut, int target) {
    pid->kp = p; pid->ki = i; pid->kd = d;
    pid->max_change_i = maxI; pid->max_output = maxOut; pid->target = target;
    pid_reset(pid);
}

void pid_reset(PID *pid) {//pid清零
    pid->change_i = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
		pid->last_last_error= 0.0f;
    pid->output = 0.0f;
	
}

void Motor_ResetAutoControl(void) {//初始化自动控制的所有东西
    pid_reset(&distance_pid);//初始化
    pid_reset(&angle_pid);
    pid_reset(&speed_pid1);
    pid_reset(&speed_pid2);
    auto_heading_aligned = 0U;
    auto_align_stable_count = 0U;
    auto_distance_origin = 0;
    auto_yaw_previous_deg = 0.0f;
    auto_yaw_travel_deg = 0.0f;
    auto_yaw_initialized = 0U;
    remote_heading_active = 0U;
    remote_heading_command_active = 0U;
    base_speed = 0.0f;
    auto_ramped_speed = 0.0f;
    turn_adjust = 0.0f;
    auto_yaw_rate_lpf = 0.0f;
}

float pid_position(PID *pid, float target, float current) {//位置式pid
    pid->last_error = pid->error;
    pid->error = target - current;
    pid->change_i += pid->error;//历史总误差i的值
    if (pid->change_i > pid->max_change_i) pid->change_i = pid->max_change_i;
    if (pid->change_i < -pid->max_change_i) pid->change_i = -pid->max_change_i;//限幅
    pid->output = pid->kp * pid->error + pid->ki * pid->change_i +
                  pid->kd * (pid->error - pid->last_error);//公式输出pulse值
    if (pid->output > pid->max_output) pid->output = pid->max_output;
    if (pid->output < -pid->max_output) pid->output = -pid->max_output;//限幅
		a=target;
		b=current;
    return pid->output;
}

static float pid_incremental(PID *pid, float target, float current,
                             float feedforward) {//增量式pid
    const float DELTA_MAX = 500.0f;
    float error = target - current;//误差
    float delta_output = pid->kp * (error - pid->error) + pid->ki * error +
                         pid->kd * (error - 2.0f * pid->error + pid->last_error);//本次增量

    if (delta_output > DELTA_MAX) delta_output = DELTA_MAX;//本次增量限幅
    if (delta_output < -DELTA_MAX) delta_output = -DELTA_MAX;

    pid->last_last_error = pid->last_error;//值的传递
    pid->last_error = pid->error;
    pid->error = error;

    if (pid->output > pid->max_output) pid->output = pid->max_output;
    if (pid->output < -pid->max_output) pid->output = -pid->max_output;//限幅上次输出pwm值

    float new_output = pid->output + delta_output;//增量式=上次输出+本次增量
    if (!((new_output > pid->max_output && delta_output > 0.0f) ||
          (new_output < -pid->max_output && delta_output < 0.0f) ||
          (new_output + feedforward > MOTOR_PWM_MAX && delta_output > 0.0f) ||
          (new_output + feedforward < -MOTOR_PWM_MAX && delta_output < 0.0f))) {//积分抗饱和
        pid->output = new_output;//如果数据对就传递
    }
    if (pid->output > pid->max_output) pid->output = pid->max_output;
    if (pid->output < -pid->max_output) pid->output = -pid->max_output;//pwm限幅
    return pid->output;
}

void speed_pid_init(void) {//给个初始值
    // 距离环：位置式 PD (Ki = 0)
    pid_init(&distance_pid, 0.0005f, 0.0f, 0.0f, 0,MOTOR_AUTO_MAX_SPEED_RPM, 0);//老板根据误差指挥（速度）
    // 角度环：位置式PD
    pid_init(&angle_pid, 1.8f, 0.0f, 0.0f, 0.0f, 360.0f, 0);
    pid_init(&speed_pid1, 3.0f, 1.6f, 0.0f, 0, MOTOR_PWM_MAX, 0);//根据指挥来更改控制（pwm）
    pid_init(&speed_pid2, 3.0f, 1.6f, 0.0f, 0, MOTOR_PWM_MAX, 0);
}

PID *get_speed_pid1(void) { return &speed_pid1; }
PID *get_speed_pid2(void) { return &speed_pid2; }

bool Motor_SetPIDGains(MotorPidLoop loop, float kp, float ki, float kd) {//判断现在用哪个环并给对应的pid赋值
    uint32_t primask;
    PID *pid;

    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        kp < 0.0f || kp > 20.0f ||
        ki < 0.0f || ki > 20.0f ||
        kd < 0.0f || kd > 20.0f) {//pid参数失效
        return false;
    }

    if (loop != MOTOR_PID_SPEED &&
        loop != MOTOR_PID_DISTANCE &&
				loop != MOTOR_PID_ANGLE) {//和规定的三个环不一样返回
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    switch (loop) {
        case MOTOR_PID_SPEED:
            speed_pid1.kp = kp;
            speed_pid1.ki = ki;
            speed_pid1.kd = kd;
            pid_reset(&speed_pid1);//赋完值就重置
            speed_pid2.kp = kp;
            speed_pid2.ki = ki;
            speed_pid2.kd = kd;
						pid_reset(&speed_pid2);//速度环有两个电机要赋值所以直接赋值
            break;
        case MOTOR_PID_DISTANCE:
            pid = &distance_pid;//只有一个自己赋值pid
            break;
        case MOTOR_PID_ANGLE:
            pid = &angle_pid;
            break;
        default:
            if (primask == 0U) __enable_irq();
            return false;
    }

    if (loop != MOTOR_PID_SPEED) {//给上面两个距离环和角度环赋值
        pid->kp = kp;
        pid->ki = ki;
        pid->kd = kd;
        pid_reset(pid);
    }
    if (primask == 0U) __enable_irq();
    return true;
}

static int motor_speed_pid_output(PID *pid, int target_speed, float current_speed,
                                  int static_friction_ff) {//计算pwm值
    pid->target = target_speed;

    float feedforward = 0.0f;//摩擦补偿前馈
    if (target_speed != 0) {
        float speed_in_command_direction =
            (target_speed > 0) ? current_speed : -current_speed;//现在速度绝对值
        if (speed_in_command_direction >= 0.0f) {
            if (speed_in_command_direction <= MOTOR_FRICTION_VELOCITY_START_RPM) {//现在速度小于摩擦补偿前馈速度
                feedforward = (float)static_friction_ff;//给个摩擦补偿前馈
						} else if (speed_in_command_direction >= MOTOR_FRICTION_VELOCITY_MOVING_RPM) {//电机克服摩擦力
                feedforward = (float)MOTOR_MOVING_FRICTION_FF;//给500
            } else {
                float ratio = (speed_in_command_direction -
                               MOTOR_FRICTION_VELOCITY_START_RPM) /
                              (MOTOR_FRICTION_VELOCITY_MOVING_RPM -
															MOTOR_FRICTION_VELOCITY_START_RPM);//克服摩檫力的进度条
                feedforward = (float)static_friction_ff +
                    ratio * ((float)MOTOR_MOVING_FRICTION_FF -
                             (float)static_friction_ff);//让2100到500丝滑变化
            }
            if (target_speed < 0) feedforward = -feedforward;
        }
    } else if (fabsf(current_speed) > 5.0f) {
        /* Target is zero -> brake: constant torque against the motion. */
        feedforward = (current_speed > 0.0f) ? -(float)STOP_BRAKE_FF
                                             :  (float)STOP_BRAKE_FF;
    }

    float pid_output = pid_incremental(pid, target_speed, current_speed, feedforward);
    return clamp_pwm((int)(pid_output + feedforward));
}

PID motor_speed_control1(int target_speed, float current_speed) {//给pwm
    int pwm = motor_speed_pid_output(&speed_pid1, target_speed, current_speed,
                                     MOTOR1_FRICTION_FF);
    debug_pwm1 = pwm;
    Set_Motor1_PWM(pwm);
    return speed_pid1;
}


PID motor_speed_control2(int target_speed, float current_speed) {
    int pwm = motor_speed_pid_output(&speed_pid2, target_speed, current_speed,
                                     MOTOR2_FRICTION_FF);
    debug_pwm2 = pwm;
    Set_Motor2_PWM(pwm);
    return speed_pid2;
}

void Motor_RemoteDrive(int target_left, int target_right,
                       float current_left, float current_right,
												 float yaw_deg, float yaw_rate_dps, bool yaw_valid) {//根据遥控发的指令锁存当前角度直线跑
    float turn_limit;
    int left_target;
    int right_target;
    float left  = slew_to(&remote_slew_l, (float)target_left,  REMOTE_ACCEL_RPM_PER_CYCLE);//走一步的速度
    float right = slew_to(&remote_slew_r, (float)target_right, REMOTE_ACCEL_RPM_PER_CYCLE);
    motor_stop_ramp_active = 0U;
    float speed_difference = fabsf(left - right);//两个速度的差值绝对值
    bool same_direction = (left > 0.0f && right > 0.0f) ||
													(left < 0.0f && right < 0.0f);//判断两轮是不是同向
    bool straight_command = same_direction &&
                            fabsf(left) >= REMOTE_STRAIGHT_MIN_RPM &&
                            fabsf(right) >= REMOTE_STRAIGHT_MIN_RPM &&
														speed_difference <= REMOTE_STRAIGHT_DIFF_RPM;//判断是不是直行（同向 速度不能太小 速度差小）

    if (remote_heading_command_active != 0U) {//如当前是航向锁定模式，先清除并重置角度环
        remote_heading_command_active = 0U;
        remote_heading_active = 0U;
        remote_turn_slew = 0.0f;
        pid_reset(&angle_pid);
    }

    if (straight_command && yaw_valid) {
        if (remote_heading_active == 0U) {//首次进入直行模式，锁存当前车头角度作为目标
            remote_target_yaw = yaw_deg;// 锁存目标航向
            remote_heading_active = 1U;// 开启航向锁定标志
            remote_turn_slew = 0.0f;
            pid_reset(&angle_pid);
        }

        float error = remote_target_yaw - yaw_deg;//设置角度误差
        while (error > 180.0f) error -= 360.0f;
        while (error < -180.0f) error += 360.0f;

        turn_adjust = pid_position(&angle_pid, yaw_deg + error, yaw_deg) -
                      ANGLE_GYRO_DAMPING * yaw_rate_dps;//位置pid设置改变角度pwm-陀螺仪阻尼
        turn_limit = fabsf(left);
        if (fabsf(right) < turn_limit) turn_limit = fabsf(right);
        turn_limit *= REMOTE_TURN_BASE_RATIO;
        if (turn_limit > ANGLE_TURN_SPEED_LIMIT)
            turn_limit = ANGLE_TURN_SPEED_LIMIT;
        if (turn_adjust > turn_limit) turn_adjust = turn_limit;
        if (turn_adjust < -turn_limit) turn_adjust = -turn_limit;

        turn_adjust = slew_to(&remote_turn_slew, turn_adjust,
                              REMOTE_TURN_ACCEL_RPM_PER_CYCLE);
        if (turn_adjust > turn_limit) turn_adjust = turn_limit;
        if (turn_adjust < -turn_limit) turn_adjust = -turn_limit;
        remote_turn_slew = turn_adjust;

        left += turn_adjust;//修改到左右轮上
        right -= turn_adjust;
    } else if (remote_heading_active != 0U) {//如果角度已经对齐
        remote_heading_active = 0U;
        remote_turn_slew = 0.0f;
        pid_reset(&angle_pid);
    } else {
        remote_turn_slew = 0.0f;
    }

    if (left > 300.0f) left = 300.0f;
    else if (left < -300.0f) left = -300.0f;//限幅
    if (right > 300.0f) right = 300.0f;
    else if (right < -300.0f) right = -300.0f;
//进入低层速度环执行
    left_target = (int)left;
    right_target = (int)right;
    if (left_target == 0 && fabsf(current_left) < REMOTE_STOP_SPEED_RPM) {
        pid_reset(&speed_pid1);
        Set_Motor1_PWM(0);
    } else {
        motor_speed_control1(left_target, current_left);
    }

    if (right_target == 0 && fabsf(current_right) < REMOTE_STOP_SPEED_RPM) {
        pid_reset(&speed_pid2);
        Set_Motor2_PWM(0);
    } else {
        motor_speed_control2(right_target, current_right);
    }
}

void Motor_RemoteHeadingDrive(int target_speed, float target_yaw_deg,
                              float current_left, float current_right,
                              float yaw_deg, float yaw_rate_dps,
																bool yaw_valid) {//根据上位机发的指令调整跑
    float turn_adjust = 0.0f;
    float left;
    float right;

    motor_stop_ramp_active = 0U;

    if (remote_heading_command_active == 0U) {//遥控激活
        remote_heading_command_active = 1U;
        remote_heading_active = 0U;
        remote_turn_slew = 0.0f;
        pid_reset(&angle_pid);
    }

    if (yaw_valid) {//陀螺仪数据有效
        float error = wrap_angle_delta(target_yaw_deg - yaw_deg);//角度误差
        float speed_abs = fabsf((float)target_speed);//它就是用来求一个单精度浮点数（float）的绝对值
        float turn_limit;
        float base_turn_limit;
        float blend;

        if (speed_abs <= ANGLE_TURN_BLEND_START_RPM) {//低速时保留原地转向能力
            /* Rotating in place: full authority, otherwise the car cannot turn. */
            turn_limit = ANGLE_TURN_SPEED_LIMIT;
        } else {
            base_turn_limit = ANGLE_TURN_LIMIT_PER_RPM * speed_abs;//转向基础限制
            if (base_turn_limit < ANGLE_TURN_LIMIT_MIN)
								base_turn_limit = ANGLE_TURN_LIMIT_MIN;//如果转向差速小于克服摩檫力的速度就等于他

            if (speed_abs < ANGLE_TURN_BLEND_END_RPM) {//小于15
                blend = (speed_abs - ANGLE_TURN_BLEND_START_RPM) /
                        (ANGLE_TURN_BLEND_END_RPM - ANGLE_TURN_BLEND_START_RPM);//5到15之间的比例速度
                turn_limit = ANGLE_TURN_SPEED_LIMIT +
                             blend * (base_turn_limit - ANGLE_TURN_SPEED_LIMIT);//通过比例从80平滑降到10
            } else {
                turn_limit = base_turn_limit;
            }

            if (turn_limit > ANGLE_TURN_SPEED_LIMIT)//限幅
                turn_limit = ANGLE_TURN_SPEED_LIMIT;
        }

        if (fabsf(error) < ANGLE_ERROR_DEADBAND_DEG) error = 0.0f;//误差小于转弯死区停止

        turn_adjust = pid_position(&angle_pid, yaw_deg + error, yaw_deg) -
                      ANGLE_DAMPING * yaw_rate_dps;//位置式pid

        if (turn_adjust >  turn_limit) turn_adjust =  turn_limit;//转向限制
        if (turn_adjust < -turn_limit) turn_adjust = -turn_limit;
    } else {
        pid_reset(&angle_pid);
    }

    left  = slew_to(&remote_slew_l, (float)target_speed, REMOTE_ACCEL_RPM_PER_CYCLE) + turn_adjust;//把转向揉到每一步里
    right = slew_to(&remote_slew_r, (float)target_speed, REMOTE_ACCEL_RPM_PER_CYCLE) - turn_adjust;

    if (left > 300.0f) left = 300.0f;//限幅
    else if (left < -300.0f) left = -300.0f;
    if (right > 300.0f) right = 300.0f;
    else if (right < -300.0f) right = -300.0f;

    if ((int)left == 0 && fabsf(current_left) < REMOTE_STOP_SPEED_RPM) {//设置pwm
        pid_reset(&speed_pid1);
        Set_Motor1_PWM(0);
    } else {
        motor_speed_control1((int)left, current_left);
    }

    if ((int)right == 0 && fabsf(current_right) < REMOTE_STOP_SPEED_RPM) {
        pid_reset(&speed_pid2);
        Set_Motor2_PWM(0);
    } else {
        motor_speed_control2((int)right, current_right);
    }
}

/* Long multi-turn rotation: while the error is larger than this, spin at a
 * fixed differential.  The angle PID saturates at 90 there, while the gyro
 * damping term can reach ~200, so turn_adjust flips sign every few cycles
 * and the car only wobbles instead of rotating.  Only the final 20 degrees
 * use the angle PID. */
#define AUTO_TURN_COARSE_DEG 28.0f//粗调结束角度
#define AUTO_TURN_COARSE_RPM 60.0f//粗调速度
#define AUTO_TURN_BRAKE_RPM  15.0f   //转向结束反向给rpm停止

int Auto_Drive_Task(int target_dist, float target_angle,
                    float max_speed_rpm)//自动跑时先转弯在直行
{
	/*编码器*/
	int32_t Encoder1;
	int32_t Encoder2;
	int64_t encoder_average_raw;
	motor_stop_ramp_active = 0U;
	Encoder1=Motor_GetEncoderCount(MOTOR_ID_1);
	Encoder2=Motor_GetEncoderCount(MOTOR_ID_2);
	encoder_average_raw=((int64_t)Encoder1-start_Encoder_L+
	                     (int64_t)Encoder2-start_Encoder_R)/2;//小车中心速度
	/*陀螺仪*/
	HWT101_Data imu_data;
	float current_angle=get_hwt101data();
	float yaw_rate=0.0f;
	if (HWT101_GetData(&imu_data))//获取陀螺仪的值
	{
		current_angle=imu_data.yaw_deg;
		yaw_rate=imu_data.gyro_dps[2];
	}
	auto_yaw_rate_lpf += 0.28f * (yaw_rate - auto_yaw_rate_lpf);//滤波让行动变成多段执行以此来变缓

    if (auto_yaw_initialized == 0U) {
        auto_yaw_previous_deg = current_angle;
        auto_yaw_travel_deg = 0.0f;
        auto_yaw_initialized = 1U;
    } else {
        auto_yaw_travel_deg +=
            wrap_angle_delta(current_angle - auto_yaw_previous_deg);//记录转的所有误差
				auto_yaw_previous_deg = current_angle;//把现在的速度传递到上一次的记录里
    }

	float error=target_angle-auto_yaw_travel_deg;//每一次角度都是从0开始所以累计角度就是转到多少度
	if (fabsf(error) > AUTO_TURN_COARSE_DEG) {//粗调模式给60rpm
		turn_adjust = (error > 0.0f) ? AUTO_TURN_COARSE_RPM : -AUTO_TURN_COARSE_RPM;
	} else {
		float p_term = pid_position(&angle_pid, target_angle, auto_yaw_travel_deg);//pid调角度
		float damp = ANGLE_GYRO_DAMPING * auto_yaw_rate_lpf;//对角速度做转弯阻尼（相当于d）
		turn_adjust = p_term - damp;//pid算的速度去掉阻尼
		if (turn_adjust * error < 0.0f) {//如果转弯的角度和误差相反就反向
			if (turn_adjust >  AUTO_TURN_BRAKE_RPM) turn_adjust =  AUTO_TURN_BRAKE_RPM;
			if (turn_adjust < -AUTO_TURN_BRAKE_RPM) turn_adjust = -AUTO_TURN_BRAKE_RPM;
		}
		if (fabsf(error) < 0.5f) turn_adjust=0.0f;//角度死区
	}

	if (auto_heading_aligned == 0U)//转向完成
	{
		if (fabsf(error) <= AUTO_ALIGN_ANGLE_TOLERANCE_DEG &&
		    fabsf(yaw_rate) <= AUTO_ALIGN_YAW_RATE_TOLERANCE_DPS)//角度和角速度是否在规定数值里
		{
			if (auto_align_stable_count < AUTO_ALIGN_STABLE_CYCLES)//当车稳定50ms后才算到达
			{
				auto_align_stable_count++;
			}
		}
		else
		{
			auto_align_stable_count=0U;//否则重新计数
		}

		if (auto_align_stable_count >= AUTO_ALIGN_STABLE_CYCLES)//角度稳定后
		{
			auto_heading_aligned=1U;
			auto_distance_origin=encoder_average_raw;//把现在的编码器当起始点
			auto_align_stable_count=0U;//计数置零
			pid_reset(&distance_pid);//重置pid
			pid_reset(&angle_pid);
			pid_reset(&speed_pid1);
			pid_reset(&speed_pid2);
			auto_ramped_speed=0.0f;//斜坡起步速度归零
			target_speed_1=0;//目标速度设置为零
			target_speed_2=0;
			return 0;//直接跳出去不会执行下面的
		}

		if (turn_adjust > ANGLE_TURN_SPEED_LIMIT) turn_adjust=ANGLE_TURN_SPEED_LIMIT;
		if (turn_adjust < -ANGLE_TURN_SPEED_LIMIT) turn_adjust=-ANGLE_TURN_SPEED_LIMIT;//限幅
		target_speed_1=(int)(turn_adjust);
		target_speed_2=(int)(-turn_adjust);
		return 0;
	}
/*直行*/
	int64_t Encoder_average=encoder_average_raw-auto_distance_origin;//从起点开始计
  int64_t distance_error=(int64_t)target_dist-(int64_t)Encoder_average;//距离的错误
  if (distance_error < 0) distance_error=-distance_error;
  float speed1=Motor_GetSpeedRPM(MOTOR_ID_1);
  float speed2=Motor_GetSpeedRPM(MOTOR_ID_2);
  if(distance_error<ARRIVE_DISTANCE_TOLERANCE_PULSES &&
     fabsf(error)<ARRIVE_ANGLE_TOLERANCE_DEG &&
     fabsf(speed1)<ARRIVE_SPEED_TOLERANCE_RPM &&
     fabsf(speed2)<ARRIVE_SPEED_TOLERANCE_RPM)//位置、角度和速度均稳定后才算到达
  {
  	pid_reset(&distance_pid);//pid重置
    pid_reset(&angle_pid);
    pid_reset(&speed_pid1);
    pid_reset(&speed_pid2);
    auto_heading_aligned=0U;
    auto_align_stable_count=0U;
    auto_distance_origin=0;
    auto_ramped_speed=0.0f;
    return 1; // 到达
  }
	c=turn_adjust;
  if (turn_adjust > ANGLE_DRIVE_CORRECTION_LIMIT)//边走边微调的限幅
	  turn_adjust=ANGLE_DRIVE_CORRECTION_LIMIT;
  if (turn_adjust < -ANGLE_DRIVE_CORRECTION_LIMIT)
	  turn_adjust=-ANGLE_DRIVE_CORRECTION_LIMIT;

	base_speed=pid_position(&distance_pid,target_dist,(float)Encoder_average);//基础速度
	if (base_speed > max_speed_rpm) base_speed=max_speed_rpm;//确认正反速度
	else if (base_speed < -max_speed_rpm) base_speed=-max_speed_rpm;
	if (distance_error <= ARRIVE_DISTANCE_TOLERANCE_PULSES)
	{
		base_speed=0.0f;
	}
	else
	{
		
		float error_mm = (float)distance_error *
			(3.1415926f * WHEEL_DIAMETER * 1000.0f) / MOTOR_ENCODER_COUNTS_PER_REV;//错误的mm
		float direction = (target_dist >= Encoder_average) ? 1.0f : -1.0f;//判断是超过目标还是没到达目标
		float approach_rpm = DISTANCE_APPROACH_RPM;//快到达目标时的速度
		if (approach_rpm > max_speed_rpm) approach_rpm = max_speed_rpm;//对快到达速度给限幅
		float tol_mm = (float)ARRIVE_DISTANCE_TOLERANCE_PULSES *
			(3.1415926f * WHEEL_DIAMETER * 1000.0f) / MOTOR_ENCODER_COUNTS_PER_REV;//规定的mm
		if (error_mm > DISTANCE_APPROACH_START_MM) {//粗跑
			base_speed = direction * max_speed_rpm;//最大速度
		} else {//细跑
			float v_mm_s = sqrtf(2.0f * DISTANCE_DECEL_MM_S2 * (error_mm - tol_mm));
			float rpm = v_mm_s * 60.0f /
				(3.1415926f * WHEEL_DIAMETER * 1000.0f);//把距离换算成rpm
			if (rpm > approach_rpm) rpm = approach_rpm;
			if (rpm < 0.0f) rpm = 0.0f;
			base_speed = direction * rpm;//用细跑的速度来
		}
	}	float speed_delta=base_speed-auto_ramped_speed;//下一次速度增加到量
	if (speed_delta > AUTO_SPEED_RAMP_RPM_PER_CYCLE)
	{
		speed_delta=AUTO_SPEED_RAMP_RPM_PER_CYCLE;//强制速度只增加一点
	}
	else if (speed_delta < -AUTO_SPEED_RAMP_RPM_PER_CYCLE)
	{
		speed_delta=-AUTO_SPEED_RAMP_RPM_PER_CYCLE;
	}
	auto_ramped_speed+=speed_delta;//加上速度增加量
	/*左右速度限幅*/
	float left_speed=auto_ramped_speed+turn_adjust;
	float right_speed=auto_ramped_speed-turn_adjust;
	if (left_speed > max_speed_rpm) left_speed=max_speed_rpm;//
	else if (left_speed < -max_speed_rpm) left_speed=-max_speed_rpm;
	if (right_speed > max_speed_rpm) right_speed=max_speed_rpm;
	else if (right_speed < -max_speed_rpm) right_speed=-max_speed_rpm;
	target_speed_1=(int)left_speed;
	target_speed_2=(int)right_speed;
	return 0;

}


void Motor_Brake(void)//电机短路停车
{
    debug_pwm1 = 0;
    debug_pwm2 = 0;
    Motor_ResetSlew();
    HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_R_IN1_GPIO_Port, MOTOR_R_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_R_IN2_GPIO_Port, MOTOR_R_IN2_Pin, GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR1_CHANNEL, 0U);
    __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR2_CHANNEL, 0U);

    remote_heading_active = 0U;
    remote_heading_command_active = 0U;
    pid_reset(get_speed_pid1());
    pid_reset(get_speed_pid2());
}
