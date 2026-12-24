/*
 * 四、callback.c
 * 用下面的内容替换整个文件。
 *
 * 流程：自动去程 -> VLink手动抓取 -> 导航到安全区放置
 * -> 后退掉头到扫描点持续转动 -> 等待下一次VLink确认并循环。
 *
 * 串口解析放主循环；100Hz中断负责反馈和运动控制。
 */

#include "callback.h"
#include "motor.h"
#include "servo.h"
#include "tim.h"
#include "uart.h"
#include "hwt101.h"
#include "oled.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define IMU_YAW_TIMEOUT_MS   100U//IMU yaw数据超时时间
#define UPSTREAM_TIMEOUT_MS  250U//上位机指令超时时间
#define FAULT_MOTOR_STALL         2U
#define FAULT_IMU                 5U
#define FAULT_SPEED               6U
#define MOTOR_STALL_RECOVERY_DELAY_MS 5000U
#define FAULT_IMU_RECOVERY_DELAY_MS   2000U
#define FAULT_SPEED_RECOVERY_DELAY_MS 2000U
#define FAULT_MAX_AUTO_RECOVERIES     5U
#define FAULT_AUTO_RESET_MS        15000U  /* 0 = no automatic MCU reset */
#define MISSION_FIRST_DISTANCE_MM  750//第一段距离
#define MISSION_SECOND_DISTANCE_MM 1500//第二段距离
#define MISSION_ZONE_BACKUP_MM     200//安全区后退距离
#define MISSION_SPEED_RPM           150.0f//行驶速度
#define MISSION_SCAN_SPEED_RPM      15//扫描速度
#define MISSION_ZONE_X_MM         1500//安全区X坐标
#define MISSION_ZONE_Y_MM          200//安全区Y坐标
#define MISSION_SCAN_X_MM         1500//扫描点X坐标
#define MISSION_SCAN_Y_MM          800//扫描点Y坐标
#define MISSION_START_RIGHT_X_MM  3000//起始点右X坐标
#define MISSION_DROP_SERVO_DEG     128//投放舵机角度
#define MISSION_SERVO_SETTLE_MS    500U//舵机稳定时间
#define MISSION_LEFT_TURN_DEG      360.0f

#define MISSION_VISION_STUB   0
#define MISSION_STUB_GRAB_MS  3000U

volatile uint32_t debug_isr_cycles_last;
volatile uint32_t debug_isr_cycles_max;
/*
 * 遥测要求“右转为正”。
 * 若实际测得右转时HWT101的yaw减小，将这里改为 -1.0f。
 * 本宏仅转换上报角度，不改变原有自动控制的角度定义。
 */
#define TELEMETRY_YAW_SIGN   1.0f//

volatile AppStage app_stage = APP_WAIT_START;//等待按键选模式、开始
volatile CarMode car_mode = MODE_STOP;//停止模式

volatile float current_speed1;
volatile float current_speed2;

volatile uint8_t auto_imu_fault_latched;//自动imu故障标志
volatile uint8_t upper_control_enabled;//上位机控制使能标志

float global_x;
float global_y;
float global_yaw;

volatile int debug_host_motor1_speed_rpm;
volatile int debug_host_motor2_speed_rpm;
volatile float debug_host_target_heading_deg;
volatile uint8_t debug_host_heading_valid;
volatile float debug_auto_target_angle_deg;
volatile int debug_host_left_servo_angle;
volatile int debug_host_right_servo_angle;
volatile int debug_host_middle_servo_angle;
volatile uint8_t debug_host_left_servo_valid;
volatile uint8_t debug_host_right_servo_valid;
volatile uint8_t debug_host_middle_servo_valid;
volatile int debug_actual_left_servo_angle;
volatile int debug_actual_right_servo_angle;
volatile int debug_actual_middle_servo_angle;

extern int target_speed_1;
extern int target_speed_2;
extern int32_t start_Encoder_L;
extern int32_t start_Encoder_R;
extern volatile int my_target_dist;
extern volatile float my_target_angle;

static UpstreamCommand values;
static uint8_t imu_invalid_cycles;
#if (MISSION_VISION_STUB != 0)
static uint32_t scan_stub_tick;
#endif

static volatile uint8_t auto_segment_done;//自动段完成标志
static volatile uint8_t upper_frame_received;//上位机指令接收标志
static volatile uint8_t watchdog_stopped;//上位机看门狗停止标志
static volatile uint8_t auto_arrival_brake_active;//自动到达刹车标志
static volatile uint32_t last_cmd_tick;//上位机指令接收时间戳
static volatile uint8_t fault_recovery_pending;
static volatile uint8_t fault_recovery_code;
static volatile uint32_t fault_recovery_tick;
static volatile uint8_t fault_recovery_count;
static AppStage emergency_restore_stage = APP_WAIT_START;//急停前状态

static int32_t second_segment_dist;//第二段距离
static float second_segment_angle;//第二段角度
static float second_segment_speed_rpm;//第二段速度
static float current_segment_speed_rpm;//当前段速度
static float map_yaw_offset_deg;//地图偏航角度偏移
static uint32_t mission_drop_deadline;//投放舵机稳定时间

static int32_t mission_distance_counts(int32_t distance_mm)//计算固定距离该转多少圈
{
    float counts = (float)distance_mm * MOTOR_ENCODER_COUNTS_PER_REV /
                   (3.1415926f * WHEEL_DIAMETER * 1000.0f);
    return (int32_t)lroundf(counts);
}

static float wrap_mission_angle(float angle_deg)//对角度的范围做处理
{
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

static bool is_auto_drive_stage(AppStage stage)//如果返回的不是这些模式
{
    return stage == APP_AUTO_FIRST ||
           stage == APP_AUTO_SECOND ||
           stage == APP_RETURN_HOME ||
           stage == APP_ZONE_BACKUP ||
           stage == APP_ZONE_TURN ||
           stage == APP_SCAN_APPROACH ||
           stage == APP_UPPER_MOVE;
}

static void stop_wheels(void)//根据不同情况来控制小车是停止还是滑行
{
    target_speed_1 = 0;
    target_speed_2 = 0;
    car_mode = MODE_STOP;
    if (auto_arrival_brake_active != 0U) {//到点：短路硬刹
        Motor_Brake();
    } else {
        Motor_CoastStop(current_speed1, current_speed2);//受控减速到低速再硬刹
    }
}

/* 调用者须保证不会与100Hz控制中断同时修改控制状态。 */
static void latch_stop(uint8_t fault_code)//故障停止
{
    if (app_stage != APP_HALTED) {
        fault_recovery_code = fault_code;
        fault_recovery_tick = HAL_GetTick();
        fault_recovery_pending = 1U;
    }

    app_stage = APP_HALTED;//强制停车或故障；复位后重新开始
    auto_sequence_active = 0U;//自动跑停止
    upper_control_enabled = 0U;//上位机控制使能
    auto_segment_done = 0U;//自动段完成标志
    upper_frame_received = 0U;//上位机接收指令标志
    auto_imu_fault_latched = 1U;//自动跑陀螺仪错误标志
    auto_arrival_brake_active = 0U;//自动到达刹车标志

    memset(&values, 0, sizeof(values));//把values这个结构体里面的所有内存全部强行填成0

    target_speed_1 = 0;
    target_speed_2 = 0;
    car_mode = MODE_STOP;
    Motor_Brake();//故障停车：短路硬刹
    Motor_ResetAutoControl();//初始化自动控制的所有东西
}

static void emergency_stop(void)//串口急停，不标记为故障
{
    if (app_stage != APP_EMERGENCY_STOP) {
        emergency_restore_stage = app_stage;
        app_stage = APP_EMERGENCY_STOP;
    }

    auto_sequence_active = 0U;
    upper_control_enabled = 0U;
    upper_frame_received = 0U;
    auto_segment_done = 0U;
    auto_arrival_brake_active = 0U;
    watchdog_stopped = 0U;

    memset(&values, 0, sizeof(values));
    target_speed_1 = 0;
    target_speed_2 = 0;
    car_mode = MODE_STOP;
    /* No immediate Motor_Brake() and no speed-PID reset here: the 100 Hz ISR
     * runs Motor_CoastStop (ramp to STOP_HARD_BRAKE_RPM) from the current
     * speed, then short-brakes.  That avoids the body pitching. */
}

static void clear_emergency_stop(void)
{
    if (app_stage != APP_EMERGENCY_STOP) {
        return;
    }

    if (emergency_restore_stage == APP_PICKUP_CONTROL ||
        emergency_restore_stage == APP_UPPER_CONTROL ||
        emergency_restore_stage == APP_SCAN) {
        app_stage = emergency_restore_stage;
        upper_control_enabled =
            (emergency_restore_stage == APP_PICKUP_CONTROL ||
             emergency_restore_stage == APP_UPPER_CONTROL) ? 1U : 0U;
    } else if (emergency_restore_stage == APP_UPPER_MOVE) {
        app_stage = APP_UPPER_CONTROL;
        upper_control_enabled = 1U;
    } else {
        app_stage = APP_HANDOFF;
        upper_control_enabled = 0U;
    }

    upper_frame_received = 0U;
    watchdog_stopped = 0U;
    memset(&values, 0, sizeof(values));
    Motor_ResetAutoControl();
    Motor_ResetVelocity();
}

/* 调用者须保证不会与100Hz控制中断同时修改控制状态。 */
static void prepare_segment(int32_t distance, float angle, float speed_rpm)//自动跑开始前的设置
{
    auto_arrival_brake_active = 0U;//未到达未刹车
    stop_wheels();//停止
    Motor_ResetEncoders();//两个编码器初始化
		Motor_ResetAutoControl();//电机初始化自动控制的所有东西

    start_Encoder_L = 0;//初始化
    start_Encoder_R = 0;

    my_target_dist = distance;//给目标值
    my_target_angle = angle;
    debug_auto_target_angle_deg = angle;
    current_segment_speed_rpm = speed_rpm;

    auto_segment_done = 0U;//自动段完成标志
    auto_sequence_active = 1U;//自动跑开始
    car_mode = MODE_AUTO;//设置自动跑模式
}

static void prepare_navigation_to(float target_x_mm, float target_y_mm,
                                  AppStage stage)//建立坐标轴点到点之间的导航跑
{
    float dx = target_x_mm - global_x * 1000.0f;//当前距离目标x的长度
    float dy = target_y_mm - global_y * 1000.0f;//当前距离目标y的长度
    float distance_mm = sqrtf(dx * dx + dy * dy);//sqrtf是开根号的意思两点之间的距离
    float bearing_deg = atan2f(dy, dx) * (180.0f / 3.1415926f);//根据坐标差值算弧度然后在变成角度
    float target_yaw_deg = -bearing_deg;//
    float relative_turn_deg = wrap_mission_angle(target_yaw_deg - global_yaw);//要转向的角度
		int32_t distance_counts = mission_distance_counts((int32_t)lroundf(distance_mm));//lroundf通过四舍五入把数字变整数

		if (distance_mm < 20.0f) {//距离在两厘米内就不需要转
        relative_turn_deg = 0.0f;
    }

    prepare_segment(distance_counts, relative_turn_deg, MISSION_SPEED_RPM);//这一段开始前的设置
    app_stage = stage;
}

bool Control_StartMission(int start_side)//建立了原点坐标轴之后的盲走
{
    HWT101_Data imu;
    uint32_t primask;
    uint32_t now = HAL_GetTick();//获得时间
    bool started = false;
		int32_t first_dist = mission_distance_counts(MISSION_FIRST_DISTANCE_MM);//计算电机要跑多少圈
    int32_t second_dist = mission_distance_counts(MISSION_SECOND_DISTANCE_MM);//第二段跑多少圈
    float first_yaw_offset;

    if (start_side != direction_left && start_side != direction_right) {
        return false;
    }
    if (MISSION_SPEED_RPM <= 0.0f ||
			MISSION_SPEED_RPM > MOTOR_AUTO_MAX_SPEED_RPM) {//速度不能是负数也不能大于最大速度
        return false;
    }

    if (!HWT101_GetData(&imu) ||//获得陀螺仪数据失败
        !imu.yaw_valid ||//角速度没有
        (uint32_t)(now - imu.yaw_update_ms) > IMU_YAW_TIMEOUT_MS) {//角度超过100ms就返回
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();//开启中断

    if (app_stage == APP_WAIT_START &&//等待按键开启阶段
				auto_imu_fault_latched == 0U &&//陀螺仪接收失败为零
        fabsf(current_speed1) < 10.0f &&//左轮实际速度接近0（车停稳了）
        fabsf(current_speed2) < 10.0f) {

				first_yaw_offset = (start_side == direction_right) ? 180.0f : 0.0f;//判断左右出发区开始是小车的朝向
        map_yaw_offset_deg = first_yaw_offset;//偏移角度
        global_x = (start_side == direction_right)
                       ? (float)MISSION_START_RIGHT_X_MM / 1000.0f
												 : 0.0f;//判断左右安全区开始是的坐标（只有左下安全区坐标为0）
        global_y = 0.0f;
				global_yaw = first_yaw_offset;//航向偏移角是开始是应该右转还是不动

				upper_control_enabled = 0U;//上位机控制使能为零
				upper_frame_received = 0U;//上位机接收指令标志
        watchdog_stopped = 0U;//看门狗停止标志

				memset(&values, 0, sizeof(values));//给上位机发来的数据全置零

        second_segment_dist = second_dist;//第二段距离
        second_segment_angle = (start_side == direction_right)
                                   ? -MISSION_LEFT_TURN_DEG
                                   : MISSION_LEFT_TURN_DEG;//第二段角度
        second_segment_speed_rpm = MISSION_SPEED_RPM;//第二段的速度

        prepare_segment(first_dist, 0.0f, MISSION_SPEED_RPM);//第一段开始前设置
        app_stage = APP_AUTO_FIRST;//自动跑第一段开始

        started = true;
    }

    if (primask == 0U) {
        __enable_irq();
    }

    return started;
}

/*
 * 放在main的while(1)中调用。
 * VLink只在接近/抓取阶段接管；返航和扫描由下位机执行。
 */
static void begin_return_home(void)//上位机遥控结束之后的导航
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if ((app_stage == APP_PICKUP_CONTROL || app_stage == APP_SCAN) &&
        auto_imu_fault_latched == 0U) {//如果现在是遥控跑或者在进行小车扫描并且陀螺仪没错时
					upper_control_enabled = 0U;//上位机使能关闭
					upper_frame_received = 0U;//上位机接收关闭
        memset(&values, 0, sizeof(values));//清零数据
        prepare_navigation_to(MISSION_ZONE_X_MM, MISSION_ZONE_Y_MM,
                              APP_RETURN_HOME);//开始导航跑
    }

    if (primask == 0U) {
        __enable_irq();
    }
}

void Control_Task(void)//主循环任务
{
    uint8_t packet[UART_CTRL_FRAME_LEN];
    uint8_t length;
    uint8_t i;
    uint32_t primask;

    /* 限制单次解析数量，避免主循环被异常串口流长期占用。 */
    for (i = 0U; i < 8U; ++i) {
        UpstreamCommand incoming;
        uint32_t now;

        length = Command_GetCommand(packet, sizeof(packet));//有效的数据长度
        if (length == 0U) {
            break;
        }

        if (!Process_Control_Packet(packet, length)) {//如果这一帧2数据不对就检测下一个
            continue;
        }

        incoming = Get_UpstreamCommand();
        debug_host_motor1_speed_rpm = incoming.motor1_speed;
        debug_host_motor2_speed_rpm = incoming.motor2_speed;
        debug_host_target_heading_deg = incoming.target_heading_deg;
        debug_host_heading_valid = incoming.heading_command_valid;
        debug_host_left_servo_angle = incoming.left_servo_angle;
        debug_host_right_servo_angle = incoming.right_servo_angle;
        debug_host_middle_servo_angle = incoming.middle_servo_angle;
        debug_host_left_servo_valid = incoming.left_servo_valid;
        debug_host_right_servo_valid = incoming.right_servo_valid;
        debug_host_middle_servo_valid = incoming.middle_servo_valid;
        debug_actual_left_servo_angle = Get_Servo_Angle(1);
        debug_actual_right_servo_angle = Get_Servo_Angle(2);
        debug_actual_middle_servo_angle = Get_Servo_Angle(3);

        /* 强制停车在等待、自动行驶、上位机控制阶段都有效。 */
        if ((incoming.flags & 0x01U) != 0U) {//检测flags低位是不是1
            primask = __get_PRIMASK();
            __disable_irq();

            emergency_stop();//串口急停，不进入APP_HALTED故障状态

            if (primask == 0U) {
                __enable_irq();
            }

            continue;
        }

        if (app_stage == APP_EMERGENCY_STOP) {
            clear_emergency_stop();
        }

        if (incoming.grab_complete != 0U) {//抓取完成
            begin_return_home();
            continue;
        }

        now = HAL_GetTick();

        primask = __get_PRIMASK();
        __disable_irq();

        if (app_stage == APP_UPPER_MOVE &&
            incoming.motor_speed_valid != 0U &&
            incoming.mode == UART_MODE_STOP) {
            stop_wheels();
            Motor_ResetAutoControl();
            auto_segment_done = 0U;
            auto_sequence_active = 0U;
            upper_control_enabled = 1U;
            upper_frame_received = 0U;
            memset(&values, 0, sizeof(values));
            app_stage = APP_UPPER_CONTROL;
        }

        if (app_stage == APP_SCAN &&
            auto_imu_fault_latched == 0U &&
            (incoming.move_valid != 0U ||
             incoming.heading_command_valid != 0U ||
             (incoming.motor_speed_valid != 0U &&
              (incoming.motor1_speed != 0 || incoming.motor2_speed != 0)))) {
								//扫描完成陀螺仪没故障航向 速度都有效电机速度不为零
            stop_wheels();//停止轮子
            Motor_ResetAutoControl();//初始化自动控制
            app_stage = APP_PICKUP_CONTROL;//开始遥控
						upper_control_enabled = 1U;//上位机控制使能
						upper_frame_received = 0U;//只是先清状态防止上一阶段的速度影响
        }
//在vlink或者旭日派时上位机控制使能并且陀螺仪没有故障
        if ((app_stage == APP_PICKUP_CONTROL ||
             app_stage == APP_UPPER_CONTROL) &&
            upper_control_enabled != 0U &&
            auto_imu_fault_latched == 0U) {
							//上位机接收关闭或者超时了
            if (upper_frame_received == 0U ||
                (uint32_t)(now - last_cmd_tick) >= UPSTREAM_TIMEOUT_MS) {
                values.motor1_speed = 0;//停止
                values.motor2_speed = 0;
                values.mode = UART_MODE_STOP;
                values.velocity_valid = 0U;
                stop_wheels();
            }

            if (incoming.motor_speed_valid != 0U) {//轮子速度有效
								auto_arrival_brake_active = 0U;//不刹车
                values.motor1_speed = incoming.motor1_speed;//给速度
                values.motor2_speed = incoming.motor2_speed;
                values.mode = incoming.mode;//模式转换
                values.direct_speed_command = 1U;//直接控制速度
                values.heading_command_valid = incoming.heading_command_valid;//保存航向控制信息
                values.target_heading_deg = incoming.target_heading_deg;//保存目标航向角度
            }

            if (incoming.velocity_valid != 0U) {
                values.velocity_valid = 1U;
                values.velocity_mm_s  = incoming.velocity_mm_s;
                values.yaw_rate_dps10 = incoming.yaw_rate_dps10;
            } else if (incoming.motor_speed_valid != 0U) {
                values.velocity_valid = 0U;   /* back to the speed/heading mode */
            }

            values.seq = incoming.seq;

            /*
             * 左右机构独立；只执行本帧明确指定的那一路。
             * 本段沿用当前直接设角度接口，未增加舵机斜坡。
             */
            if (incoming.left_servo_valid != 0U) {
                Set_Servo_Angle(1, incoming.left_servo_angle);
            }

            if (incoming.right_servo_valid != 0U) {
                Set_Servo_Angle(2, incoming.right_servo_angle);
            }

            if (incoming.middle_servo_valid != 0U) {
                Set_Servo_Angle(3, incoming.middle_servo_angle);
            }

            debug_actual_left_servo_angle = Get_Servo_Angle(1);
            debug_actual_right_servo_angle = Get_Servo_Angle(2);
            debug_actual_middle_servo_angle = Get_Servo_Angle(3);

            watchdog_stopped = 0U;

            if (incoming.move_valid != 0U) {
                prepare_segment(
                    mission_distance_counts(incoming.move_distance_mm),
                    incoming.move_angle_deg,
                    (float)incoming.move_speed_rpm);
                memset(&values, 0, sizeof(values));
                upper_frame_received = 0U;
                app_stage = APP_UPPER_MOVE;
            } else {
                last_cmd_tick = now;
                upper_frame_received = 1U;
            }
        } else if (app_stage == APP_SCAN) {
            if (incoming.left_servo_valid != 0U) {
                Set_Servo_Angle(1, incoming.left_servo_angle);
            }
            if (incoming.right_servo_valid != 0U) {
                Set_Servo_Angle(2, incoming.right_servo_angle);
            }
            if (incoming.middle_servo_valid != 0U) {
                Set_Servo_Angle(3, incoming.middle_servo_angle);
            }
        }

        if (primask == 0U) {
            __enable_irq();
        }
    }

    /*
     * 只使用“正常到达”标志推进流程。
     * 不再使用 car_mode == MODE_STOP 判断本段完成。
     */
#if (MISSION_VISION_STUB != 0)
    if (app_stage == APP_SCAN &&
        (uint32_t)(HAL_GetTick() - scan_stub_tick) >= MISSION_STUB_GRAB_MS) {
        begin_return_home();
    }
#endif

    primask = __get_PRIMASK();
    __disable_irq();

    if (auto_segment_done != 0U &&
        auto_imu_fault_latched == 0U) {//自动段未完成并且陀螺仪无故障

        if (app_stage == APP_AUTO_FIRST) {//如果现在是第一段就开启第二段设置成第二段
            prepare_segment(second_segment_dist, second_segment_angle,
                            second_segment_speed_rpm);
            app_stage = APP_AUTO_SECOND;

        } else if (app_stage == APP_AUTO_SECOND) {
            stop_wheels();
            Motor_ResetAutoControl();//初始化自动跑数据

            auto_segment_done = 0U;//自动跑没跑完
            auto_sequence_active = 0U;//自动跑标志
						upper_control_enabled = 1U;//上位机控制使能
						upper_frame_received = 0U;//上位机接收关闭

            memset(&values, 0, sizeof(values));//清零数据

            app_stage = APP_PICKUP_CONTROL;//遥控

        } else if (app_stage == APP_UPPER_MOVE) {
            stop_wheels();
            Motor_ResetAutoControl();
            auto_segment_done = 0U;
            auto_sequence_active = 0U;
            upper_control_enabled = 1U;
            upper_frame_received = 0U;
            memset(&values, 0, sizeof(values));
            last_cmd_tick = HAL_GetTick();
            app_stage = APP_UPPER_CONTROL;

        } else if (app_stage == APP_RETURN_HOME) {//遥控跑完
            stop_wheels();
            Motor_ResetAutoControl();
            auto_segment_done = 0U;//自动跑开始
            auto_sequence_active = 0U;//自动跑开始
						upper_control_enabled = 0U;//上位机控制使能关闭
						upper_frame_received = 0U;//上位机接收关闭
						(void)Set_Servo_Angle(1, MISSION_DROP_SERVO_DEG);//让舵机都向下
						(void)Set_Servo_Angle(2, MISSION_DROP_SERVO_DEG);
						(void)Set_Servo_Angle(3, MISSION_DROP_SERVO_DEG);
            mission_drop_deadline = HAL_GetTick() + MISSION_SERVO_SETTLE_MS;
						app_stage = APP_DROP_WAIT;//舵机放置

        } else if (app_stage == APP_ZONE_BACKUP) {//开始转弯180度
            prepare_segment(0, 180.0f, MISSION_SPEED_RPM);//下一段的设置
            app_stage = APP_ZONE_TURN;

        } else if (app_stage == APP_ZONE_TURN) {
            prepare_navigation_to(MISSION_SCAN_X_MM, MISSION_SCAN_Y_MM,
                                  APP_SCAN_APPROACH);//到扫描点

        } else if (app_stage == APP_SCAN_APPROACH) {
            stop_wheels();
            Motor_ResetAutoControl();
            auto_segment_done = 0U;
            auto_sequence_active = 0U;
            upper_control_enabled = 0U;
            upper_frame_received = 0U;
            memset(&values, 0, sizeof(values));
#if (MISSION_VISION_STUB != 0)
            scan_stub_tick = HAL_GetTick();
#endif
            app_stage = APP_SCAN;
        }
    }

    if (app_stage == APP_DROP_WAIT &&//放置后退模式
        (int32_t)(HAL_GetTick() - mission_drop_deadline) >= 0 &&
        auto_imu_fault_latched == 0U) {
        int32_t backup_counts = mission_distance_counts(MISSION_ZONE_BACKUP_MM);
        prepare_segment(-backup_counts, 0.0f, MISSION_SPEED_RPM);
        app_stage = APP_ZONE_BACKUP;
    }

    if (primask == 0U) {
        __enable_irq();
    }

    {
        uint32_t now_recover = HAL_GetTick();
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        if (app_stage == APP_HALTED &&
            fault_recovery_pending != 0U) {
            uint32_t elapsed = (uint32_t)(now_recover - fault_recovery_tick);
            bool can_recover = false;

            if (fault_recovery_code == FAULT_MOTOR_STALL) {
                can_recover = (elapsed >= MOTOR_STALL_RECOVERY_DELAY_MS);
            } else if (fault_recovery_code == FAULT_IMU) {
                HWT101_Data imu_recover;
                can_recover =
                    (elapsed >= FAULT_IMU_RECOVERY_DELAY_MS) &&
                    HWT101_GetData(&imu_recover) &&
                    imu_recover.yaw_valid &&
                    (uint32_t)(now_recover - imu_recover.yaw_update_ms) <=
                        IMU_YAW_TIMEOUT_MS;
            } else if (fault_recovery_code == FAULT_SPEED) {
                can_recover =
                    (elapsed >= FAULT_SPEED_RECOVERY_DELAY_MS) &&
                    isfinite(current_speed1) && isfinite(current_speed2) &&
                    fabsf(current_speed1) < 300.0f &&
                    fabsf(current_speed2) < 300.0f;
            }

            if (can_recover && fault_recovery_count < FAULT_MAX_AUTO_RECOVERIES) {
                fault_recovery_count++;
                fault_recovery_pending = 0U;
                Motor_ClearFault();
                Motor_ResetAutoControl();
                Motor_ResetVelocity();
                Motor_Brake();
                target_speed_1 = 0;
                target_speed_2 = 0;
                car_mode = MODE_STOP;
                memset(&values, 0, sizeof(values));
                auto_sequence_active = 0U;
                auto_segment_done = 0U;
                auto_arrival_brake_active = 0U;
                upper_control_enabled = 0U;
                upper_frame_received = 0U;
                watchdog_stopped = 0U;
                auto_imu_fault_latched = 0U;
                last_cmd_tick = now_recover;
                app_stage = APP_HANDOFF;
            } else if (FAULT_AUTO_RESET_MS != 0U &&
                       elapsed >= FAULT_AUTO_RESET_MS) {
                /* Persistent / repeated fault: reboot and wait for the upper
                 * computer again.  Set FAULT_AUTO_RESET_MS to 0 to disable. */
                NVIC_SystemReset();
            }
        }
        if (pm == 0U) {
            __enable_irq();
        }
    }

    /*
     * 先丢弃自动阶段积累的串口数据，再启用上位机控制。
     * 清空失败时保持停车，下次主循环重试。
     */
    if (app_stage == APP_HANDOFF) {//清空旧指令停车
        if (UART_DiscardPendingRx() == HAL_OK) {
            primask = __get_PRIMASK();
            __disable_irq();

            if (app_stage == APP_HANDOFF &&
                auto_imu_fault_latched == 0U) {

                memset(&values, 0, sizeof(values));
                Motor_ResetVelocity();

                upper_frame_received = 0U;
                watchdog_stopped = 0U;
                last_cmd_tick = HAL_GetTick();

                upper_control_enabled = 1U;
                app_stage = APP_UPPER_CONTROL;
            }

            if (primask == 0U) {
                __enable_irq();
            }
        }
    }
}

static void Control_ISR_Body(TIM_HandleTypeDef *htim)//中断每个周期只执行一个任务执行完就return
{
    HWT101_Data imu;
    uint32_t now;
    bool yaw_valid;
    float v_center;
    float delta_dist;
    float yaw_rad;

    if (htim != &htim9) {
        return;
    }

    Motor_UpdateFeedback();

    current_speed1 = Motor_GetSpeedRPM(MOTOR_ID_1);
    current_speed2 = Motor_GetSpeedRPM(MOTOR_ID_2);

    now = HAL_GetTick();

    yaw_valid = HWT101_GetData(&imu) &&//航向角 角速度 接收时间有效
                imu.yaw_valid &&
                (uint32_t)(now - imu.yaw_update_ms) <= IMU_YAW_TIMEOUT_MS;

    if (yaw_valid) {
        global_yaw = wrap_mission_angle(imu.yaw_deg + map_yaw_offset_deg);//目标角度
    }

    v_center = (current_speed1 + current_speed2) * 0.5f *
               3.1415926f * WHEEL_DIAMETER / 60.0f;//线速度

    delta_dist = v_center * MOTOR_CONTROL_PERIOD_SECONDS;//每周期跑的目标距离
    yaw_rad = -global_yaw * 3.1415926f / 180.0f;//全局航向角从“度”转成“弧度”并取反

    global_x += delta_dist * cosf(yaw_rad);
    global_y += delta_dist * sinf(yaw_rad);

    if (app_stage == APP_EMERGENCY_STOP) {
        Motor_CoastStop(current_speed1, current_speed2);   /* ramp to 20 RPM, then brake */
        return;
    }

    if (app_stage == APP_HALTED) {
        Motor_Brake();              /* fault latch: keep the wheels shorted */
        return;
    }

    if (motor_stop_mode()) {//飞车保护
        latch_stop(FAULT_SPEED);
        return;
    }

    if (Motor_HasFault() != 0U) {          /* 堵转保护 */
        latch_stop(FAULT_MOTOR_STALL);
        return;
    }

    if (is_auto_drive_stage(app_stage)) {//上位机给距离角度速度来控制

        if (!yaw_valid) {
            if (imu_invalid_cycles < 20U) imu_invalid_cycles++;//200ms陀螺仪没数据停止
            if (imu_invalid_cycles >= 20U) {   /* 200 ms without yaw = real fault */
                latch_stop(FAULT_IMU);
            }
            stop_wheels();
            return;
        }
        imu_invalid_cycles = 0U;

        /* 已到达，等待主循环切换下一段，禁止再次执行旧目标。 */
        if (auto_segment_done != 0U) {
            stop_wheels();
            return;
        }

        if (Auto_Drive_Task(my_target_dist, my_target_angle,
                            current_segment_speed_rpm)) {//上位机给距离角度速度跑完成置标志位
            auto_arrival_brake_active = 1U;
            stop_wheels();
            auto_segment_done = 1U;
        } else {//否则继续跑
            car_mode = MODE_AUTO;

            motor_speed_control1(target_speed_1, current_speed1);
            motor_speed_control2(target_speed_2, current_speed2);
        }

        return;
    }

    if (app_stage == APP_SCAN) {//旋转扫描
        if (!yaw_valid) {
            if (imu_invalid_cycles < 20U) imu_invalid_cycles++;
            if (imu_invalid_cycles >= 20U) {//陀螺仪超时停止
                latch_stop(FAULT_IMU);
            }
            stop_wheels();
            return;
        }
        imu_invalid_cycles = 0U;
        target_speed_1 = -MISSION_SCAN_SPEED_RPM;
        target_speed_2 = MISSION_SCAN_SPEED_RPM;
        car_mode = MODE_AUTO;
        motor_speed_control1(target_speed_1, current_speed1);
        motor_speed_control2(target_speed_2, current_speed2);
        return;
    }

    if ((app_stage != APP_PICKUP_CONTROL &&
         app_stage != APP_UPPER_CONTROL) ||
        upper_control_enabled == 0U ||
        upper_frame_received == 0U) {//如果上位机没控制
        stop_wheels();
        return;
    }

    /* 500ms看门狗只作用于上位机接管阶段。 */
    if ((uint32_t)(now - last_cmd_tick) >= UPSTREAM_TIMEOUT_MS) {//上位机超时
        values.motor1_speed = 0;
        values.motor2_speed = 0;
        values.mode = UART_MODE_STOP;
        values.velocity_valid = 0U;

        upper_frame_received = 0U;
        watchdog_stopped = 1U;

        auto_arrival_brake_active = 0U; // 可选：确保这里按普通停车处理，不误触自动到点硬刹

        stop_wheels();
        return;
    }

    if (values.velocity_valid != 0U) {        /*遥控弧线 */
        car_mode = MODE_REMOTE;
        Motor_VelocityDrive((float)values.velocity_mm_s,
                            (float)values.yaw_rate_dps10 * 0.1f,
                            current_speed1, current_speed2,
                            yaw_valid ? imu.gyro_dps[2] : 0.0f,
                            yaw_valid);
        return;
    }

    if (values.motor1_speed == 0 && values.motor2_speed == 0 &&
        values.heading_command_valid == 0U) {
        stop_wheels();
        return;
    }

    car_mode = MODE_REMOTE;

    if (values.heading_command_valid != 0U && !yaw_valid) {//航向无效
        values.motor1_speed = 0;
        values.motor2_speed = 0;
        values.mode = UART_MODE_STOP;
        values.heading_command_valid = 0U;
        upper_frame_received = 0U;
        stop_wheels();
        return;
    }

    if (values.heading_command_valid != 0U) {
        target_speed_1 = values.motor1_speed;
        target_speed_2 = values.motor2_speed;
        Motor_RemoteHeadingDrive(values.motor1_speed,
                                 values.target_heading_deg,
                                 current_speed1, current_speed2,
                                 global_yaw, imu.gyro_dps[2], yaw_valid);
        return;
    }

    /*
     * 旧版左右轮 RPM 指令仍兼容：接近直行时由陀螺仪保持当前航向。
     */
    target_speed_1 = values.motor1_speed;
    target_speed_2 = values.motor2_speed;
    Motor_RemoteDrive(target_speed_1, target_speed_2,
                      current_speed1, current_speed2,
                      global_yaw,
                      yaw_valid ? imu.gyro_dps[2] : 0.0f,
                      yaw_valid);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    uint32_t t0;
    uint32_t dt;

    if (htim != &htim9) {
        return;
    }

    t0 = DWT->CYCCNT;
    Control_ISR_Body(htim);
    dt = DWT->CYCCNT - t0;

    debug_isr_cycles_last = dt;
    if (dt > debug_isr_cycles_max) {
        debug_isr_cycles_max = dt;
    }
}
/* 只能从主循环调用，避免串口发送阻塞控制中断。 */
void Control_SendTelemetry(void)//遥测数据发送
{
    uint32_t primask;
    uint32_t tick;
    float x;
    float y;
    float yaw;
    float left;
    float right;
    uint8_t mode;
    uint8_t status = 0U;

    primask = __get_PRIMASK();
    __disable_irq();

    tick = HAL_GetTick();
    x = global_x;
    y = global_y;
    yaw = global_yaw * TELEMETRY_YAW_SIGN;
    left = current_speed1;
    right = current_speed2;
    mode = (uint8_t)car_mode;

    if (car_mode != MODE_STOP ||
        fabsf(left) > 1.0f ||
        fabsf(right) > 1.0f) {
        status |= 0x01U;
    }

    if (watchdog_stopped != 0U) {
        status |= 0x04U;
    }
    if (app_stage == APP_PICKUP_CONTROL ||
        app_stage == APP_UPPER_CONTROL ||
        app_stage == APP_SCAN) {
        status |= 0x08U;      /* upper computer may drive the servos */
    }
    if (app_stage == APP_RETURN_HOME ||
        app_stage == APP_DROP_WAIT ||
        app_stage == APP_ZONE_BACKUP ||
        app_stage == APP_ZONE_TURN ||
        app_stage == APP_SCAN_APPROACH ||
        app_stage == APP_UPPER_MOVE) {
        status |= 0x10U;
    }
    if (app_stage == APP_DROP_WAIT) {
        status |= 0x20U;
    }
    if (app_stage == APP_HALTED) {
        status |= 0x40U;
    }
    if (app_stage == APP_SCAN) {
        status |= 0x80U;
    }

    if (primask == 0U) {
        __enable_irq();
    }

    (void)UART_SendTelemetry(
        tick, x, y, yaw, left, right, mode, status);
}

bool motor_stop_mode(void)//飞车保护
{
    return !isfinite(current_speed1) ||
           !isfinite(current_speed2) ||
           fabsf(current_speed1) > 400.0f ||
           fabsf(current_speed2) > 400.0f;
}

bool angle_stop_mode(float target_angle,//角度判定
                     float current_angle,
                     float tolerance)
{
    float error = target_angle - current_angle;

    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;

    return fabsf(error) <= tolerance;
}

void oled_show(void)
{
    char line[24];

    OLED_NewFrame();

    snprintf(line, sizeof(line), "M1:%.1f", (double)current_speed1);
    OLED_PrintASCIIString(0, 0, line, &afont8x6, OLED_COLOR_NORMAL);

    snprintf(line, sizeof(line), "M2:%.1f", (double)current_speed2);
    OLED_PrintASCIIString(0, 16, line, &afont8x6, OLED_COLOR_NORMAL);

    snprintf(line, sizeof(line), "ST:%u", (unsigned int)app_stage);
    OLED_PrintASCIIString(0, 32, line, &afont8x6, OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}

void uart_show(void)
{
}

