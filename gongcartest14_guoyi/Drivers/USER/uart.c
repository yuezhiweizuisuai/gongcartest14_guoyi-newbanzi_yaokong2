#include "uart.h"
#include "motor.h"
#include "callback.h"
#include "servo.h"
#include <math.h>
#include <string.h>

extern DMA_HandleTypeDef hdma_usart1_rx;

#define RX_DMA_SIZE 64U//dma缓冲区
#define RX_RING_SIZE 256U//环形缓冲区
static uint8_t rx_dma[RX_DMA_SIZE];//dma缓冲区
static uint8_t rx_ring[RX_RING_SIZE];//环形缓冲区
static volatile uint16_t rx_read;//环形缓冲区读指针
static volatile uint16_t rx_write;//环形缓冲区写指针
static UpstreamCommand upstream_command;//上位机指令
static uint8_t have_seq;//上位机指令序列号
static uint8_t last_seq;//上位机指令序列号
#define LEFT_FRAME_UP_DEG       30//左框架上角度
#define LEFT_FRAME_DOWN_DEG     90//左框架下角度
#define RIGHT_FRAME_UP_DEG      30//右框架上角度
#define RIGHT_FRAME_DOWN_DEG    90//右框架下角度

static uint16_t crc16_modbus(const uint8_t *p, uint16_t n)//crc校验
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    for (i = 0U; i < n; ++i) {
        uint8_t b;
        crc ^= p[i];
        for (b = 0U; b < 8U; ++b)
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xA001U)
                              : (uint16_t)(crc >> 1);
    }
    return crc;
}

static int limit_rpm(int rpm)//限幅
{
    if (rpm > 300) return 300;
    if (rpm < -300) return -300;
    return rpm;
}

static int angle_x10_to_deg(int16_t angle_x10)//上位机发的角度是*10的
{
    if (angle_x10 < 0) return 0;
    return angle_x10 / 10;
}

static bool signed_angle_x10_to_deg(int16_t angle_x10, float *angle_deg)//
{
    if (angle_deg == NULL || angle_x10 < -1800 || angle_x10 > 1800) {
        return false;
    }

    *angle_deg = (float)angle_x10 / 10.0f;
    return true;
}

static uint16_t ring_count(void)//剩的没写的有效的字节
{
    return (uint16_t)((rx_write + RX_RING_SIZE - rx_read) % RX_RING_SIZE);
}

static uint8_t ring_at(uint16_t off)//off个之后的读取的环形缓冲区
{
    return rx_ring[(uint16_t)((rx_read + off) % RX_RING_SIZE)];
}

static void ring_drop(uint16_t n)//n个后的读取字节
{
    rx_read = (uint16_t)((rx_read + n) % RX_RING_SIZE);
}

static uint16_t be_u16(const uint8_t *p)//拼凑帧头
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static int16_t be_i16(const uint8_t *p)//强转成有符号int
{
    return (int16_t)be_u16(p);
}

static void put_be16(uint8_t *p, uint16_t v)//把传进去的数据拆成高八位低八位
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static void put_be32(uint8_t *p, uint32_t v)//把传进去的数据拆成特八位高八位中八位低八位
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

static int16_t clamp_i16(int32_t v)//限幅因为int型
{
    if (v > 32767L) return 32767;
    if (v < -32768L) return -32768;
    return (int16_t)v;
}

void UART_Init(void)
{
    rx_read = 0U;
    rx_write = 0U;
    have_seq = 0U;
    memset(&upstream_command, 0, sizeof(upstream_command));
    if (HAL_UARTEx_ReceiveToIdle_DMA(&UART_HANDLE_ALIAS, rx_dma,
                                     sizeof(rx_dma)) != HAL_OK) {
        HAL_UART_AbortReceive(&UART_HANDLE_ALIAS);
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&UART_HANDLE_ALIAS, rx_dma,
                                           sizeof(rx_dma));
    }
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)//??dma??????????λ?????
{
    uint16_t i;
	if (huart != &UART_HANDLE_ALIAS) return;//判断是不是串口1
	if (size > sizeof(rx_dma)) size = sizeof(rx_dma);//最多只有dma的长度                                                     
    for (i = 0U; i < size; ++i) {//遍历所有数据
        uint16_t next = (uint16_t)((rx_write + 1U) % RX_RING_SIZE);//下一个要写的位置
			if (next == rx_read) break;//写指针赶上读指针了缓冲区满
        rx_ring[rx_write] = rx_dma[i];//把数据都存在dma里
        rx_write = next;//下一个
    }
    HAL_UART_AbortReceive(&UART_HANDLE_ALIAS);//
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&UART_HANDLE_ALIAS, rx_dma,
                                       sizeof(rx_dma));//????? DMA ????????????????ж?
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);//?????ж?
}

uint8_t Command_GetCommand(uint8_t *command, uint16_t capacity)//找有效的数据和长度
{
    uint16_t count, total, i;
    uint8_t frame[UART_CTRL_FRAME_LEN]; // 

    if (command == NULL || capacity < UART_CTRL_FRAME_LEN) return 0U; 

    // 2. ???????????? >= 2 ?????????????????????2???????????????
    while ((count = ring_count()) >= 2U) {//有效字节大于2
        
        if (ring_at(0U) != UART_FRAME_HEAD1 || ring_at(1U) != UART_FRAME_HEAD2) {
            ring_drop(1U); //读下一个字节
            continue;
        }
        
        if (count < 4U) return 0U;//之后后面的字节数小于4就返回
        
        if (ring_at(2U) != UART_CTRL_PAYLOAD_LEN || ring_at(3U) != UART_TYPE_CONTROL) {
            ring_drop(1U); 
            continue;
        }
        
        total = UART_CTRL_FRAME_LEN;
        if (count < total) return 0U;//小于控制帧长度就返回
        
        for (i = 0U; i < total; ++i) frame[i] = ring_at(i);//把读取的环形缓冲区的数组传进去
        
        if (frame[total - 2U] != UART_FRAME_TAIL1 ||
            frame[total - 1U] != UART_FRAME_TAIL2 ||
            crc16_modbus(&frame[2], 2U + UART_CTRL_PAYLOAD_LEN) !=
                (uint16_t)(frame[total - 4U] | ((uint16_t)frame[total - 3U] << 8))) {
           //帧尾不对或者校验和不对 
            ring_drop(1U); //就读取下一个
            continue;
        }
        
        memcpy(command, frame, total);//复制
        
        ring_drop(total);
        return (uint8_t)total; //有效的数据长度
    }
    
    return 0U; 
}

static int seq_is_new(uint8_t seq)//数据是不是之前的数据
{
    uint8_t delta;
    if (!have_seq) return 1;
    delta = (uint8_t)(seq - last_seq);
		return delta != 0U && delta < 128U;//????????????????
}

static void apply_motion(UpstreamCommand *c,//???Э????ж????????????????????????????????
                         uint8_t act,
                         int16_t a,
                         int16_t b)
{
    int left;
    int right;
    int v = (int)a;

    if (v < 0) v = -v;

    switch (act) {
    case UART_ACT_STOP:
        left = 0;
        right = 0;
        break;

    case UART_ACT_FORWARD:
    case UART_ACT_CLIMB_PUSH:
        left = v;
        right = v;
        break;

    case UART_ACT_BACKWARD:
        left = -v;
        right = -v;
        break;

    case UART_ACT_SPIN_LEFT:
        left = -v;
        right = v;
        break;

    case UART_ACT_SPIN_RIGHT:
        left = v;
        right = -v;
        break;

    case UART_ACT_RAW_DIFF:
        left = a;
        right = b;
        break;

    case UART_ACT_FWD_LEFT:
    case UART_ACT_FWD_RIGHT:
        /*
         * ??????Э???????????????????4/5??????????С?
         * ?????????????? RAW_DIFF????????????????????
         */
        left = v;
        right = v;
        break;

    default:
        /* NOP???????????δ?????????????е???????? */
        return;
    }

    c->heading_command_valid = 0U;
    c->motor_speed_valid = 1U;
    c->direct_speed_command = 1U;
    c->motor1_speed = limit_rpm(left);
    c->motor2_speed = limit_rpm(right);

    c->mode = (c->motor1_speed == 0 && c->motor2_speed == 0)
                  ? UART_MODE_STOP
                  : UART_MODE_REMOTE;
}

bool Process_Control_Packet(const uint8_t *data, uint16_t length)//把数据解析出来变成动作
{
    UpstreamCommand c;
    uint8_t i;
    uint16_t received_crc;

    if (data == NULL || length != UART_CTRL_FRAME_LEN) {//有效数据
        return false;
    }

    if (data[0] != UART_FRAME_HEAD1 ||
        data[1] != UART_FRAME_HEAD2 ||
        data[2] != UART_CTRL_PAYLOAD_LEN ||
        data[3] != UART_TYPE_CONTROL ||
        data[28] != UART_FRAME_TAIL1 ||
        data[29] != UART_FRAME_TAIL2) {//固定的几个数据
        return false;
    }

    received_crc = (uint16_t)(
        data[26] | ((uint16_t)data[27] << 8));//crc拼接

    if (crc16_modbus(&data[2], 24U) != received_crc) {//crc校验判断
        return false;
    }

    if (data[6] > UART_ACTION_SLOTS ||//动作是否大于规定动作数
				(data[6] == 0U && (data[5] & 0x01U) == 0U)) {//动作是否为零或者现在是停止状态
        return false;
    }

    if (!seq_is_new(data[4])) {//判断这个数据是不是之前的
        return false;
    }

    memset(&c, 0, sizeof(c));//把串口数据清零

    c.seq = data[4];
    c.flags = data[5];
    c.n = data[6];

    for (i = 0U; i < c.n; ++i) {
        const uint8_t *s = &data[8U + i * 6U];//数据从第八个开始才是用到的
        UartAction *slot = &c.slots[i];

        slot->act = s[0];
        slot->flags = s[1];
        slot->a = be_i16(&s[2]);
        slot->b = be_i16(&s[4]);

        switch (slot->act) {
        case UART_ACT_NOP:
            break;

        case UART_ACT_BOTH_UP://只设置
            c.left_servo_valid = 1U;
            c.right_servo_valid = 1U;
            c.left_servo_angle = LEFT_FRAME_UP_DEG;
            c.right_servo_angle = RIGHT_FRAME_UP_DEG;
            break;

        case UART_ACT_BOTH_DOWN:
            c.left_servo_valid = 1U;
            c.right_servo_valid = 1U;
            c.left_servo_angle = LEFT_FRAME_DOWN_DEG;
            c.right_servo_angle = RIGHT_FRAME_DOWN_DEG;
            break;

        case UART_ACT_LEFT_UP:
            c.left_servo_valid = 1U;
            c.left_servo_angle = LEFT_FRAME_UP_DEG;
            break;

        case UART_ACT_LEFT_DOWN:
            c.left_servo_valid = 1U;
            c.left_servo_angle = LEFT_FRAME_DOWN_DEG;
            break;

        case UART_ACT_RIGHT_UP:
            c.right_servo_valid = 1U;
            c.right_servo_angle = RIGHT_FRAME_UP_DEG;
            break;

        case UART_ACT_RIGHT_DOWN:
            c.right_servo_valid = 1U;
            c.right_servo_angle = RIGHT_FRAME_DOWN_DEG;
            break;

        case UART_ACT_LEFT_ANGLE:
            c.left_servo_valid = 1U;
            c.left_servo_angle = angle_x10_to_deg(slot->a);
            break;

        case UART_ACT_RIGHT_ANGLE:
            c.right_servo_valid = 1U;
            c.right_servo_angle = angle_x10_to_deg(slot->a);
            break;

        case UART_ACT_MIDDLE_ANGLE:
            c.middle_servo_valid = 1U;
            c.middle_servo_angle = angle_x10_to_deg(slot->a);
            break;

        case UART_ACT_SPEED_HEADING:
            if (!signed_angle_x10_to_deg(slot->b, &c.target_heading_deg)) {
                return false;
            }
            c.heading_command_valid = 1U;
            c.motor_speed_valid = 1U;
            c.direct_speed_command = 1U;
            c.motor1_speed = limit_rpm(slot->a);
            c.motor2_speed = c.motor1_speed;
            c.mode = UART_MODE_REMOTE;
            break;

        case UART_ACT_MOVE_MM_DEG:
            if (c.move_valid != 0U ||
                slot->flags > MOTOR_AUTO_MAX_SPEED_RPM) {
                return false;
            }
            c.move_valid = 1U;
            c.move_distance_mm = slot->a;
            /* b in 0.1 deg units; int16 gives +/-3276.7 deg per command. */
            c.move_angle_deg = (float)slot->b * 0.1f;
            c.move_speed_rpm = (slot->flags == 0U)
                                   ? UART_MOVE_DEFAULT_SPEED_RPM
                                   : slot->flags;
            break;

        case UART_ACT_GRAB_COMPLETE:
            c.grab_complete = 1U;
            break;

        case UART_ACT_CLIMB_PUSH:
            apply_motion(&c, slot->act, slot->a, slot->b);
            c.left_servo_valid = 1U;
            c.right_servo_valid = 1U;
            c.left_servo_angle = LEFT_FRAME_UP_DEG;
            c.right_servo_angle = RIGHT_FRAME_UP_DEG;
            break;

        case UART_ACT_VELOCITY:
            c.velocity_valid = 1U;
            c.velocity_mm_s = slot->a;
            c.yaw_rate_dps10 = slot->b;
            break;

        default:
            apply_motion(&c, slot->act, slot->a, slot->b);
            break;
        }
    }

    if (c.move_valid != 0U &&
        (c.motor_speed_valid != 0U || c.velocity_valid != 0U)) {
        return false;
    }

    if ((c.flags & 0x01U) != 0U) {
        c.mode = UART_MODE_STOP;
        c.motor_speed_valid = 1U;
        c.direct_speed_command = 1U;
        c.motor1_speed = 0;
        c.motor2_speed = 0;
        c.left_servo_valid = 0U;
        c.right_servo_valid = 0U;
        c.middle_servo_valid = 0U;
        c.heading_command_valid = 0U;
        c.move_valid = 0U;
    }

    last_seq = c.seq;
    have_seq = 1U;
    upstream_command = c;

    return true;
}

UpstreamCommand Get_UpstreamCommand(void) { return upstream_command; }
uint8_t UART_GetLastAcceptedSeq(void) { return last_seq; }

static HAL_StatusTypeDef send_frame(uint8_t type, const uint8_t *payload, uint8_t len)//????????
{
    uint8_t f[UART_TELE_FRAME_LEN];
    uint16_t crc;
    uint16_t total = (uint16_t)len + 8U;//???βУ??????8??
    if (len > UART_TELE_PAYLOAD_LEN) return HAL_ERROR;//????????
    f[0] = UART_FRAME_HEAD1; f[1] = UART_FRAME_HEAD2; f[2] = len; f[3] = type;
    memcpy(&f[4], payload, len);//????????????????????
    crc = crc16_modbus(&f[2], (uint16_t)len + 2U);//????У???
    f[4U + len] = (uint8_t)crc; f[5U + len] = (uint8_t)(crc >> 8);
    f[6U + len] = UART_FRAME_TAIL1; f[7U + len] = UART_FRAME_TAIL2;
    return HAL_UART_Transmit(&UART_HANDLE_ALIAS, f, total, 20U);//????
}

HAL_StatusTypeDef UART_SendTelemetry(uint32_t tick_ms, float x_m, float y_m,
                                     float yaw_deg, float left_rpm,
                                     float right_rpm, uint8_t mode, uint8_t status)
{
    uint8_t p[UART_TELE_PAYLOAD_LEN];
    int32_t x = (int32_t)lroundf(x_m * 1000.0f), y = (int32_t)lroundf(y_m * 1000.0f);//?????λ???????
    int16_t yaw = clamp_i16((int32_t)lroundf(yaw_deg * 10.0f));//?????????λ????????
    int16_t l = clamp_i16((int32_t)lroundf(left_rpm * 10.0f));//???
    int16_t r = clamp_i16((int32_t)lroundf(right_rpm * 10.0f));//???
    put_be32(&p[0], tick_ms); put_be32(&p[4], (uint32_t)x); put_be32(&p[8], (uint32_t)y);//???????????
    put_be16(&p[12], (uint16_t)yaw); put_be16(&p[14], (uint16_t)l); put_be16(&p[16], (uint16_t)r);
    p[18] = mode; p[19] = status;
    return send_frame(UART_TYPE_TELEMETRY, p, UART_TELE_PAYLOAD_LEN);//??????
}

HAL_StatusTypeDef UART_SendEvent(uint8_t ack_seq, uint8_t event, uint8_t code, int16_t value)
{
    uint8_t p[UART_EVENT_PAYLOAD_LEN];
    p[0] = ack_seq; p[1] = event; p[2] = code; put_be16(&p[3], (uint16_t)value);
    return send_frame(UART_TYPE_EVENT, p, UART_EVENT_PAYLOAD_LEN);
}

/* Legacy functions intentionally do nothing on the new binary link. */
HAL_StatusTypeDef UART_SendStartMode(int direction, int safe) { (void)direction; (void)safe; return HAL_OK; }
HAL_StatusTypeDef UART_SendGyroData(const HWT101_Data *data) { (void)data; return HAL_OK; }

uint8_t Process_Tuning_Packet(const uint8_t *data, uint16_t length)
{
    (void)data; (void)length;
    return 0U;
}

HAL_StatusTypeDef UART_DiscardPendingRx(void)//
{
    HAL_StatusTypeDef result;
    uint32_t primask;

    result = HAL_UART_AbortReceive(&UART_HANDLE_ALIAS);//停止当前 UART 接收操作
    if (result != HAL_OK) {
        return result;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    rx_read = 0U;
    rx_write = 0U;
    memset(&upstream_command, 0, sizeof(upstream_command));
    __HAL_UART_CLEAR_OREFLAG(&UART_HANDLE_ALIAS);//??

    if (primask == 0U) {
        __enable_irq();
    }

    result = HAL_UARTEx_ReceiveToIdle_DMA(
        &UART_HANDLE_ALIAS, rx_dma, sizeof(rx_dma));

    if (result == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
    }

    return result;
}

/* ---- USART1 link self-healing ---------------------------------------- */
void UART1_RxErrorRecover(void)
{
    (void)HAL_UART_AbortReceive(&UART_HANDLE_ALIAS);
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&UART_HANDLE_ALIAS, rx_dma, sizeof(rx_dma));
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
}

void UART_HealthCheck(void)
{
    if (huart1.RxState != HAL_UART_STATE_BUSY_RX) {
        UART1_RxErrorRecover();
    }
}


