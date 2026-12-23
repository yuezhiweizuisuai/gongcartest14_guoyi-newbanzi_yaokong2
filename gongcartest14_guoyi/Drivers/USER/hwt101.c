#include "hwt101.h"
#include <string.h>

// HWT101的协议帧固定为11字节，帧头为0x55
#define HWT101_FRAME_SIZE 11U
#define HWT101_HEADER 0x55U

// 静态全局变量（只在本文件内可见）
static UART_HandleTypeDef *sensor_uart; // 保存陀螺仪绑定的串口句柄
static uint8_t rx_byte;                 // 中断接收单字节的临时缓冲
static uint8_t frame[HWT101_FRAME_SIZE]; // 用于拼装完整数据帧的数组
static uint8_t frame_length;            // 当前帧已接收的字节数
static volatile HWT101_Data sensor_data; // 解析后的陀螺仪数据（volatile防止编译器优化）
static volatile uint8_t data_ready;     // 数据就绪标志（1=有新数据）
static volatile uint8_t yaw_data_ready;
static volatile uint8_t yaw_zero_set;
static volatile float yaw_zero_offset;
static float gyro_z_bias;          /* measured zero-rate offset, deg/s */

static float wrap_yaw(float yaw) {//陀螺仪角度只要在180~-180
    if (yaw > 180.0f) yaw -= 360.0f;
    else if (yaw < -180.0f) yaw += 360.0f;
    return yaw;
}

// 小端序转16位有符号整数（HWT101协议中数据为低字节在前，高字节在后）
static int16_t read_i16(uint8_t low, uint8_t high) {//读取数据把低八位和高八位拼接
    return (int16_t)((uint16_t)low | ((uint16_t)high << 8));
}

// 解析收到的完整数据帧
static void update_frame(const uint8_t *packet) {//从校验和验证完成提取数据 判断类型 计算角度
    // 提取三轴原始数据
    int16_t x = read_i16(packet[2], packet[3]);
    int16_t y = read_i16(packet[4], packet[5]);
    int16_t z = read_i16(packet[6], packet[7]);//把接收的数据附给xyz

    // 根据帧类型（packet[1]）进行量程换算
    switch (packet[1]) {
        case 0x51: // 0x51帧：加速度 + 温度
            // 加速度量程 ±16g，32768对应16g
            sensor_data.accel_g[0] = (float)x * (16.0f / 32768.0f);
            sensor_data.accel_g[1] = (float)y * (16.0f / 32768.0f);
            sensor_data.accel_g[2] = (float)z * (16.0f / 32768.0f);
            // 温度：原始值 / 100 = 摄氏度
            sensor_data.temperature_c = (float)read_i16(packet[8], packet[9]) / 100.0f;
            break;
        case 0x52: // 0x52帧：角速度
            // 角速度量程 ±2000dps，32768对应2000dps
            sensor_data.gyro_dps[0] = (float)x * (2000.0f / 32768.0f);
            sensor_data.gyro_dps[1] = (float)y * (2000.0f / 32768.0f);
            sensor_data.gyro_dps[2] = -((float)z * (2000.0f / 32768.0f));
            break;
        case 0x53: // 0x53帧：欧拉角（姿态角）
            // 角度量程 ±180°，32768对应180°
            sensor_data.roll_deg = (float)x * (180.0f / 32768.0f);
            sensor_data.pitch_deg = (float)y * (180.0f / 32768.0f);
            sensor_data.yaw_deg = -((float)z * (180.0f / 32768.0f)); // 偏航角（小车定位的核心）
            sensor_data.yaw_update_ms = HAL_GetTick();
            sensor_data.yaw_valid = true;
            yaw_data_ready = 1U;
            break;
        default:
            return; // 未知帧类型，直接丢弃
    }

    // 记录本次数据更新的时间戳，并置位就绪标志
    sensor_data.last_update_ms = HAL_GetTick();//“系统运行了多少毫秒”的计时器
    data_ready = 1U;//刚接收一组新数据
}

// 逐字节处理串口数据（核心状态机 + 滑动窗口纠错）
static void process_byte(uint8_t byte) {//从原数据里进行验证数据
    if (frame_length == 0U && byte != HWT101_HEADER) return;// 如果还没开始接收，且当前字节不是帧头，直接丢弃

    // 将字节存入帧缓冲
    frame[frame_length++] = byte;
    // 如果还没收满11字节，直接返回，等待后续字节
    if (frame_length < HWT101_FRAME_SIZE) return;

    // 收满11字节后，计算校验和（前10个字节累加）
    uint8_t checksum = 0U;
    for (uint8_t i = 0U; i < HWT101_FRAME_SIZE - 1U; ++i) {
        checksum = (uint8_t)(checksum + frame[i]);
    }

    // 校验通过：解析数据，清空帧长度，等待下一帧
    if (checksum == frame[HWT101_FRAME_SIZE - 1U]) {
        update_frame(frame);//再去解析数据
        frame_length = 0U;//说明刚接收完数据开始重新接收
        return;
    }

    // 校验失败：说明数据错位了，需要在当前缓冲区里找下一个帧头
    uint8_t next_header = 1U;
    while (next_header < HWT101_FRAME_SIZE && frame[next_header] != HWT101_HEADER) {//找11个数据来寻找帧头
        ++next_header;
    }
    // 如果没找到帧头，清空缓冲区，重新开始
    if (next_header == HWT101_FRAME_SIZE) {//如果下一个帧头找了11个都没有就重新开始
        frame_length = 0U;
        return;
    }

    // 如果找到了帧头，把从帧头开始的剩余字节移到缓冲区开头，继续拼帧
    frame_length = (uint8_t)(HWT101_FRAME_SIZE - next_header);
    memmove(frame, &frame[next_header], frame_length);//把&frame[next_header]移到&frame【0】的位置搬frame_length个字节
}

// 【对外接口】初始化HWT101
HAL_StatusTypeDef HWT101_Init(UART_HandleTypeDef *huart) {
    if (huart == NULL) return HAL_ERROR;//return只要调用就直接结束函数

	sensor_uart = huart;//串口不写死以后改串口更灵活
    frame_length = 0U;
    data_ready = 0U;
    yaw_data_ready = 0U;
    yaw_zero_set = 0U;
    yaw_zero_offset = 0.0f;
    memset(frame, 0, sizeof(frame));//它的意思是“把 frame 这个数组里的所有字节，全部清零（赋值为 0
		memset((void *)&sensor_data, 0, sizeof(sensor_data));//这里的void类型转换可写可不写

    // 开启串口单字节中断接收（关键一步，后续全靠中断回调驱动）
    return HAL_UART_Receive_IT(sensor_uart, &rx_byte, 1U);/*后面改成dma接收*/
}

// 【对外接口】获取最新数据（带临界区保护）
bool HWT101_GetData(HWT101_Data *data) {
    if (data == NULL) return false;

    // 保存当前中断状态，并关中断（防止在拷贝数据时被串口中断打断，导致数据不一致）
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    
    // 拷贝数据
    for (uint8_t i = 0U; i < 3U; ++i) {
        data->accel_g[i] = sensor_data.accel_g[i];
        data->gyro_dps[i] = sensor_data.gyro_dps[i];
    }
    data->gyro_dps[2] -= gyro_z_bias;
    data->roll_deg = sensor_data.roll_deg;
    data->pitch_deg = sensor_data.pitch_deg;
    data->yaw_deg = wrap_yaw(sensor_data.yaw_deg -
                             (yaw_zero_set != 0U ? yaw_zero_offset : 0.0f));
    data->temperature_c = sensor_data.temperature_c;
    data->last_update_ms = sensor_data.last_update_ms;//因为sensor_data会根据中断更新所以复制给data数据不会改变
    data->yaw_update_ms = sensor_data.yaw_update_ms;
    data->yaw_valid = sensor_data.yaw_valid;
    bool ready = data_ready != 0U;
    
    // 恢复中断状态（如果之前是开中断，现在恢复开中断；之前是关，就保持关）
    if (primask == 0U) __enable_irq();

    return ready;
}

/*
 * Average the Z gyro while the car stands still and keep the result as the
 * zero-rate offset.  A 1-2 deg/s bias is enough to make a 2 m straight line
 * curve to one side.  Call once after power-up, before driving.
 */
void HWT101_CalibrateGyroBias(uint16_t samples)
{
    HWT101_Data d;
    float sum = 0.0f;
    uint16_t n = 0;
    uint16_t i;

    HAL_Delay(200);                       /* let the sensor filters settle */
    for (i = 0U; i < samples; ++i) {
        if (HWT101_GetData(&d) && d.yaw_valid) {
            sum += d.gyro_dps[2];
            n++;
        }
        HAL_Delay(5);
    }
    if (n > 0U) {
        gyro_z_bias = sum / (float)n;
    }
}

bool HWT101_ZeroYaw(void) {//判断要不要置零
    uint32_t primask = __get_PRIMASK();//读取是否在中断
    __disable_irq();//关闭所有中断

    if (yaw_data_ready != 0U && yaw_zero_set == 0U) {//已经传数据了并且没置0
        yaw_zero_offset = sensor_data.yaw_deg;
        yaw_zero_set = 1U;//置零的标志位
    }
    bool zeroed = yaw_zero_set != 0U;//置零的标志位是不是0

    if (primask == 0U) __enable_irq();//开启中断
    return zeroed;
}

// 【中断回调】串口接收完成回调（每收到1个字节触发一次）
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart != sensor_uart) return; // 只处理陀螺仪串口的数据
    process_byte(rx_byte); // 处理当前字节
    (void)HAL_UART_Receive_IT(sensor_uart, &rx_byte, 1U); // 重新开启下一次接收
}

// 【中断回调】串口错误回调（防止因溢出/帧错误导致串口死锁）
void UART1_RxErrorRecover(void);

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart != sensor_uart) {
        if (huart->Instance == USART1) UART1_RxErrorRecover();
        return;
    }
    (void)HAL_UART_Receive_IT(sensor_uart, &rx_byte, 1U); // 出错后重新开启接收
}

float get_hwt101data(void)//执行置零操作
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    float yaw = wrap_yaw(sensor_data.yaw_deg -
                         (yaw_zero_set != 0U ? yaw_zero_offset : 0.0f));
    if (primask == 0U) __enable_irq();
    return yaw;
}
