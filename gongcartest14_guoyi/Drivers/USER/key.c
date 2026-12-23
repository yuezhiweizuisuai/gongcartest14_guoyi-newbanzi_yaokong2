#include "key.h"

/* ================= 1. 宏定义与配置 ================= */
// 按键消抖时间：电平需要稳定20ms才被认为有效（经验值，比赛环境震动大，20ms很合适）
#define KEY_DEBOUNCE_MS 20U
// 按键扫描间隔：5ms扫描一次（避免主循环跑太快，反复读GPIO浪费CPU资源）
#define KEY_SCAN_INTERVAL_MS 5U
// 事件队列大小：最多缓存16个按键事件（按下+松开算两个事件，足够用了）
#define KEY_QUEUE_SIZE 16U
// 按键有效电平：如果你的按键是按下接地，使用 GPIO_PIN_RESET；
// 如果按键是按下接 VCC，则改成 GPIO_PIN_SET。
#define KEY_ACTIVE_LEVEL GPIO_PIN_RESET

/* ================= 2. 数据结构定义 ================= */
// 记录每个按键的当前物理状态（防抖用）
typedef struct {
    GPIO_TypeDef *port;          // 按键所在的GPIO端口（如 GPIOA）
    uint16_t pin;                // 引脚号（如 GPIO_PIN_0）
    bool stable_pressed;         // 【最终状态】经过防抖确认后的稳定状态（true=按下，false=松开）
    bool candidate_pressed;      // 【候选状态】刚刚读到的电平状态（可能还在抖动中）
    uint32_t candidate_since;    // 【时间戳】进入候选状态时的系统时间（单位：ms）
} KeyState;

// 按键状态数组：初始化为你硬件上定义的10个按键（左侧、右侧各5个）
static KeyState keys[KEY_COUNT] = {
    {L_LEFT_GPIO_Port, L_LEFT_Pin, false, false, 0U},
    {L_DOWN_GPIO_Port, L_DOWN_Pin, false, false, 0U},
    {L_RIGHT_GPIO_Port, L_RIGHT_Pin, false, false, 0U},
    {L_CENTER_GPIO_Port, L_CENTER_Pin, false, false, 0U},
    {L_UP_GPIO_Port, L_UP_Pin, false, false, 0U},
    {R_CENTER_GPIO_Port, R_CENTER_Pin, false, false, 0U},
    {R_LEFT_GPIO_Port, R_LEFT_Pin, false, false, 0U},
    {R_RIGHT_GPIO_Port, R_RIGHT_Pin, false, false, 0U},
    {R_DOWN_GPIO_Port, R_DOWN_Pin, false, false, 0U},
    {R_UP_GPIO_Port, R_UP_Pin, false, false, 0U}
};

// 按键名称字符串数组，主要用于OLED屏幕调试打印（如打印 "L_CENTER PRESSED"）
static const char *const key_names[KEY_COUNT] = {
    "L_LEFT", "L_DOWN", "L_RIGHT", "L_CENTER", "L_UP",
    "R_CENTER", "R_LEFT", "R_RIGHT", "R_DOWN", "R_UP"
};

/* ================= 3. 环形队列（事件队列） ================= */
// 事件队列：用来存放按键产生的“按下”和“松开”事件
static KeyEvent event_queue[KEY_QUEUE_SIZE];
static uint8_t event_read_index;  // 读指针：主循环从这取事件
static uint8_t event_write_index; // 写指针：扫描函数往这塞事件
static uint32_t last_scan_tick;   // 记录上一次扫描的时间戳，用于控制5ms扫描间隔

/* ================= 4. 内部辅助函数 ================= */

// 读取按键电平，并根据硬件接线决定“按下”对应的有效电平。
static bool read_pressed(const KeyState *key) {
    return HAL_GPIO_ReadPin(key->port, key->pin) == KEY_ACTIVE_LEVEL;
}

// 往事件队列里塞入一个事件
static void enqueue_event(KeyId key, KeyEventType type) {//把哪个按键是按下还是松开塞到事件里
    // 计算下一个写指针的位置（环形队列逻辑：到尾部就回到头部）
    uint8_t next = (uint8_t)((event_write_index + 1U) % KEY_QUEUE_SIZE);
    
    // 队列满判断：如果下一个写指针追上了读指针，说明队列满了
    if (next == event_read_index) {
        // 队列满了怎么办？丢弃最老的事件（读指针往前走一步，覆盖掉最老的数据）
        // 这在比赛中非常关键：宁可丢老事件，不能让新事件阻塞导致程序崩溃
        event_read_index = (uint8_t)((event_read_index + 1U) % KEY_QUEUE_SIZE);
    }

    // 将事件数据写入队列
    event_queue[event_write_index].key = key;
    event_queue[event_write_index].type = type;
    // 更新写指针
    event_write_index = next;
}

/* ================= 5. 对外接口函数 ================= */

// 【初始化】上电时调用一次
void Key_Init(void) {
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0U; i < KEY_COUNT; ++i) {
        // 读取上电瞬间的物理电平，直接作为初始稳定状态
        bool pressed = read_pressed(&keys[i]);
        keys[i].stable_pressed = pressed;
        keys[i].candidate_pressed = pressed;
        keys[i].candidate_since = now; // 初始化时间戳
    }
    // 清空队列
    event_read_index = 0U;
    event_write_index = 0U;
    last_scan_tick = now; // 记录初始时间
}

// 【扫描】放在 main 的 while(1) 里，极其轻量，每次耗时不到 1us
void Key_Scan(void) {
    uint32_t now = HAL_GetTick();
    
    // 【节流】如果距离上次扫描不到5ms，直接返回。
    // 这样主循环即使跑得再快（比如1ms循环一次），按键扫描也只会5ms执行一次，节省CPU
    if ((now - last_scan_tick) < KEY_SCAN_INTERVAL_MS) return;
    last_scan_tick = now; // 更新时间戳

    // 遍历所有按键
    for (uint8_t i = 0U; i < KEY_COUNT; ++i) {
        bool pressed = read_pressed(&keys[i]); // 读当前物理电平
        
        // 如果当前读到的电平 与 候选状态不一致，说明电平正在跳变（抖动）
        if (pressed != keys[i].candidate_pressed) {
            keys[i].candidate_pressed = pressed; // 更新候选状态
            keys[i].candidate_since = now;       // 记录跳变发生的时间戳
        } 
        // 如果当前电平 与 候选状态一致，且 与 稳定状态不一致，且 持续时间超过了消抖时间
        else if (pressed != keys[i].stable_pressed &&
                 (now - keys[i].candidate_since) >= KEY_DEBOUNCE_MS) {
            // 防抖成功！确认状态真的改变了
            keys[i].stable_pressed = pressed; 
            // 产生事件：如果按下，塞 PRESSED 事件；如果松开，塞 RELEASED 事件
            enqueue_event((KeyId)i, pressed ? KEY_EVENT_PRESSED : KEY_EVENT_RELEASED);
        }
    }
}

// 【获取事件】主循环里调用，看看有没有按键动作
bool Key_GetEvent(KeyEvent *event) {
    // 安全检查：传入空指针 或 队列为空（读指针==写指针），返回false
    if (event == NULL || event_read_index == event_write_index) return false;

    // 从队列头部取出事件
    *event = event_queue[event_read_index];
    // 读指针往前走一步
    event_read_index = (uint8_t)((event_read_index + 1U) % KEY_QUEUE_SIZE);
    return true; // 成功取到事件
}

// 【调试辅助】根据按键ID获取按键名字
const char *Key_GetName(KeyId key) {
    if ((uint32_t)key >= KEY_COUNT) return "UNKNOWN";
    return key_names[key];
}

