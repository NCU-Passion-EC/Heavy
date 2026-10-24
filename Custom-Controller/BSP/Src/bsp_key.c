#include "bsp_key.h"
#include "stm32f4xx_hal.h" // 允许包含 HAL

// 内部结构体，记录每个按键的消抖状态
typedef struct
{
    GPIO_TypeDef* port;
    uint16_t pin;
    uint8_t  state;        // 0: IDLE, 1: DEBOUNCE, 2: PRESSED, 3: RELEASED
    uint8_t  last_level;
    uint32_t change_time;
    Key_Event_t event;
} Key_Handle_t;

Key_Handle_t keys[KEY_ID_MAX] = 
{
    [KEY_ID_MODE] = { GPIOI, GPIO_PIN_0, 0, GPIO_PIN_SET, 0, KEY_EVENT_NONE }
};

void BSP_Key_Init(void)
{

}

// 这个函数必须以固定周期调用，比如 10ms
void BSP_Key_Scan(void) 
{
    uint32_t now = HAL_GetTick(); // 使用 HAL 库的毫秒滴答
    
    for (int i = 0; i < KEY_ID_MAX; i++) 
    {
        uint8_t level = HAL_GPIO_ReadPin(keys[i].port, keys[i].pin);
        
        // 电平与上次记录不一致：可能是抖动，记录新电平并重新计时
        if (level != keys[i].last_level)
        {
            keys[i].last_level = level;
            keys[i].change_time = now;
            keys[i].state = 1; // 进入消抖
        }
        // 消抖中，且电平已经稳定保持 20ms
        else if (keys[i].state == 1 && (now - keys[i].change_time) >= 20)
        {
            if (level == GPIO_PIN_RESET) // 低电平为按下
            {
                keys[i].state = 2; // PRESSED
                keys[i].event = KEY_EVENT_PRESSED; // 只在确认按下时产生一次
            }
            else
            {
                keys[i].state = 3; // RELEASED
                keys[i].event = KEY_EVENT_RELEASED;
            }
        }
    }
}

Key_Event_t BSP_Key_GetEvent(Key_Id_t id) {
    Key_Event_t e = keys[id].event;
    keys[id].event = KEY_EVENT_NONE; // 读取后清除，保证事件只触发一次
    return e;
}

bool BSP_Key_IsPressed(Key_Id_t id) {
    return (keys[id].state == 2); // 只有在 PRESSED 状态才算真正按下
}
