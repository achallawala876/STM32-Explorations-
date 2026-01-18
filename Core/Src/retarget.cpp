#include "stm32f7xx_hal.h"
#include <cstdint>

extern UART_HandleTypeDef huart3;

extern "C" int _write(int /*fd*/, char *ptr, int len) // extern "C" to prevent name mangling...?
{
    HAL_UART_Transmit(&huart3,
                      reinterpret_cast<uint8_t*>(ptr),
                      static_cast<uint16_t>(len),
                      HAL_MAX_DELAY);
    return len;
}
