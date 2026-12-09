/*
 * i2c_bus.c - see i2c_bus.h.
 */
#include "i2c_bus.h"

#include "hardware/gpio.h"
#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

static SemaphoreHandle_t s_lock;
static bool              s_ready;

void i2c_bus0_init(void)
{
    if (s_ready) {
        return;
    }
    i2c_init(i2c0, I2C_BUS0_BAUD_HZ);
    gpio_set_function(I2C_BUS0_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_BUS0_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_BUS0_SDA_PIN);
    gpio_pull_up(I2C_BUS0_SCL_PIN);
    s_lock  = xSemaphoreCreateMutex();
    s_ready = true;
}

static bool scheduler_running(void)
{
    return xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
}

bool i2c_bus0_lock(TickType_t timeout)
{
    if (s_lock == NULL || !scheduler_running()) {
        return true;
    }
    return xSemaphoreTake(s_lock, timeout) == pdTRUE;
}

void i2c_bus0_unlock(void)
{
    if (s_lock == NULL || !scheduler_running()) {
        return;
    }
    xSemaphoreGive(s_lock);
}
