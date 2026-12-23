/*
 * ads1115.c - see ads1115.h.
 */
#include "ads1115.h"

#include "hardware/i2c.h"
#include "i2c_bus.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#define REG_CONVERSION  0x00
#define REG_CONFIG      0x01

#define CFG_OS_START    0x8000u  /* write: start conversion; read: 1 = idle/done */
#define CFG_MUX_SINGLE  0x4000u  /* MUX = 1xx: AINx vs GND, x in bits 13:12 */
#define CFG_MODE_SINGLE 0x0100u
#define CFG_DR_860SPS   0x00E0u
#define CFG_COMP_OFF    0x0003u

#define LOCK_TIMEOUT    pdMS_TO_TICKS(5)
/* Another task's read holds the device ~2-4 ms (2 ms wait + polls). With
 * three users (motor AIN1+AIN2, loadcell AIN0, spike AIN3) two reads can be
 * queued ahead, so wait up to 20 ms. */
#define DEV_LOCK_TIMEOUT pdMS_TO_TICKS(20)
#define POLL_TRIES      5

static SemaphoreHandle_t s_dev_lock;

bool ads1115_init(void)
{
    if (s_dev_lock == NULL) {
        s_dev_lock = xSemaphoreCreateMutex();
    }
    return s_dev_lock != NULL;
}

static const float k_fsr_v[] = { 6.144f, 4.096f, 2.048f, 1.024f, 0.512f, 0.256f };

static bool write_reg(uint8_t addr, uint8_t reg, uint16_t value)
{
    uint8_t buf[3] = { reg, (uint8_t)(value >> 8), (uint8_t)value };
    if (!i2c_bus0_lock(LOCK_TIMEOUT)) {
        return false;
    }
    int n = i2c_write_timeout_us(i2c0, addr, buf, 3, false, I2C_BUS0_XFER_TIMEOUT_US);
    i2c_bus0_unlock();
    return n == 3;
}

static bool read_reg(uint8_t addr, uint8_t reg, uint16_t *value)
{
    uint8_t buf[2];
    if (!i2c_bus0_lock(LOCK_TIMEOUT)) {
        return false;
    }
    bool ok = i2c_write_timeout_us(i2c0, addr, &reg, 1, true, I2C_BUS0_XFER_TIMEOUT_US) == 1 &&
              i2c_read_timeout_us(i2c0, addr, buf, 2, false, I2C_BUS0_XFER_TIMEOUT_US) == 2;
    i2c_bus0_unlock();
    if (ok) {
        *value = (uint16_t)((buf[0] << 8) | buf[1]);
    }
    return ok;
}

static bool read_single_unlocked(uint8_t addr, uint8_t channel, ads1115_fsr_t fsr, int16_t *raw)
{
    uint16_t cfg = CFG_OS_START | CFG_MUX_SINGLE | ((uint16_t)(channel & 0x03u) << 12) |
                   ((uint16_t)fsr << 9) | CFG_MODE_SINGLE | CFG_DR_860SPS | CFG_COMP_OFF;
    if (!write_reg(addr, REG_CONFIG, cfg)) {
        return false;
    }

    /* One conversion at 860 SPS takes ~1.16 ms. vTaskDelay(2) waits at least
     * one full tick; then poll the OS bit until the conversion is done. */
    vTaskDelay(pdMS_TO_TICKS(2) > 1 ? pdMS_TO_TICKS(2) : 2);
    bool done = false;
    for (int i = 0; i < POLL_TRIES && !done; i++) {
        uint16_t status;
        if (!read_reg(addr, REG_CONFIG, &status)) {
            return false;
        }
        done = (status & CFG_OS_START) != 0;
        if (!done) {
            vTaskDelay(1);
        }
    }
    if (!done) {
        return false;
    }

    uint16_t value;
    if (!read_reg(addr, REG_CONVERSION, &value)) {
        return false;
    }
    *raw = (int16_t)value;
    return true;
}

float ads1115_raw_to_volts(int16_t raw, ads1115_fsr_t fsr)
{
    return ((float)raw / 32768.0f) * k_fsr_v[fsr];
}

bool ads1115_read_single(uint8_t addr, uint8_t channel, ads1115_fsr_t fsr, int16_t *raw)
{
    if (s_dev_lock == NULL) {
        return read_single_unlocked(addr, channel, fsr, raw);
    }
    if (xSemaphoreTake(s_dev_lock, DEV_LOCK_TIMEOUT) != pdTRUE) {
        return false;
    }
    bool ok = read_single_unlocked(addr, channel, fsr, raw);
    xSemaphoreGive(s_dev_lock);
    return ok;
}
