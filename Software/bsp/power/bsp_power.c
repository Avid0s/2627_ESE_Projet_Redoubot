#include "bsp_power.h"
#include "Fuel_Gauge.h"
#include "bq25896.h"
#include "bsp.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

extern I2C_HandleTypeDef hi2c1; /* BQ25896 BMS charger */
extern I2C_HandleTypeDef hi2c3; /* BQ27220 fuel gauge */

#define BSP_POWER_CHARGE_CURRENT_MA 512u
#define BSP_POWER_DESIGN_CAP_MAH    1000u
#define BSP_POWER_POLL_PERIOD_MS    1000u

static BQ25896_Status_t raw_charger  = {0};
static BQ27220_Data_t   raw_gauge    = {0};
static I2C_HandleTypeDef *fg_i2c     = &hi2c1;
static uint32_t         last_poll_ms = 0u;

bool bsp_power_init(void)
{
    HAL_GPIO_WritePin(GPIO_OTG_EN_GPIO_Port, GPIO_OTG_EN_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef bms_st = BQ25896_Init(&hi2c1, &raw_charger, BSP_POWER_CHARGE_CURRENT_MA);

    /* Keep OTG off if USB is already connected; otherwise enable 5V OTG boost */
    if (raw_charger.is_present) {
        (void)BQ25896_SetOtgEnable(&hi2c1, false);
        HAL_Delay(150);
        (void)BQ25896_Update(&hi2c1, &raw_charger);
        if (!raw_charger.vbus_connected) {
            HAL_GPIO_WritePin(GPIO_OTG_EN_GPIO_Port, GPIO_OTG_EN_Pin, GPIO_PIN_SET);
            (void)BQ25896_SetOtgEnable(&hi2c1, true);
            (void)BQ25896_Update(&hi2c1, &raw_charger);
        }
    }

    fg_i2c = &hi2c1;
    HAL_StatusTypeDef fg_st = BQ27220_Init(fg_i2c, &raw_gauge, BSP_POWER_DESIGN_CAP_MAH);
    if (!raw_gauge.is_present && bsp_i2c3_lock(100u)) {
        fg_i2c = &hi2c3;
        fg_st  = BQ27220_Init(fg_i2c, &raw_gauge, BSP_POWER_DESIGN_CAP_MAH);
        bsp_i2c3_unlock();
    }
    last_poll_ms = bsp_get_tick();

    /* On external 5V USB power without a battery, the fuel gauge may not respond */
    bool usb_powered = raw_charger.is_present && raw_charger.vbus_connected && !raw_charger.otg_active;
    return (bms_st == HAL_OK) && ((fg_st == HAL_OK) || usb_powered);
}

void bsp_power_process(void)
{
    uint32_t now = bsp_get_tick();
    if ((now - last_poll_ms) < BSP_POWER_POLL_PERIOD_MS) {
        return;
    }
    last_poll_ms = now;

    if (raw_charger.is_present) {
        BQ25896_Status_t tmp_charger = raw_charger;
        if (BQ25896_Update(&hi2c1, &tmp_charger) == HAL_OK) {
            if (!tmp_charger.vbus_connected && !tmp_charger.otg_active) {
                HAL_GPIO_WritePin(GPIO_OTG_EN_GPIO_Port, GPIO_OTG_EN_Pin, GPIO_PIN_SET);
                (void)BQ25896_SetOtgEnable(&hi2c1, true);
                (void)BQ25896_Update(&hi2c1, &tmp_charger);
            }
            taskENTER_CRITICAL();
            raw_charger = tmp_charger;
            taskEXIT_CRITICAL();
        }
    }
    if (raw_gauge.is_present) {
        BQ27220_Data_t tmp_gauge = raw_gauge;
        HAL_StatusTypeDef st = HAL_ERROR;
        if (fg_i2c == &hi2c3) {
            if (bsp_i2c3_lock(20u)) {
                st = BQ27220_Update(&hi2c3, &tmp_gauge);
                bsp_i2c3_unlock();
            }
        } else {
            st = BQ27220_Update(fg_i2c, &tmp_gauge);
        }
        if (st == HAL_OK) {
            taskENTER_CRITICAL();
            raw_gauge = tmp_gauge;
            taskEXIT_CRITICAL();
        }
    }
}

bool bsp_power_set_otg(bool enable)
{
    HAL_GPIO_WritePin(GPIO_OTG_EN_GPIO_Port, GPIO_OTG_EN_Pin,
                      enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (!raw_charger.is_present) {
        return false;
    }
    return (BQ25896_SetOtgEnable(&hi2c1, enable) == HAL_OK);
}

bool bsp_power_set_charge(bool enable)
{
    if (!raw_charger.is_present) {
        return false;
    }
    return (BQ25896_SetChargeEnable(&hi2c1, enable) == HAL_OK);
}

void bsp_power_get_charger(bsp_charger_status_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    BQ25896_Status_t snap = raw_charger;
    taskEXIT_CRITICAL();

    out->is_present     = snap.is_present;
    out->vbus_connected = snap.vbus_connected;
    out->otg_active     = snap.otg_active;
    out->charge_state   = (bsp_charge_state_t)snap.charge_state;
    out->fault_reg      = snap.fault_reg;
    out->vbat_mv        = snap.vbat_mv;
    out->vbus_mv        = snap.vbus_mv;
}

void bsp_power_get_battery(bsp_battery_data_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    BQ27220_Data_t snap = raw_gauge;
    taskEXIT_CRITICAL();

    out->is_present          = snap.is_present;
    out->voltage_mv          = snap.voltage_mv;
    out->current_ma          = snap.current_ma;
    out->soc_percent         = snap.soc_percent;
    out->remaining_cap_mah   = snap.remaining_cap_mah;
    out->full_charge_cap_mah = snap.full_charge_cap_mah;
    out->design_cap_mah      = snap.design_cap_mah;
    out->temp_celsius        = snap.temp_celsius;
}
