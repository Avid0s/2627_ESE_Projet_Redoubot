	#include "app_power.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

#define APP_POWER_LOW_SOC_PCT   15u
#define APP_POWER_LOW_VBAT_MV   3400u

static bsp_charger_status_t charger_cache = {0};
static bsp_battery_data_t   battery_cache = {0};

static void app_power_refresh_cache(void)
{
    bsp_charger_status_t tmp_charger;
    bsp_battery_data_t   tmp_battery;
    bsp_power_get_charger(&tmp_charger);
    bsp_power_get_battery(&tmp_battery);

    taskENTER_CRITICAL();
    charger_cache = tmp_charger;
    battery_cache = tmp_battery;
    taskEXIT_CRITICAL();
}

void app_power_init(void)
{
    app_power_refresh_cache();
}

void app_power_process(void)
{
    app_power_refresh_cache();
}

uint16_t app_power_get_soc(void)
{
    taskENTER_CRITICAL();
    uint16_t soc = battery_cache.is_present ? battery_cache.soc_percent : 0u;
    taskEXIT_CRITICAL();
    return soc;
}

uint16_t app_power_get_voltage_mv(void)
{
    taskENTER_CRITICAL();
    uint16_t mv = 0u;
    if (battery_cache.is_present) {
        mv = battery_cache.voltage_mv;
    } else if (charger_cache.is_present) {
        mv = charger_cache.vbat_mv;
    }
    taskEXIT_CRITICAL();
    return mv;
}

int16_t app_power_get_current_ma(void)
{
    taskENTER_CRITICAL();
    int16_t cur = battery_cache.is_present ? battery_cache.current_ma : 0;
    taskEXIT_CRITICAL();
    return cur;
}

bool app_power_is_low_battery(void)
{
    bsp_charger_status_t c;
    bsp_battery_data_t   b;
    taskENTER_CRITICAL();
    c = charger_cache;
    b = battery_cache;
    taskEXIT_CRITICAL();

    if (c.is_present && c.vbus_connected && !c.otg_active) {
        return false;
    }
    if (b.is_present) {
        return (b.soc_percent <= APP_POWER_LOW_SOC_PCT)
            || (b.voltage_mv > 0u && b.voltage_mv <= APP_POWER_LOW_VBAT_MV);
    }
    if (c.is_present && c.vbat_mv > 0u) {
        return (c.vbat_mv <= APP_POWER_LOW_VBAT_MV);
    }
    return false;
}

bool app_power_is_usb_connected(void)
{
    taskENTER_CRITICAL();
    bool usb = charger_cache.is_present
            && charger_cache.vbus_connected
            && !charger_cache.otg_active;
    taskEXIT_CRITICAL();
    return usb;
}

bool app_power_is_charging(void)
{
    taskENTER_CRITICAL();
    bool chg = charger_cache.is_present
            && ((charger_cache.charge_state == BSP_CHRG_PRE_CHARGE)
             || (charger_cache.charge_state == BSP_CHRG_FAST_CHARGE));
    taskEXIT_CRITICAL();
    return chg;
}

bool app_power_has_fault(void)
{
    taskENTER_CRITICAL();
    bool fault = charger_cache.is_present && (charger_cache.fault_reg != 0u);
    taskEXIT_CRITICAL();
    return fault;
}

bool app_power_set_otg(bool enable)
{
    return bsp_power_set_otg(enable);
}

bool app_power_set_charge(bool enable)
{
    return bsp_power_set_charge(enable);
}

void app_power_get_charger(bsp_charger_status_t *out)
{
    if (out != NULL) {
        taskENTER_CRITICAL();
        *out = charger_cache;
        taskEXIT_CRITICAL();
    }
}

void app_power_get_battery(bsp_battery_data_t *out)
{
    if (out != NULL) {
        taskENTER_CRITICAL();
        *out = battery_cache;
        taskEXIT_CRITICAL();
    }
}
