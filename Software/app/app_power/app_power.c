#include "app_power.h"
#include <stddef.h>

#define APP_POWER_LOW_SOC_PCT   15u
#define APP_POWER_LOW_VBAT_MV   3400u

static bsp_charger_status_t charger_cache = {0};
static bsp_battery_data_t   battery_cache = {0};

static void app_power_refresh_cache(void)
{
    bsp_power_get_charger(&charger_cache);
    bsp_power_get_battery(&battery_cache);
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
    return battery_cache.is_present ? battery_cache.soc_percent : 0u;
}

uint16_t app_power_get_voltage_mv(void)
{
    if (battery_cache.is_present) {
        return battery_cache.voltage_mv;
    }
    if (charger_cache.is_present) {
        return charger_cache.vbat_mv;
    }
    return 0u;
}

int16_t app_power_get_current_ma(void)
{
    return battery_cache.is_present ? battery_cache.current_ma : 0;
}

bool app_power_is_low_battery(void)
{
    if (app_power_is_usb_connected()) {
        return false;
    }
    if (battery_cache.is_present) {
        return (battery_cache.soc_percent <= APP_POWER_LOW_SOC_PCT)
            || (battery_cache.voltage_mv > 0u && battery_cache.voltage_mv <= APP_POWER_LOW_VBAT_MV);
    }
    if (charger_cache.is_present && charger_cache.vbat_mv > 0u) {
        return (charger_cache.vbat_mv <= APP_POWER_LOW_VBAT_MV);
    }
    return false;
}

bool app_power_is_usb_connected(void)
{
    return charger_cache.is_present
        && charger_cache.vbus_connected
        && !charger_cache.otg_active;
}

bool app_power_is_charging(void)
{
    if (!charger_cache.is_present) {
        return false;
    }
    return (charger_cache.charge_state == BSP_CHRG_PRE_CHARGE)
        || (charger_cache.charge_state == BSP_CHRG_FAST_CHARGE);
}

bool app_power_has_fault(void)
{
    return charger_cache.is_present && (charger_cache.fault_reg != 0u);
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
        *out = charger_cache;
    }
}

void app_power_get_battery(bsp_battery_data_t *out)
{
    if (out != NULL) {
        *out = battery_cache;
    }
}
