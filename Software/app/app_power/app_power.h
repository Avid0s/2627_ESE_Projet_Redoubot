#ifndef APP_POWER_H
#define APP_POWER_H

#include "bsp_power.h"
#include <stdbool.h>
#include <stdint.h>

void     app_power_init(void);
void     app_power_process(void);

uint16_t app_power_get_soc(void);
uint16_t app_power_get_voltage_mv(void);
int16_t  app_power_get_current_ma(void);
bool     app_power_is_low_battery(void);
bool     app_power_is_usb_connected(void);
bool     app_power_is_charging(void);
bool     app_power_has_fault(void);

bool     app_power_set_otg(bool enable);
bool     app_power_set_charge(bool enable);
void     app_power_get_charger(bsp_charger_status_t *out);
void     app_power_get_battery(bsp_battery_data_t *out);

#endif /* APP_POWER_H */
