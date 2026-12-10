#ifndef BSP_POWER_H
#define BSP_POWER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BSP_CHRG_NOT_CHARGING = 0,
    BSP_CHRG_PRE_CHARGE   = 1,
    BSP_CHRG_FAST_CHARGE  = 2,
    BSP_CHRG_DONE         = 3
} bsp_charge_state_t;

typedef struct {
    bool               is_present;
    bool               vbus_connected;
    bool               otg_active;
    bsp_charge_state_t charge_state;
    uint8_t            fault_reg;
    uint16_t           vbat_mv;
    uint16_t           vbus_mv;
} bsp_charger_status_t;

typedef struct {
    bool     is_present;
    uint16_t voltage_mv;
    int16_t  current_ma;
    uint16_t soc_percent;
    uint16_t remaining_cap_mah;
    uint16_t full_charge_cap_mah;
    uint16_t design_cap_mah;
    float    temp_celsius;
} bsp_battery_data_t;

bool bsp_power_init(void);
void bsp_power_process(void);

bool bsp_power_set_otg(bool enable);
bool bsp_power_set_charge(bool enable);
void bsp_power_get_charger(bsp_charger_status_t *out);
void bsp_power_get_battery(bsp_battery_data_t *out);

#endif /* BSP_POWER_H */
