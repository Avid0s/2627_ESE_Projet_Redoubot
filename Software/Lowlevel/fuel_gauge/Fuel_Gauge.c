#include "Fuel_Gauge.h"

#define BQ27220_I2C_TIMEOUT_MS     50U
#define BQ27220_CFGUPDATE_TIMEOUT  100U // 100 * 10 ms = 1 s max

// Lecture générique d'un mot de 16 bits (Little Endian sur les registres standards du BQ27220)
static HAL_StatusTypeDef BQ27220_ReadWord(I2C_HandleTypeDef *hi2c, uint8_t reg, uint16_t *value) {
    uint8_t buf[2] = {0};
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, BQ27220_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, 2, BQ27220_I2C_TIMEOUT_MS);

    if (status == HAL_OK) {
        *value = (uint16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    }
    return status;
}

// Écriture d'un mot de 16 bits en Little Endian (sous-commandes Control / MAC)
static HAL_StatusTypeDef BQ27220_WriteWord(I2C_HandleTypeDef *hi2c, uint8_t reg, uint16_t value) {
    uint8_t buf[2] = { (uint8_t)(value & 0xFFU), (uint8_t)(value >> 8) };
    return HAL_I2C_Mem_Write(hi2c, BQ27220_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, 2, BQ27220_I2C_TIMEOUT_MS);
}

// Attend que le bit CFGUPDATE dans OperationStatus() atteigne la valeur attendue
static HAL_StatusTypeDef BQ27220_WaitCfgUpdate(I2C_HandleTypeDef *hi2c, bool expected_state) {
    for (uint32_t i = 0; i < BQ27220_CFGUPDATE_TIMEOUT; i++) {
        uint16_t op_stat = 0;
        if (BQ27220_ReadWord(hi2c, BQ27220_REG_OP_STATUS, &op_stat) != HAL_OK) {
            return HAL_ERROR;
        }
        bool is_cfg = ((op_stat & BQ27220_OP_STAT_CFGUPDATE) != 0U);
        if (is_cfg == expected_state) {
            return HAL_OK;
        }
        HAL_Delay(10);
    }
    return HAL_ERROR;
}

// Déverrouille le composant s'il est en mode SEALED
static HAL_StatusTypeDef BQ27220_Unseal(I2C_HandleTypeDef *hi2c) {
    uint16_t op_stat = 0;
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_OP_STATUS, &op_stat) != HAL_OK) {
        return HAL_ERROR;
    }
    if ((op_stat & BQ27220_OP_STAT_SEC_MASK) == BQ27220_OP_STAT_SEC_SEALED) {
        if (BQ27220_WriteWord(hi2c, BQ27220_REG_CONTROL, BQ27220_UNSEAL_KEY1) != HAL_OK) return HAL_ERROR;
        if (BQ27220_WriteWord(hi2c, BQ27220_REG_CONTROL, BQ27220_UNSEAL_KEY2) != HAL_OK) return HAL_ERROR;
        HAL_Delay(2);
    }
    return HAL_OK;
}

// Vérifie que le composant répond bien sur le bus I2C et configure la capacité nominale si demandée
HAL_StatusTypeDef BQ27220_Init(I2C_HandleTypeDef *hi2c, BQ27220_Data_t *data, uint16_t design_capacity_mah) {
    if (hi2c == NULL || data == NULL) {
        return HAL_ERROR;
    }

    data->is_present = false;

    // Ping I2C (3 essais)
    if (HAL_I2C_IsDeviceReady(hi2c, BQ27220_I2C_ADDR, 3, BQ27220_I2C_TIMEOUT_MS) != HAL_OK) {
        return HAL_ERROR;
    }

    uint16_t dev_id = 0;
    if (BQ27220_GetDeviceID(hi2c, &dev_id) != HAL_OK || dev_id != BQ27220_DEVICE_ID) {
        return HAL_ERROR;
    }

    data->is_present = true;

    if (design_capacity_mah > 0U) {
        if (BQ27220_SetDesignCapacity(hi2c, design_capacity_mah) != HAL_OK) {
            return HAL_ERROR;
        }
    }

    return BQ27220_Update(hi2c, data);
}

// Lecture du Device ID via la sous-commande DEVICE_NUMBER (résultat dans MACData @ 0x40)
HAL_StatusTypeDef BQ27220_GetDeviceID(I2C_HandleTypeDef *hi2c, uint16_t *device_id) {
    if (hi2c == NULL || device_id == NULL) {
        return HAL_ERROR;
    }

    if (BQ27220_WriteWord(hi2c, BQ27220_REG_CONTROL, BQ27220_SUBCMD_DEVICE_TYPE) != HAL_OK) {
        return HAL_ERROR;
    }

    // Délai nécessaire pour que le BQ27220 place le résultat dans MACData() (0x40)
    HAL_Delay(2);

    return BQ27220_ReadWord(hi2c, BQ27220_REG_MAC_DATA, device_id);
}

// Configure la capacité nominale (Design Capacity @ 0x929F) en RAM via le mode CFG_UPDATE
HAL_StatusTypeDef BQ27220_SetDesignCapacity(I2C_HandleTypeDef *hi2c, uint16_t design_capacity_mah) {
    if (hi2c == NULL || design_capacity_mah == 0U) {
        return HAL_ERROR;
    }

    uint16_t current_cap = 0;
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_DESIGN_CAP, &current_cap) != HAL_OK) {
        return HAL_ERROR;
    }
    if (current_cap == design_capacity_mah) {
        return HAL_OK;
    }

    if (BQ27220_Unseal(hi2c) != HAL_OK) {
        return HAL_ERROR;
    }

    // 1. Entrer en mode CFG_UPDATE
    if (BQ27220_WriteWord(hi2c, BQ27220_REG_CONTROL, BQ27220_SUBCMD_SET_CFGUPDATE) != HAL_OK) {
        return HAL_ERROR;
    }
    if (BQ27220_WaitCfgUpdate(hi2c, true) != HAL_OK) {
        return HAL_ERROR;
    }

    // 2. Écrire l'adresse Data Memory (0x929F en Little Endian dans 0x3E/0x3F)
    //    suivie de la donnée (Big Endian dans Data Memory : MSB @ 0x40, LSB @ 0x41)
    uint8_t addr_lsb = (uint8_t)(BQ27220_DM_DESIGN_CAP_ADDR & 0xFFU);
    uint8_t addr_msb = (uint8_t)(BQ27220_DM_DESIGN_CAP_ADDR >> 8);
    uint8_t data_msb = (uint8_t)(design_capacity_mah >> 8);
    uint8_t data_lsb = (uint8_t)(design_capacity_mah & 0xFFU);

    uint8_t mac_payload[4] = { addr_lsb, addr_msb, data_msb, data_lsb };
    if (HAL_I2C_Mem_Write(hi2c, BQ27220_I2C_ADDR, BQ27220_REG_MAC_ADDR, I2C_MEMADD_SIZE_8BIT, mac_payload, 4, BQ27220_I2C_TIMEOUT_MS) != HAL_OK) {
        BQ27220_WriteWord(hi2c, BQ27220_REG_CONTROL, BQ27220_SUBCMD_EXIT_CFGUPDATE);
        return HAL_ERROR;
    }

    // 3. Écrire le checksum (0xFF - somme) en 0x60 et la longueur totale (4 + 2 = 6) en 0x61
    uint8_t sum = (uint8_t)(addr_lsb + addr_msb + data_msb + data_lsb);
    uint8_t commit[2] = { (uint8_t)(0xFFU - sum), 6U };
    if (HAL_I2C_Mem_Write(hi2c, BQ27220_I2C_ADDR, BQ27220_REG_MAC_CHECKSUM, I2C_MEMADD_SIZE_8BIT, commit, 2, BQ27220_I2C_TIMEOUT_MS) != HAL_OK) {
        BQ27220_WriteWord(hi2c, BQ27220_REG_CONTROL, BQ27220_SUBCMD_EXIT_CFGUPDATE);
        return HAL_ERROR;
    }

    HAL_Delay(10);

    // 4. Sortir du mode CFG_UPDATE
    if (BQ27220_WriteWord(hi2c, BQ27220_REG_CONTROL, BQ27220_SUBCMD_EXIT_CFGUPDATE) != HAL_OK) {
        return HAL_ERROR;
    }
    return BQ27220_WaitCfgUpdate(hi2c, false);
}

// Met à jour toutes les mesures principales en une seule passe
HAL_StatusTypeDef BQ27220_Update(I2C_HandleTypeDef *hi2c, BQ27220_Data_t *data) {
    if (hi2c == NULL || data == NULL) {
        return HAL_ERROR;
    }

    uint16_t raw_val = 0;

    // 1. Tension (mV)
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_VOLTAGE, &data->voltage_mv) != HAL_OK) return HAL_ERROR;

    // 2. Courant (mA - valeur signée en complément à 2)
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_CURRENT, &raw_val) != HAL_OK) return HAL_ERROR;
    data->current_ma = (int16_t)raw_val;

    // 3. State of Charge (%)
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_SOC, &data->soc_percent) != HAL_OK) return HAL_ERROR;

    // 4. Capacité restante (mAh)
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_REMAINING_CAP, &data->remaining_cap_mah) != HAL_OK) return HAL_ERROR;

    // 5. Capacité pleine charge & nominale (mAh)
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_FULL_CHARGE_CAP, &data->full_charge_cap_mah) != HAL_OK) return HAL_ERROR;
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_DESIGN_CAP, &data->design_cap_mah) != HAL_OK) return HAL_ERROR;

    // 6. Température (0.1 Kelvin -> Celsius)
    if (BQ27220_ReadWord(hi2c, BQ27220_REG_TEMPERATURE, &raw_val) != HAL_OK) return HAL_ERROR;
    data->temp_celsius = ((float)raw_val * 0.1f) - 273.15f;

    return HAL_OK;
}
