#ifndef FUEL_GAUGE_H
#define FUEL_GAUGE_H

#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

// Adresse I2C 7-bit (0x55) décalée pour la HAL STM32
#define BQ27220_I2C_ADDR            (0x55U << 1)

// Registres des commandes standards (Standard Commands - SLUUBD4)
#define BQ27220_REG_CONTROL         0x00U
#define BQ27220_REG_TEMPERATURE     0x06U // Unité : 0.1 K
#define BQ27220_REG_VOLTAGE         0x08U // Unité : mV
#define BQ27220_REG_BATTERY_STATUS  0x0AU // Flags d'état
#define BQ27220_REG_CURRENT         0x0CU // Unité : mA (signé, <0 = décharge, >0 = charge)
#define BQ27220_REG_REMAINING_CAP   0x10U // Unité : mAh
#define BQ27220_REG_FULL_CHARGE_CAP 0x12U // Unité : mAh
#define BQ27220_REG_SOC             0x2CU // State of Charge (%)
#define BQ27220_REG_OP_STATUS       0x3AU // OperationStatus()
#define BQ27220_REG_DESIGN_CAP      0x3CU // DesignCapacity() en mAh

// Registres Manufacturer Access Control (MAC) / Data Memory
#define BQ27220_REG_MAC_ADDR        0x3EU // Adresse MAC / Data Memory (LSB @ 0x3E, MSB @ 0x3F)
#define BQ27220_REG_MAC_DATA        0x40U // Buffer MACData() (32 octets : 0x40..0x5F)
#define BQ27220_REG_MAC_CHECKSUM    0x60U // MACDataSum()
#define BQ27220_REG_MAC_LEN         0x61U // MACDataLen()

// Sous-commandes Control() utiles
#define BQ27220_SUBCMD_DEVICE_TYPE    0x0001U // DEVICE_NUMBER -> retourne 0x0220 dans MACData (0x40)
#define BQ27220_SUBCMD_SET_CFGUPDATE  0x0090U // Entrée en mode CFG_UPDATE
#define BQ27220_SUBCMD_EXIT_CFGUPDATE 0x0092U // Sortie du mode CFG_UPDATE

// Clés de sécurité par défaut (SLUUBD4)
#define BQ27220_UNSEAL_KEY1         0x0414U
#define BQ27220_UNSEAL_KEY2         0x3672U
#define BQ27220_FULL_ACCESS_KEY     0xFFFFU

// Bits de OperationStatus() (0x3A / 0x3B)
#define BQ27220_OP_STAT_SEC_MASK    0x0006U // SEC[1:0] : 11=Sealed, 10=Unsealed, 00=Full Access
#define BQ27220_OP_STAT_SEC_SEALED  0x0006U
#define BQ27220_OP_STAT_CFGUPDATE   0x0400U // Bit 10 (bit 2 de 0x3B)

// Adresses Data Memory
#define BQ27220_DM_DESIGN_CAP_ADDR  0x929FU // Design Capacity (2 octets, Big-Endian)

// Valeur attendue pour DEVICE_NUMBER
#define BQ27220_DEVICE_ID           0x0220U

// Structure regroupant l'état de la batterie
typedef struct {
    uint16_t voltage_mv;        // Tension batterie en mV
    int16_t  current_ma;        // Courant instantané en mA (<0 = décharge, >0 = charge)
    uint16_t soc_percent;       // Pourcentage de charge (0 à 100%)
    uint16_t remaining_cap_mah; // Capacité restante en mAh
    uint16_t full_charge_cap_mah; // Capacité à pleine charge en mAh
    uint16_t design_cap_mah;    // Capacité nominale configurée en mAh
    float    temp_celsius;      // Température interne en °C
    bool     is_present;        // True si le composant répond sur le bus I2C
} BQ27220_Data_t;

// Prototypes des fonctions
HAL_StatusTypeDef BQ27220_Init(I2C_HandleTypeDef *hi2c, BQ27220_Data_t *data, uint16_t design_capacity_mah);
HAL_StatusTypeDef BQ27220_Update(I2C_HandleTypeDef *hi2c, BQ27220_Data_t *data);
HAL_StatusTypeDef BQ27220_GetDeviceID(I2C_HandleTypeDef *hi2c, uint16_t *device_id);
HAL_StatusTypeDef BQ27220_SetDesignCapacity(I2C_HandleTypeDef *hi2c, uint16_t design_capacity_mah);

#endif // FUEL_GAUGE_H