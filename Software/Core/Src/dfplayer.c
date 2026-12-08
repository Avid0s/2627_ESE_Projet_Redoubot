#include "dfplayer.h"

static UART_HandleTypeDef *df_uart;

void DFPlayer_Init(UART_HandleTypeDef *huart) {
    df_uart = huart;
    HAL_Delay(500); // Temps d'initialisation du module au démarrage
    DFPlayer_SendCommand(DF_CMD_RESET, 0x00, 0x00);
    HAL_Delay(1000); // Attente de la lecture de la carte SD
}

void DFPlayer_SendCommand(uint8_t cmd, uint8_t param1, uint8_t param2) {
    uint8_t frame[10];
    uint16_t checksum = 0;

    frame[0] = 0x7E; // Octet de départ
    frame[1] = 0xFF; // Version
    frame[2] = 0x06; // Longueur des données (6 octets)
    frame[3] = cmd;  // Commande
    frame[4] = 0x00; // Feedback (0x00 = pas d'accusé de réception, 0x01 = avec)
    frame[5] = param1; // Paramètre octet haut (MSB)
    frame[6] = param2; // Paramètre octet bas (LSB)

    // Calcul du Checksum : -(Version + Len + Cmd + Feedback + Param1 + Param2)
    for (int i = 1; i < 7; i++) {
        checksum += frame[i];
    }
    checksum = 0 - checksum;

    frame[7] = (uint8_t)(checksum >> 8);   // Checksum MSB
    frame[8] = (uint8_t)(checksum & 0xFF); // Checksum LSB
    frame[9] = 0xEF;                       // Octet de fin

    HAL_UART_Transmit(df_uart, frame, 10, 100);
}

void DFPlayer_SetVolume(uint8_t volume) {
    if (volume > 100) volume = 100;
    DFPlayer_SendCommand(DF_CMD_SET_VOL, 0x00, volume);
}

void DFPlayer_PlayTrack(uint16_t trackNumber) {
    uint8_t msb = (uint8_t)(trackNumber >> 8);
    uint8_t lsb = (uint8_t)(trackNumber & 0xFF);
    DFPlayer_SendCommand(DF_CMD_PLAY_TRACK, msb, lsb);
}

void DFPlayer_PlayFolder(uint8_t folder, uint8_t track) {
    // folder : 01 à 99 | track : 001 à 255
    DFPlayer_SendCommand(DF_CMD_PLAY_FOLDER, folder, track);
}

void DFPlayer_Stop(void) {
    DFPlayer_SendCommand(DF_CMD_STOP, 0x00, 0x00);
}

bool DFPlayer_IsPlaying(void) {
    // La broche BUSY (PB0) est à l'état BAS (GPIO_PIN_RESET) pendant la lecture
    return (HAL_GPIO_ReadPin(GPIO_BUSY_GPIO_Port, GPIO_BUSY_Pin) == GPIO_PIN_RESET);
}
