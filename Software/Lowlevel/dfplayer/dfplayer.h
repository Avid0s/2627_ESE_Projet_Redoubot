#ifndef INC_DFPLAYER_H_
#define INC_DFPLAYER_H_

#include "main.h"
#include <stdbool.h>

// Commandes principales du DFPlayer Mini
#define DF_CMD_NEXT          0x01
#define DF_CMD_PREV          0x02
#define DF_CMD_PLAY_TRACK    0x03 // Joue le fichier par index (1 à 3000)
#define DF_CMD_VOL_UP        0x04
#define DF_CMD_VOL_DOWN      0x05
#define DF_CMD_SET_VOL       0x06 // Volume de 0 à 30
#define DF_CMD_PLAY_FOLDER   0x0F // Joue le fichier Y dans le dossier X
#define DF_CMD_STOP          0x16
#define DF_CMD_RESET         0x0C
#define DF_CMD_PLAY          0x0D
#define DF_CMD_PAUSE         0x0E

void DFPlayer_Init(UART_HandleTypeDef *huart);
void DFPlayer_Reset(void);
void DFPlayer_SendCommand(uint8_t cmd, uint8_t param1, uint8_t param2);
void DFPlayer_SetVolume(uint8_t volume);
void DFPlayer_PlayTrack(uint16_t trackNumber);
void DFPlayer_PlayFolder(uint8_t folder, uint8_t track);
void DFPlayer_Stop(void);
bool DFPlayer_IsPlaying(void);

#endif /* INC_DFPLAYER_H_ */
