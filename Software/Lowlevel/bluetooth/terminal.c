#include "bluetooth.h"
#include "dfplayer.h"
#include "terminal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void terminal_help(UART_HandleTypeDef *huart)
{
    HM10_SendRaw(huart, "Available commands:\r\n");
    HM10_SendRaw(huart, "AT - Basic handshake\r\n");
    HM10_SendRaw(huart, "AT+VERS? - Firmware version\r\n");
    HM10_SendRaw(huart, "AT+ADDR? - MAC address\r\n");
    HM10_SendRaw(huart, "AT+NAME<name> - Set name\r\n");
    HM10_SendRaw(huart, "PlaySound <id> - Play sound\r\n");
    HM10_SendRaw(huart, "SetVolume <0-30> - Set volume\r\n");
    HM10_SendRaw(huart, "StopSound - Stop sound\r\n");
    HM10_SendRaw(huart, "help - Show this help\r\n");
}

void terminal_commands(UART_HandleTypeDef *huart, const char *cmd)
{
    while (*cmd == ' ') {
        ++cmd;
    }

    size_t cmd_len = strlen(cmd);
    while (cmd_len > 0u &&
           (cmd[cmd_len - 1u] == ' ' ||
            cmd[cmd_len - 1u] == '\r' ||
            cmd[cmd_len - 1u] == '\n')) {
        --cmd_len;
    }

    char normalized[64];
    if (cmd_len >= sizeof(normalized)) {
        cmd_len = sizeof(normalized) - 1u;
    }
    memcpy(normalized, cmd, cmd_len);
    normalized[cmd_len] = '\0';
    cmd = normalized;

    if (strcmp(cmd, "help") == 0) {
        terminal_help(huart);
    } 
    
    else if (strcmp(cmd, "AT") == 0) {
        HM10_SendRaw(huart, "OK\r\n");
    } 
    
    else if (strcmp(cmd, "AT+VERS?") == 0) {
        HM10_SendRaw(huart, "HMSoft V540\r\n");
    } 
    
    else if (strcmp(cmd, "AT+ADDR?") == 0) {
        HM10_SendRaw(huart, "ADDR: 00:11:22:33:44:55\r\n");
    } 
    
    else if (strncmp(cmd, "AT+NAME", 7) == 0) {
        HM10_SendRaw(huart, "OK+Set:STM32_BLE\r\n");
    } 
    
    else if (strncmp(cmd, "PlaySound", 9) == 0) {
        // Example: PlaySound 1
        int sound_id = atoi(cmd + 10); // Extract the sound ID from the command
        char response[50];
        DFPlayer_PlayTrack(sound_id);
        snprintf(response, sizeof(response), "Playing sound ID: %d\r\n", sound_id);
        HM10_SendRaw(huart, response);
    } 
    
    else if (strncmp(cmd, "SetVolume", 9) == 0) {
        // Example: SetVolume 20
        int volume = atoi(cmd + 10); // Extract the volume level from the command
        char response[50];
        DFPlayer_SetVolume(volume);
        snprintf(response, sizeof(response), "Volume set to: %d\r\n", volume);
        HM10_SendRaw(huart, response);
    } 
    
    else if (strcmp(cmd, "StopSound") == 0) {
        DFPlayer_Stop();
        HM10_SendRaw(huart, "Sound stopped\r\n");
    } 

    
    
    
    else {
        HM10_SendRaw(huart, "ERROR\r\n");
    }
}