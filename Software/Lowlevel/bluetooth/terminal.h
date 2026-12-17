#ifndef TERMINAL_H
#define TERMINAL_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

void terminal_help(UART_HandleTypeDef *huart);
void terminal_commands(UART_HandleTypeDef *huart, const char *cmd);

#ifdef __cplusplus
}
#endif

#endif // TERMINAL_H
