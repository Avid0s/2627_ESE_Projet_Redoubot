#ifndef HM10_TEST_H
#define HM10_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief  Runs a diagnostic sequence on the HM-10 module:
 *         1. Checks basic AT communication ("AT" -> "OK")
 *         2. Queries firmware version ("AT+VERS?")
 *         3. Queries MAC address ("AT+ADDR?")
 *         4. Sets device name to "STM32_BLE" ("AT+NAMESTM32_BLE")
 * @param  huart Pointer to the UART handle (e.g., &huart3)
 * @retval true if module responded to AT commands, false otherwise
 */
bool HM10_RunDiagnostic(UART_HandleTypeDef *huart);

/**
 * @brief  Sends a raw AT command and reads the response into a buffer.
 * @note   HM-10 does NOT require \r\n at the end of AT commands (unlike HC-05).
 * @param  huart       Pointer to UART handle
 * @param  cmd         Null-terminated AT command string (e.g., "AT")
 * @param  rx_buf      Buffer to store the module's response
 * @param  rx_buf_size Size of rx_buf in bytes
 * @param  timeout_ms  Maximum time to wait for response
 * @retval Number of bytes received
 */
uint16_t HM10_SendCommand(UART_HandleTypeDef *huart, const char *cmd, 
                          char *rx_buf, uint16_t rx_buf_size, uint32_t timeout_ms);

/**
 * @brief  Blocking echo loop for testing wireless data transmission.
 *         Any string received from a connected phone is echoed back with a prefix.
 * @param  huart Pointer to UART handle
 */
void HM10_EchoLoop(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* HM10_TEST_H */
