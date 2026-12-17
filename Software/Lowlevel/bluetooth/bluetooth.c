#include "bluetooth.h"
#include "terminal.h"
#include <string.h>
#include <stdio.h>

uint16_t HM10_SendCommand(UART_HandleTypeDef *huart, const char *cmd, 
                          char *rx_buf, uint16_t rx_buf_size, uint32_t timeout_ms)
{
    if (huart == NULL || cmd == NULL || rx_buf == NULL || rx_buf_size == 0) {
        return 0;
    }

    memset(rx_buf, 0, rx_buf_size);

    /* Flush any stale unread bytes in the UART RX register */
    __HAL_UART_FLUSH_DRREGISTER(huart);

    /* Transmit AT command */
    if (HAL_UART_Transmit(huart, (uint8_t *)cmd, strlen(cmd), 100) != HAL_OK) {
        return 0;
    }

    /* 
     * Receive until idle timeout using HAL_UARTEx_ReceiveToIdle.
     * HM-10 responses have variable lengths and no guaranteed terminator.
     */
    uint16_t rx_len = 0;
    HAL_UARTEx_ReceiveToIdle(huart, (uint8_t *)rx_buf, rx_buf_size - 1, &rx_len, timeout_ms);
    
    rx_buf[rx_len] = '\0';
    return rx_len;
}

bool HM10_RunDiagnostic(UART_HandleTypeDef *huart)
{
    char resp[64];

    /* 1. Basic Handshake */
    uint16_t len = HM10_SendCommand(huart, "AT", resp, sizeof(resp), 500);
    printf("[HM10] AT len=%d, resp='%s'\r\n", len, resp);
    if (len == 0 || strstr(resp, "OK") == NULL) {
        /* 
         * Failed: Check baud rate (default is 9600, clones sometimes use 115200),
         * TX/RX crossover, or ensure the module is NOT currently paired/connected.
         */
        return false;
    }

    /* 2. Query Firmware Version */
    HM10_SendCommand(huart, "AT+VERS?", resp, sizeof(resp), 500);
    printf("[HM10] AT len=%d, resp='%s'\r\n", len, resp);
    /* Put a debugger breakpoint here or print `resp` via SWO/VCP */

    /* 3. Query MAC Address */
    HM10_SendCommand(huart, "AT+ADDR?", resp, sizeof(resp), 500);
    printf("[HM10] AT len=%d, resp='%s'\r\n", len, resp);

    /* 4. Set Advertised BLE Name */
    HM10_SendCommand(huart, "AT+NAMESTM32_BLE", resp, sizeof(resp), 500);
    printf("[HM10] AT len=%d, resp='%s'\r\n", len, resp);

    /* 5. Reset module so new name takes effect */
    HM10_SendCommand(huart, "AT+RESET", resp, sizeof(resp), 500);
    printf("[HM10] AT len=%d, resp='%s'\r\n", len, resp);

    HM10_SendCommand(huart, "AT+NAME?", resp, sizeof(resp), 500);
    printf("[HM10] AT len=%d, resp='%s'\r\n", len, resp);

    HAL_Delay(500);

    return true;
}

void HM10_EchoLoop(UART_HandleTypeDef *huart)
{
    uint8_t rx_buffer[64];
    char tx_buffer[80];
    uint16_t rx_len = 0;

    printf("[HM10] Entering echo loop. Waiting for BLE messages...\r\n");

    while (1) {
        memset(rx_buffer, 0, sizeof(rx_buffer));

        /* Wait up to 1 second for incoming BLE data from connected central */
        if (HAL_UARTEx_ReceiveToIdle(huart, rx_buffer, sizeof(rx_buffer) - 1, &rx_len, 1000) == HAL_OK) {
            if (rx_len > 0) {
                rx_buffer[rx_len] = '\0';
                printf("[HM10 RX] %s\r\n", (char *)rx_buffer);
                int tx_len = snprintf(tx_buffer, sizeof(tx_buffer), "STM32 Echo: %s\r\n", (char *)rx_buffer);
                HAL_UART_Transmit(huart, (uint8_t *)tx_buffer, (uint16_t)tx_len, 100);
            }
        }
    }
}

void HM10_Reception(UART_HandleTypeDef *huart)
{
    uint8_t rx_buffer[64];
    uint16_t rx_len = 0;

    memset(rx_buffer, 0, sizeof(rx_buffer));

    /* Wait up to 1 second for incoming BLE data from connected central */
    HAL_StatusTypeDef status =
        HAL_UARTEx_ReceiveToIdle(huart, rx_buffer, sizeof(rx_buffer) - 1, &rx_len, 100);

    if (status == HAL_OK && rx_len > 0) {
        rx_buffer[rx_len] = '\0';

        char *line = (char *)rx_buffer;
        while (line != NULL && *line != '\0') {
            char *separator = strpbrk(line, "\r\n");
            if (separator != NULL) {
                *separator = '\0';
            }

            while (*line == ' ') {
                ++line;
            }
            if (*line != '\0') {
                printf("[HM10 RX] %s\r\n", line);
                terminal_commands(huart, line);
            }

            if (separator == NULL) {
                break;
            }
            line = separator + 1;
            while (*line == '\r' || *line == '\n') {
                ++line;
            }
        }
    } else if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(huart);
    }
}

void HM10_SendRaw(UART_HandleTypeDef *huart, const char *msg)
{
    if (huart == NULL || msg == NULL) {
        return;
    }

    size_t len = strlen(msg);
    size_t offset = 0u;
    while (offset < len) {
        size_t chunk = len - offset;
        if (chunk > 20u) {
            chunk = 20u;
        }
        HAL_UART_Transmit(huart, (uint8_t *)(msg + offset), (uint16_t)chunk, 100);
        offset += chunk;
        HAL_Delay(20);
    }
}
