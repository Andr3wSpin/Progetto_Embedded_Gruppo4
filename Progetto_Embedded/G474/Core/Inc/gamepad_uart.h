/**
 * @file gamepad_uart.h
 *
 * @brief Public interface for gamepad UART communication.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef GAMEPAD_UART_H_
#define GAMEPAD_UART_H_

#include <stdint.h>

#define GAMEPAD_UART_PAYLOAD_SIZE 10U

/**
 * @brief Initializes the UART reception in circular DMA mode.
 *
 * @return 1 if initialization succeeds, 0 otherwise.
 */
uint8_t gamepad_uart_init();

/**
 * @brief Processes received UART data and validates frames.
 */
void gamepad_uart_update();

/**
 * @brief Retrieves the latest unread valid payload.
 *
 * @param payload Pointer to a buffer of at least
 *                GAMEPAD_UART_PAYLOAD_SIZE bytes
 * 
 * @return 1 if a new valid payload is available, 0 otherwise.
 * 
 * @note A successfully retrieved payload is marked as read.
 *       The destination buffer remains unchanged on failure.
 */
uint8_t gamepad_uart_get_payload(uint8_t *payload);

#endif /* GAMEPAD_UART_H_ */
