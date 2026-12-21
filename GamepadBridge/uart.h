/**
 * @file uart.h
 * @brief Public interface for UART communication.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef UART_H
#define UART_H

#include <stdint.h>

#define UART_PAYLOAD_SIZE 10U

/**
 * @brief Initializes the UART communication module.
 * 
 * @return true if initalization succeeds, false otherwise.
 */
bool uart_init();

/**
 * @brief Builds and transmits a UART frame.
 * 
 * @param payload Pointer to the 10-byte payload.
 * 
 * @return true if the entire frame is accepted
 *         by the TX FIFO, false otherwise.
 */
bool uart_send(const uint8_t *payload);

#endif /* UART_H */