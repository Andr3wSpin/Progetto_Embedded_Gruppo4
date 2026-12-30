/**
 * @file gamepad_uart.c
 * 
 * @brief Gamepad UART communication implementation.
 * 
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "gamepad_uart.h"
#include "usart.h"
#include <string.h>

#define DMA_BUFFER_SIZE 64U

#define SOF_1    0xAAU
#define SOF_2    0x55U
#define SOF_SIZE 2U

#define CRC_SIZE          2U
#define CRC_POLYNOMIAL    0x1021U
#define CRC_INITIAL_VALUE 0xFFFFU

#define FRAME_BODY_SIZE (GAMEPAD_UART_PAYLOAD_SIZE + CRC_SIZE)
#define FRAME_SIZE      (SOF_SIZE + FRAME_BODY_SIZE)

static uint8_t dma_buffer[DMA_BUFFER_SIZE];


static volatile uint8_t rx_pending = 0;
static volatile uint8_t error_pending = 0;

static uint8_t frame_body[FRAME_BODY_SIZE];

static uint8_t latest_payload[GAMEPAD_UART_PAYLOAD_SIZE];
static uint8_t payload_available = 0;

static volatile uint32_t produced_count = 0;
static uint32_t consumed_count = 0;

/**
 * @brief Computes the CRC-16/CCITT-FALSE checksum.
 * 
 * @param data Pointer to the input data.
 * @param length Number of bytes to process.
 * 
 * @return Computed 16-bit CRC.
 */
static uint16_t compute_crc(const uint8_t *data, uint8_t length);

/**
 * @brief Validates the CRC of the candidate frame.
 * 
 * @return 1 if the CRC is valid, 0 otherwise.
 */
static uint8_t validate_crc();

/**
 * @brief Restarts UART reception after a communication error.
 *
 * @return 1 if reception is successfully restarted, 0 otherwise.
 */
static uint8_t restart_reception();

/**
* @brief Retrieves a consistent snapshot of the producer count.
*
* @return Total number of bytes received by DMA.
*/
static uint32_t get_produced_count();

/**
 * @brief Discards pending UART data and invalidates the unread payload.
 * 
 * @param producer_count Current producer count.
 */
static void discard_pending_data(uint32_t producer_count);

uint8_t gamepad_uart_init() {
    rx_pending = 0;
    error_pending = 0;

    produced_count = 0;
    consumed_count = 0;

    payload_available = 0;

    return HAL_UARTEx_ReceiveToIdle_DMA(&huart4, dma_buffer, DMA_BUFFER_SIZE) == HAL_OK;
}

void gamepad_uart_update() {
    if (error_pending) {
        payload_available = 0;

        if (!restart_reception()) {
            error_pending = 1;
        }

        return;
    }

    if (!rx_pending) {
        return;
    }

    rx_pending = 0;

    uint32_t produced_snapshot = get_produced_count();

    if (error_pending) {
        payload_available = 0;

        return;
    }

    if ((produced_snapshot - consumed_count) >= DMA_BUFFER_SIZE) {
        discard_pending_data(produced_snapshot);

        return;
    }

    const volatile uint8_t *buffer = dma_buffer;

    while ((consumed_count != produced_snapshot) && (!error_pending)) {
        uint32_t available = produced_snapshot - consumed_count;
        uint32_t advance = 0;

        /* Search for the start of frame */
        if (buffer[consumed_count % DMA_BUFFER_SIZE] != SOF_1) {
            advance = 1;
        } else if (available < SOF_SIZE) {
            break;
        } else if (buffer[(consumed_count + 1) % DMA_BUFFER_SIZE] != SOF_2) {
            advance = 1;
        } else if (available < FRAME_SIZE) {
            break;
        } else {
            /* Copy the payload and CRC into the private buffer */
            for (uint32_t i = 0; i < FRAME_BODY_SIZE; i++) {
                frame_body[i] = buffer[(consumed_count + SOF_SIZE + i) % DMA_BUFFER_SIZE];
            }
        }

        /* Check whether the acquired data has been overwritten */
        uint32_t current_producer = get_produced_count();

        if (error_pending) {
            payload_available = 0;

            return;
        }

        if ((current_producer - consumed_count) >= DMA_BUFFER_SIZE){
            discard_pending_data(current_producer);

            return;
        }

        if (advance == 0) {
            if (validate_crc()) {
                memcpy(latest_payload, frame_body, GAMEPAD_UART_PAYLOAD_SIZE);

                payload_available = 1;
                advance = FRAME_SIZE;
            } else {
                advance = 1;
            }
        }

        consumed_count += advance;
    }

    if (error_pending) {
        payload_available = 0;
    }
}

uint8_t gamepad_uart_get_payload(uint8_t *payload) {
    if ((payload == NULL) || (!payload_available) || error_pending) {
        return 0;
    }

    memcpy(payload, latest_payload, GAMEPAD_UART_PAYLOAD_SIZE);

    payload_available = 0;

    return 1;
}

static uint16_t compute_crc(const uint8_t *data, uint8_t length) {
    uint16_t crc = CRC_INITIAL_VALUE;

    for (uint8_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;

        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x8000U) {
                crc = (crc << 1) ^ CRC_POLYNOMIAL;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc;
}

static uint8_t validate_crc() {
    uint16_t received_crc = ((uint16_t)frame_body[GAMEPAD_UART_PAYLOAD_SIZE] << 8) | frame_body[GAMEPAD_UART_PAYLOAD_SIZE + 1];

    uint16_t computed_crc = compute_crc(frame_body, GAMEPAD_UART_PAYLOAD_SIZE);

    return received_crc == computed_crc;
}

static uint8_t restart_reception() {
    if (HAL_UART_AbortReceive(&huart4) != HAL_OK) {
        return 0;
    }

    return gamepad_uart_init();
}

static uint32_t get_produced_count() {
    uint32_t count;
    uint32_t write_pos;

    do {
        count = produced_count;

        write_pos = DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart4.hdmarx);
    } while (count != produced_count);

    return count + (write_pos + DMA_BUFFER_SIZE - (count % DMA_BUFFER_SIZE)) % DMA_BUFFER_SIZE;
}

static void discard_pending_data(uint32_t producer_count) {
    consumed_count = producer_count;
    payload_available = 0;
}

/**
 * @brief Signals the availability of new UART data.
 *
 * @param huart Pointer to the UART handle.
 * @param Size Position reached in the DMA buffer.
 */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    (void)Size;

    if (huart->Instance == UART4) {
        uint16_t write_pos = DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx);

        write_pos %= DMA_BUFFER_SIZE;

        uint16_t last_pos = produced_count % DMA_BUFFER_SIZE;

        uint16_t received_bytes = (write_pos + DMA_BUFFER_SIZE - last_pos) % DMA_BUFFER_SIZE;

        produced_count += received_bytes;

        rx_pending = 1;
    }
}

/**
 * @brief Signals a UART communication error.
 *
 * @param huart Pointer to the UART handle
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == UART4) {
        error_pending = 1;
    }
}
