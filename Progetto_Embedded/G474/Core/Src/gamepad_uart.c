/**
 * @file gamepad_uart.c
 * 
 * @brief Gamepad UART communication implementation
 * 
 * SPDX-License_Identifier: GPL-2.0-or-later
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

#define FRAME_SIZE (SOF_SIZE + GAMEPAD_UART_PAYLOAD_SIZE + CRC_SIZE)

static uint8_t dma_buffer[DMA_BUFFER_SIZE];

static uint16_t read_pos = 0;
static volatile uint8_t rx_pending = 0;

static uint8_t window[FRAME_SIZE];
static uint8_t window_size = 0;

static uint8_t latest_payload[GAMEPAD_UART_PAYLOAD_SIZE];
static uint8_t payload_available = 0;

uint8_t gamepad_uart_init() {
    read_pos = 0;
    rx_pending = 0;
    window_size = 0;
    payload_available = 0;

    return HAL_UARTEx_ReceiveToIdle_DMA(&huart4, dma_buffer, DMA_BUFFER_SIZE) == HAL_OK;
}

static void process_byte(uint8_t byte);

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
 * @brief Validates the CRC of candidate frame.
 * 
 * @return 1 if the CRC is valid, 0 otherwise.
 */
static uint8_t validate_crc() {
    uint16_t received_crc = ((uint16_t)window[FRAME_SIZE - 2] << 8) | window[FRAME_SIZE - 1];

    uint16_t computed_crc = compute_crc(&window[SOF_SIZE], GAMEPAD_UART_PAYLOAD_SIZE);

    return received_crc == computed_crc;
}

void gamepad_uart_update() {
    if (!rx_pending) {
        return;
    }

    rx_pending = 0;

    uint16_t write_pos = DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart4.hdmarx);

    write_pos %= DMA_BUFFER_SIZE;

    while (read_pos != write_pos) {
        process_byte(dma_buffer[read_pos]);

        read_pos = (read_pos + 1) % DMA_BUFFER_SIZE;
    }
}

uint8_t gamepad_uart_get_payload(uint8_t *payload) {
    if ((payload == NULL) || (!payload_available)) {
        return 0;
    }

    memcpy(payload, latest_payload, GAMEPAD_UART_PAYLOAD_SIZE);

    payload_available = 0;

    return 1;
}

/**
 * @brief Signals the availability of new UART data.
 * 
 * @param huart Pointer to the UART handle.
 * @param Size Position reached in the DMA buffer.
 */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    (void)Size;

    if (huart->Instance == UART4) {
        rx_pending = 1;
    }
}

static void process_byte(uint8_t byte) {
    window[window_size++] = byte;

    if (window_size < FRAME_SIZE) {
        return;
    }

    if ((window[0] == SOF_1) && (window[1] == SOF_2)) {
        if (validate_crc()) {
            memcpy(latest_payload, &window[SOF_SIZE], GAMEPAD_UART_PAYLOAD_SIZE);

            payload_available = 1;

            window_size = 0;

            return;
        }
    }

    memmove(window, &window[1], FRAME_SIZE - 1);

    window_size--;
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
