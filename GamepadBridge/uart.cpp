/**
 * @file uart.cpp
 * @brief UART communication implementation.
 * SPDX-License-Identifer: GPL-2.0-or-later
 */

#include "uart.h"

#include <driver/uart.h>
#include <string.h>

static constexpr uart_port_t UART_PORT   = UART_NUM_1;
static constexpr int UART_TX_PIN         = 4;
static constexpr int UART_BAUD_RATE      = 115200;
static constexpr int UART_RX_BUFFER_SIZE = 256;

static constexpr uint8_t SOF_1    = 0xAA;
static constexpr uint8_t SOF_2    = 0x55;
static constexpr uint8_t SOF_SIZE = 2U;
static constexpr uint8_t CRC_SIZE = 2U;

static constexpr uint8_t FRAME_SIZE = SOF_SIZE + UART_PAYLOAD_SIZE + CRC_SIZE;

static constexpr uint16_t CRC_POLYNOMIAL    = 0x1021;
static constexpr uint16_t CRC_INITIAL_VALUE = 0xFFFF;

/**
 * @brief Computes the CRC-16/CCITT-FALSE checksum.
 * 
 * @param data Pointer to the input data.
 * @param length Number of bytes to process.
 * 
 * @return Computed 16-bit CRC.
 */
static uint16_t compute_crc(const uint8_t *data, uint8_t length) {
    uint16_t crc = CRC_INITIAL_VALUE;

    for (uint8_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;

        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ CRC_POLYNOMIAL;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc;
}

bool uart_init() {
    uart_config_t config = {};

    config.baud_rate  = UART_BAUD_RATE;
    config.data_bits  = UART_DATA_8_BITS;
    config.parity     = UART_PARITY_DISABLE;
    config.stop_bits  = UART_STOP_BITS_1;
    config.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    if (uart_param_config(UART_PORT, &config) != ESP_OK) {
        return false;
    }

    if (uart_set_pin(UART_PORT,
                    UART_TX_PIN,
                    UART_PIN_NO_CHANGE,
                    UART_PIN_NO_CHANGE,
                    UART_PIN_NO_CHANGE) != ESP_OK) {
        return false;
    }

    if (uart_driver_install(UART_PORT,
                            UART_RX_BUFFER_SIZE,
                            0,
                            0,
                            NULL,
                            0) != ESP_OK) {
        return false;
    }

    return true;
}

bool uart_send(const uint8_t *payload) {
    if (payload == NULL) {
        return false;
    }

    if (uart_wait_tx_done(UART_PORT, 0) != ESP_OK) {
        return false;
    }

    uint8_t frame[FRAME_SIZE];

    frame[0] = SOF_1;
    frame[1] = SOF_2;

    memcpy(&frame[SOF_SIZE], payload, UART_PAYLOAD_SIZE);


    uint16_t crc = compute_crc(payload, UART_PAYLOAD_SIZE);

    frame[FRAME_SIZE - 2] = (uint8_t)(crc >> 8);
    frame[FRAME_SIZE - 1] = (uint8_t)crc;

    int written = uart_tx_chars(UART_PORT, (const char*)frame, FRAME_SIZE);

    return written == FRAME_SIZE;
}