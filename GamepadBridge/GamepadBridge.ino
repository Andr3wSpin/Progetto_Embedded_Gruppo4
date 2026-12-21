/**
 * @file GamepadBridge.ino
 * @brief Main application for the BLE gamepad bridge.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <Arduino.h>
#include "gamepad.h"
#include "uart.h"

static bool previous_ready = false;

/**
 * @brief Initializes the application.
 */
void setup()
{
    Serial.begin(115200);

    Serial.println("ESP Start.");

    if (!uart_init()) {
        Serial.println("UART module initialization failed.");

        while (true) {
            delay(1000);
        }
    }

    if (!gamepad_init())
    {
        Serial.println("Gamepad module initialization failed.");

        while (true)
        {
            delay(1000);
        }
    }
}

/**
 * @brief Executes the main application loop.
 */
void loop()
{
    gamepad_update();

    bool ready = gamepad_is_ready();

    if (ready != previous_ready)
    {
        if (ready)
        {
            Serial.println("Gamepad ready.");
        }
        else
        {
            Serial.println("Gamepad disconnected.");
        }

        previous_ready = ready;
    }

    GamepadReport report;

    if (gamepad_get_report(&report)) {
        bool sent = uart_send(report.data);


        Serial.print(sent ? "Frame accepted: " : "Frame discarded: ");

        for (uint8_t i = 0; i < report.length; i++)
        {
            Serial.printf("%02X ", report.data[i]);
        }

        Serial.println();
    }

    delay(1);
}