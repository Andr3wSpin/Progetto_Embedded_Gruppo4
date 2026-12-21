/**
 * @file gamepad.cpp
 * @brief BLE gamepad communication implementation.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "gamepad.h"

#include <Arduino.h>
#include <BLE.h>
#include <string.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

static const char GAMEPAD_NAME[] = "8BitDo Ultimate 2C Wireless";
static const char GAMEPAD_MAC[] = "E4:17:D8:22:7F:81";

static const BLEUUID HID_SERVICE_UUID((uint16_t)0x1812);
static const BLEUUID REPORT_CHAR_UUID((uint16_t)0x2A4D);
static const BLEUUID REPORT_REF_UUID((uint16_t)0x2908);

static constexpr uint8_t INPUT_REPORT_ID = 1U;
static constexpr uint8_t INPUT_REPORT_TYPE = 1U;

static constexpr uint16_t SCAN_INTERVAL = 100U;
static constexpr uint16_t SCAN_WINDOW = 99U;

/**
 * @brief Gamepad connection states.
 */
enum class GamepadState : uint8_t
{
    IDLE,
    SCANNING,
    CONNECTING,
    READY
};

static GamepadState state = GamepadState::IDLE;
static BLEClient client;

/* Address queue */

static QueueHandle_t address_queue;
static StaticQueue_t address_queue_control;
static uint8_t address_queue_storage[sizeof(BTAddress)];

/* Report queue */

static QueueHandle_t report_queue;
static StaticQueue_t report_queue_control;
static uint8_t report_queue_storage[sizeof(GamepadReport)];

/* Disconnection semaphore */

static SemaphoreHandle_t disconnect_sem;
static StaticSemaphore_t disconnect_sem_control;

/* BLE callbacks */

static void on_device_found(BLEAdvertisedDevice device);

static void on_report_received(
    BLERemoteCharacteristic characteristic,
    const uint8_t *data,
    size_t length,
    BLESubscription kind);

static void on_disconnect(
    BLEClient client,
    const BLEConnInfo &info,
    uint8_t reason);

/* Auxiliary functions */

static void start_scan();

static bool connect_gamepad(const BTAddress &address);

static bool subscribe_reports();

/**
 * @brief Identifies the target gamepad during BLE scanning.
 *
 * Stops scanning and transfers the detected address
 * to the application task.
 *
 * @param device Discovered BLE device.
 */
static void on_device_found(BLEAdvertisedDevice device)
{
    if (!device.haveName())
    {
        return;
    }

    if (!device.getName().equalsIgnoreCase(GAMEPAD_NAME))
    {
        return;
    }

    BTAddress address = device.getAddress();

    if (!address.toString().equalsIgnoreCase(GAMEPAD_MAC))
    {
        return;
    }

    BLE.getScan().stop();

    xQueueOverwrite(address_queue, &address);
}

/**
 * @brief Stores the latest received HID input report.
 *
 * @param characteristic Source characteristic.
 * @param data Raw HID report payload.
 * @param length Payload length in bytes.
 * @param kind Subscription type.
 */
static void on_report_received(
    BLERemoteCharacteristic characteristic,
    const uint8_t *data,
    size_t length,
    BLESubscription kind)
{
    if (length != GAMEPAD_MAX_REPORT_SIZE)
    {
        return;
    }

    GamepadReport report;

    report.id = INPUT_REPORT_ID;
    report.length = (uint8_t)length;

    memcpy(report.data, data, length);

    xQueueOverwrite(report_queue, &report);
}

/**
 * @brief Notifies the application task of a BLE disconnection.
 *
 * @param client Disconnected BLE client.
 * @param info Connection information.
 * @param reason Disconnection reason.
 */
static void on_disconnect(
    BLEClient client,
    const BLEConnInfo &info,
    uint8_t reason)
{
    xSemaphoreGive(disconnect_sem);
}

/**
 * @brief Starts scanning for the target gamepad.
 */
static void start_scan()
{
    xQueueReset(address_queue);
    xQueueReset(report_queue);

    BLEScan scan = BLE.getScan();

    scan.setActiveScan(true);
    scan.setInterval(SCAN_INTERVAL);
    scan.setWindow(SCAN_WINDOW);
    scan.setFilterDuplicates(true);

    scan.onResult(on_device_found);

    state = GamepadState::SCANNING;

    scan.start(0);
}

/**
 * @brief Connects to the detected gamepad.
 *
 * Establishes the BLE connection and subscribes to
 * the required HID input report.
 *
 * @param address Gamepad Bluetooth address.
 *
 * @return true if the gamepad is ready, false otherwise.
 */
static bool connect_gamepad(const BTAddress &address)
{
    xQueueReset(report_queue);

    if (!client.connect(address))
    {
        return false;
    }

    if (!subscribe_reports())
    {
        client.disconnect();
        return false;
    }

    return client.isConnected();
}

/**
 * @brief Subscribes to the required HID input report.
 *
 * Identifies the characteristic through its Report
 * Reference descriptor.
 *
 * @return true if the subscription succeeds, false otherwise.
 */
static bool subscribe_reports()
{
    BLERemoteService service = client.getService(HID_SERVICE_UUID);

    if (!service)
    {
        return false;
    }

    auto characteristics = service.getCharacteristics();

    for (auto &chr : characteristics)
    {
        if (chr.getUUID() != REPORT_CHAR_UUID)
        {
            continue;
        }

        if (!chr.canNotify())
        {
            continue;
        }

        BLERemoteDescriptor descriptor =
            chr.getDescriptor(REPORT_REF_UUID);

        if (!descriptor)
        {
            continue;
        }

        String reference = descriptor.readValue();

        if (reference.length() != 2)
        {
            continue;
        }

        uint8_t report_id = (uint8_t)reference[0];
        uint8_t report_type = (uint8_t)reference[1];

        if ((report_id != INPUT_REPORT_ID) ||
            (report_type != INPUT_REPORT_TYPE))
        {
            continue;
        }

        BTStatus status = chr.subscribe(
            BLESubscription::Notify,
            on_report_received);

        if (status)
        {
            return true;
        }
    }

    return false;
}

/**
 * @brief Initializes the gamepad module and starts scanning.
 *
 * @return true if initialization succeeds, false otherwise.
 */
bool gamepad_init()
{
    address_queue = xQueueCreateStatic(
        1,
        sizeof(BTAddress),
        address_queue_storage,
        &address_queue_control);

    report_queue = xQueueCreateStatic(
        1,
        sizeof(GamepadReport),
        report_queue_storage,
        &report_queue_control);

    disconnect_sem = xSemaphoreCreateBinaryStatic(
        &disconnect_sem_control);

    if (!BLE.begin("ESP-C3"))
    {
        return false;
    }

    BLESecurity security = BLE.getSecurity();

    security.setIOCapability(BLEIOCapability::NoInputNoOutput);
    security.setAuthenticationMode(true, false, true);

    client = BLE.createClient();

    if (!client)
    {
        return false;
    }

    client.onDisconnect(on_disconnect);

    start_scan();

    return true;
}

/**
 * @brief Updates the internal gamepad state machine.
 */
void gamepad_update()
{
    switch (state)
    {
    case GamepadState::IDLE:
        break;

    case GamepadState::SCANNING:
    {
        BTAddress address;

        if (xQueueReceive(address_queue, &address, 0) == pdTRUE)
        {
            xSemaphoreTake(disconnect_sem, 0);

            state = GamepadState::CONNECTING;

            if (connect_gamepad(address))
            {
                state = GamepadState::READY;
            }
            else
            {
                start_scan();
            }
        }

        break;
    }

    case GamepadState::CONNECTING:
        break;

    case GamepadState::READY:
        if (xSemaphoreTake(disconnect_sem, 0) == pdTRUE)
        {
            start_scan();
        }

        break;
    }
}

/**
 * @brief Checks whether the gamepad is ready.
 *
 * @return true if the gamepad is ready, false otherwise.
 */
bool gamepad_is_ready()
{
    return state == GamepadState::READY && client.isConnected();
}

/**
 * @brief Retrieves and consumes the latest unread HID report.
 *
 * @param[out] report Destination report structure.
 *
 * @return true if a new report is retrieved, false otherwise.
 */
bool gamepad_get_report(GamepadReport *report)
{
    if ((report == NULL) || (!gamepad_is_ready()))
    {
        return false;
    }

    GamepadReport received_report;

    if (xQueueReceive(report_queue, &received_report, 0) != pdTRUE)
    {
        return false;
    }

    if (!gamepad_is_ready())
    {
        return false;
    }

    *report = received_report;

    return true;
}