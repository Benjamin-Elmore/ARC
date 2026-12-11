#include "RS485Instance.h"
#include "I2CBusInstance.h"
#include "esp_log.h"

namespace {
    constexpr const char* TAG = "ARC";

    // Sensor slot wiring. The comm protocol cannot carry the I2C address, ID or
    // mux channel, so they stay here. The sensor type, offsets and reboots come
    // over RS485 (ResetStart / ResetContinue / ResetEnd / Reboot).
    constexpr uint8_t SENSOR1_ID = 1;
    // Sensor channel = mux index * 8 + channel: 0x70 ch N is N, 0x71 ch N is 8 + N.
    constexpr uint8_t SENSOR1_MUX_CHANNEL = 10; // 0x71, channel 2 (where the I2C scan found the OTOS)
    constexpr uint8_t SENSOR1_ADDRESS = 0x17;   // OTOS I2C address
}

extern "C" void app_main()
{
    RS485ARSENAL::createRS485Instance();
    RS485ARSENAL::BaseRS485Instance->setSerialMonitoring(true);

    I2CARSENAL::createI2CInstances();

    // No sensor type here: the type is set over RS485 with ResetStart.
    static Sensor<2> sensor1(
        "sensor1", *I2CARSENAL::multiplexerBus, SENSOR1_ADDRESS, SENSOR1_ID,
        false, SensorUtils::SensorConfig::NONE, SENSOR1_MUX_CHANNEL);

    // setup() registers the sensor with RS485, adds it to the I2C bus and starts
    // its task. The type's own setup (OTOS calibration) runs when ResetStart arrives.
    const auto status = sensor1.setup();
    ESP_LOGI(TAG, "sensor1 (RS485 ID %u, mux channel %u) setup: %s",
             SENSOR1_ID, SENSOR1_MUX_CHANNEL, SensorUtils::sensor_status_str(status));

    ESP_ERROR_CHECK(RS485ARSENAL::startRS485ARSENAL());
    ESP_LOGI(TAG, "Arsenal RS485 listening on UART%d at %d baud (TX=%d RX=%d RTS=%d)",
             RS485_COMM_UART, BAUD_RATE, UART_TX_PIN, UART_RX_PIN, UART_RTS_PIN);

    // Optical monitor: print sensor1's latest reading four times a second.
    // This is the same data ARC puts in its read replies (0x82). "valid=no" is
    // what the V5 shows as "no valid reading". Raw OTOS registers are signed
    // 16-bit: 10000/32768 mm per count for X/Y, 180/32768 deg per count for H.
    for (;;) {
        Vec3<uint16_t> reading{};
        const bool valid = sensor1.getReadings(reading);
        const auto type = static_cast<unsigned>(sensor1.getSensorType());
        const char* sensorStatus = SensorUtils::sensor_status_str(sensor1.getStatus());

        if (valid) {
            const double x = static_cast<int16_t>(reading.x) * (10000.0 / 32768.0);
            const double y = static_cast<int16_t>(reading.y) * (10000.0 / 32768.0);
            const double h = static_cast<int16_t>(reading.z) * (180.0 / 32768.0);
            printf("OPTICAL ID %u type %u status %s valid=yes | X %.1f mm Y %.1f mm H %.2f deg | raw %04X %04X %04X\n",
                   SENSOR1_ID, type, sensorStatus, x, y, h, reading.x, reading.y, reading.z);
        } else {
            printf("OPTICAL ID %u type %u status %s valid=no | no reading stored (read not run yet or last I2C read failed)\n",
                   SENSOR1_ID, type, sensorStatus);
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}
