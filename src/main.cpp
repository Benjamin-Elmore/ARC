#include "RS485Instance.h"
#include "I2CBusInstance.h"
#include "esp_log.h"

namespace {
    constexpr const char* TAG = "ARC";

    // Sensor slot wiring. The comm protocol cannot carry the I2C address, ID or
    // mux channel, so they stay here. The sensor type, offsets and reboots come
    // over RS485 (ResetStart / ResetContinue / ResetEnd / Reboot).
    // Sensor channel = mux index * 8 + channel: 0x70 ch N is N, 0x71 ch N is 8 + N.
    // IDs must match arc::kOpticalIds in V5PacketSender include/arc_packet.hpp.
    // IDs 2, 3, 4 stay reserved for the TMP117 temperature sensors.
    constexpr uint8_t OTOS_ADDRESS = 0x17;      // OTOS I2C address (both sensors)

    constexpr uint8_t OPTICAL1_ID = 1;
    constexpr uint8_t OPTICAL1_MUX_CHANNEL = 0; // 0x70, channel 0

    constexpr uint8_t OPTICAL2_ID = 5;
    constexpr uint8_t OPTICAL2_MUX_CHANNEL = 7; // 0x70, channel 7

    template <std::size_t N>
    void logSetup(Sensor<N>& sensor, uint8_t id, uint8_t muxChannel, SensorUtils::sensor_status_t status) {
        ESP_LOGI(TAG, "%s (RS485 ID %u, mux 0x%02X ch %u) setup: %s",
                 sensor.getName().data(), id, 0x70 + muxChannel / 8, muxChannel % 8,
                 SensorUtils::sensor_status_str(status));
    }

    // Print one optical's latest reading. This is the same data ARC puts in its
    // read replies (0x82). "valid=no" is what the V5 shows as "no valid reading".
    // Raw OTOS registers are signed 16-bit: 10000/32768 mm per count for X/Y,
    // 180/32768 deg per count for H.
    template <std::size_t N>
    void printOptical(Sensor<N>& sensor, uint8_t id) {
        Vec3<uint16_t> reading{};
        const bool valid = sensor.getReadings(reading);
        const auto type = static_cast<unsigned>(sensor.getSensorType());
        const char* sensorStatus = SensorUtils::sensor_status_str(sensor.getStatus());

        if (valid) {
            const double x = static_cast<int16_t>(reading.x) * (10000.0 / 32768.0);
            const double y = static_cast<int16_t>(reading.y) * (10000.0 / 32768.0);
            const double h = static_cast<int16_t>(reading.z) * (180.0 / 32768.0);
            printf("OPTICAL ID %u type %u status %s valid=yes | X %.1f mm Y %.1f mm H %.2f deg | raw %04X %04X %04X\n",
                   id, type, sensorStatus, x, y, h, reading.x, reading.y, reading.z);
        } else {
            printf("OPTICAL ID %u type %u status %s valid=no | no reading stored (read not run yet or last I2C read failed)\n",
                   id, type, sensorStatus);
        }
    }
}

extern "C" void app_main()
{
    RS485ARSENAL::createRS485Instance();
    RS485ARSENAL::BaseRS485Instance->setSerialMonitoring(true);

    I2CARSENAL::createI2CInstances();

    // No sensor type here: the type is set over RS485 with ResetStart.
    static Sensor<2> optical1(
        "optical1", *I2CARSENAL::multiplexerBus, OTOS_ADDRESS, OPTICAL1_ID,
        false, SensorUtils::SensorConfig::NONE, OPTICAL1_MUX_CHANNEL);
    static Sensor<2> optical2(
        "optical2", *I2CARSENAL::multiplexerBus, OTOS_ADDRESS, OPTICAL2_ID,
        false, SensorUtils::SensorConfig::NONE, OPTICAL2_MUX_CHANNEL);

    // setup() registers each sensor with RS485, adds it to the I2C bus and starts
    // its task. The type's own setup (OTOS calibration) runs when ResetStart arrives.
    logSetup(optical1, OPTICAL1_ID, OPTICAL1_MUX_CHANNEL, optical1.setup());
    logSetup(optical2, OPTICAL2_ID, OPTICAL2_MUX_CHANNEL, optical2.setup());

    ESP_ERROR_CHECK(RS485ARSENAL::startRS485ARSENAL());
    ESP_LOGI(TAG, "Arsenal RS485 listening on UART%d at %d baud (TX=%d RX=%d RTS=%d)",
             RS485_COMM_UART, BAUD_RATE, UART_TX_PIN, UART_RX_PIN, UART_RTS_PIN);

    // Optical monitor: print both sensors' latest readings four times a second.
    for (;;) {
        printOptical(optical1, OPTICAL1_ID);
        printOptical(optical2, OPTICAL2_ID);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}
