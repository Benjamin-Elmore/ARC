#include "RS485Instance.h"
#include "I2CBusInstance.h"
#include "esp_log.h"

namespace {
    constexpr const char* TAG = "ARC";
    constexpr uint8_t TMP117_ADDRESS = 0x48;
    constexpr uint8_t TEMP1_ID = 2;
    constexpr uint8_t TEMP2_ID = 3;
    constexpr uint8_t TEMP3_ID = 4;
    constexpr uint8_t TEMP1_MUX_CHANNEL = 3;   // 0x70, channel 3
    constexpr uint8_t TEMP2_MUX_CHANNEL = 4;   // 0x70, channel 4
    constexpr uint8_t TEMP3_MUX_CHANNEL = 11;  // 0x71, channel 3

    constexpr uint8_t OTOS_ADDRESS = 0x17;
    constexpr uint8_t OPTICAL1_ID = 5;
    constexpr uint8_t OPTICAL2_ID = 6;
    constexpr uint8_t OPTICAL1_MUX_CHANNEL = 0; // 0x70, channel 0
    constexpr uint8_t OPTICAL2_MUX_CHANNEL = 1; // 0x70, channel 1
}

extern "C" void app_main()
{
    RS485ARSENAL::createRS485Instance();
    RS485ARSENAL::BaseRS485Instance->setSerialMonitoring(true);

    I2CARSENAL::createI2CInstances();
    auto& sensorBus = *I2CARSENAL::multiplexerBus;
    constexpr auto temperature = SensorUtils::SensorConfig::TEMPERATURE;
    static Sensor<2> temp1(
        "temp1", sensorBus, TMP117_ADDRESS, TEMP1_ID, false, temperature, TEMP1_MUX_CHANNEL);
    static Sensor<2> temp2(
        "temp2", sensorBus, TMP117_ADDRESS, TEMP2_ID, false, temperature, TEMP2_MUX_CHANNEL);
    static Sensor<2> temp3(
        "temp3", sensorBus, TMP117_ADDRESS, TEMP3_ID, false, temperature, TEMP3_MUX_CHANNEL);

    constexpr auto optical = SensorUtils::SensorConfig::OPTICAL;
    static Sensor<2> optical1(
        "optical1", sensorBus, OTOS_ADDRESS, OPTICAL1_ID, false, optical, OPTICAL1_MUX_CHANNEL);
    static Sensor<2> optical2(
        "optical2", sensorBus, OTOS_ADDRESS, OPTICAL2_ID, false, optical, OPTICAL2_MUX_CHANNEL);

    // Optical first: IMU calibration holds the bus lock (~0.6 s each),
    // so run it before any temp sensor task is started. Keep the robot still.
    for (auto* sensor : {&optical1, &optical2, &temp1, &temp2, &temp3}) {
        const auto status = sensor->setup();
        if (status != SensorUtils::SENSOR_OK) {
            ESP_LOGE(TAG, "%s setup failed: %s", sensor->getName().data(),
                     SensorUtils::sensor_status_str(status));
            continue;
        }
        ESP_LOGI(TAG, "%s registered as RS485 sensor ID %u", sensor->getName().data(),
                 static_cast<unsigned>(sensor->getID()));
    }

    ESP_ERROR_CHECK(RS485ARSENAL::startRS485ARSENAL());
    ESP_LOGI(TAG, "Arsenal RS485 listening on UART%d at %d baud (TX=%d RX=%d RTS=%d)",
             RS485_COMM_UART, BAUD_RATE, UART_TX_PIN, UART_RX_PIN, UART_RTS_PIN);
}
