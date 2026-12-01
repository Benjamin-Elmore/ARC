#pragma once
#include "SensorUtils.h"

namespace TemperatureSensor {
    template <std::size_t N>
    void readTemperature(Sensor<N>& sensor, LockGuard& lock) {
        constexpr uint8_t temperatureRegister = 0x00;
        uint8_t temperatureBytes[2]{};
        const esp_err_t readStatus = sensor.readDeviceRegister(
            temperatureRegister, temperatureBytes, sizeof(temperatureBytes), lock);

        if (readStatus != ESP_OK) {
            return;
        }

        const uint16_t highByte = temperatureBytes[0];
        const uint16_t lowByte = temperatureBytes[1];
        const uint16_t rawTemperature = (highByte << 8) | lowByte;
        sensor.setReadings({rawTemperature, 0, 0});
    }

    template <std::size_t N>
    void addTemperatureOffsets(Sensor<N>& sensor) {
        constexpr uint8_t temperatureOffsetRegister = 0x07;
        constexpr uint16_t defaultTemperatureOffset = 0;
        constexpr uint8_t temperaturePacketSection = 0;
        constexpr uint8_t temperatureComponent = 0;
        constexpr auto registerLayout = SensorUtils::OffsetLayout::REG_16_BIT_HIGH_FIRST;

        sensor.appendOffset(
            "offsetTemperature",
            defaultTemperatureOffset,
            temperatureOffsetRegister,
            temperaturePacketSection,
            temperatureComponent,
            registerLayout
        );
    }
}