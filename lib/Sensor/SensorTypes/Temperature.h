#pragma once
#include "SensorUtils.h"
#include "Float16.h"

namespace TemperatureSensor {

    // TMP117 temperature and offset registers: signed 16-bit, 1/128 deg C per count
    constexpr float COUNTS_PER_DEG_C = 128.0f;   // 1 count = 0.0078125 deg C

    // Incoming offset: float16 deg C from RS485 -> TMP117 offset register as uint16_t.
    //   Only component 0 is used. The fraction of a count is dropped
    //   (truncated toward zero): 1.0 deg C -> 128 -> 0x0080.
    //   NaN (the comp code's "unused") becomes UNUSED_REGISTER.
    inline uint16_t toRegister(uint16_t float16Bits, uint8_t component) {
        (void)component;

        const float value = Float16::toFloat(float16Bits);
        if (std::isnan(value)) {
            return Float16::UNUSED_REGISTER;
        }

        float counts = value * COUNTS_PER_DEG_C;

        // Keep within the signed 16-bit register range before casting
        if (counts > 32767.0f)  { counts = 32767.0f; }
        if (counts < -32768.0f) { counts = -32768.0f; }

        // Cast drops the fraction; signed count stored as uint16_t bits
        return static_cast<uint16_t>(static_cast<int16_t>(counts));
    }

    // Outgoing reading: TMP117 register value -> float16 deg C for RS485.
    //   Only component 0 is used. 0x0C80 = 3200 counts / 128 = 25.0 deg C -> 0x4E40
    inline uint16_t fromRegister(uint16_t registerValue, uint8_t component) {
        (void)component;
        const int16_t counts = static_cast<int16_t>(registerValue);   // register is signed
        return Float16::fromFloat(counts / COUNTS_PER_DEG_C);
    }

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

        // Store as float16 deg C; this goes straight into the RS485 reply
        sensor.setReadings({fromRegister(rawTemperature, 0), 0, 0});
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