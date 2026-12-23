#pragma once
#include "ARC_Sensor.h"
#include "SensorUtils.h"
#include "i2cUtils.h"
#include "Vec3.h"

#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

// MEMORY REGISTRIES
    // CORE STATUSES
#define PINPOINT_DEVICE_ID_REG       0x01
#define PINPOINT_DEVICE_VERSION_REG  0x02
#define PINPOINT_DEVICE_STATUS_REG   0x03
#define PINPOINT_DEVICE_TICKSIZE_REG 0x0E    // How much each tick represents
#define PINPOINT_DEVICE_CONTROL_REG  0x04

    // LOOP TIME
#define PINPOINT_LOOP_TIME_REG       0x05

    // OFFSETS
#define PINPOINT_X_POD_OFFSET_REG    0x0F
#define PINPOINT_Y_POD_OFFSET_REG    0x10
#define PINPOINT_YAW_OFFSET_REG      0x11



// VALUES
#define PINPOINT_DEVICE_ID           0x02

namespace PinpointSensor {
    using SensorStatus = SensorUtils::sensor_status_t;

    constexpr float PINPOINT_TICKS_PER_MM_2_IN_REV = 51.33f;  // Ticks per MM for Rev encoders on 2" wheels

    inline uint8_t calculateCRC(const uint8_t* data, size_t length) {
        // Calculate the pinpoint checksum
        uint8_t crc = 0x90;

        for (size_t i = 0; i < length; i++) {
            crc ^= data[i];

            for (int bit = 0; bit < 8; bit++) {
                crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31) : static_cast<uint8_t>(crc << 1);
            }
        }

        return crc;
    }

    template <size_t N>
    void setup(Sensor<N>& sensor, LockGuard& lock) {
        // Setup the goBilda encoder, check the hardware
        
        uint8_t pinpointIDArr[4];

        if (sensor.readDeviceRegister(PINPOINT_DEVICE_ID_REG, &pinpointIDArr, sizeof(pinpointIDArr), lock) != ESP_OK) {
            sensor.setStatus(SensorStatus::SENSOR_ERR_IO);
            return;
        }

        uint32_t pinpointID{};
        std::memcpy(pinpointID, &pinpointIDArr, sizeof(pinpointID));

        if (pinpointID != PINPOINT_DEVICE_ID) {
            // Encoder ID does not match the one we received from the register
            sensor.setStatus(SensorStatus::SENSOR_ERR_IO);
            return;
        }

        uint8_t firmwareVersionArr[5];  // Five bytes with the crc8 byte

        // Read the firmware version
        if (sensor.readDeviceRegister(PINPOINT_DEVICE_VERSION_REG, &firmwareVersionArr, sizeof(firmwareVersionArr), lock) != ESP_OK) {
            sensor.setStatus(SensorStatus::SENSOR_ERR_IO);
            return;
        }

        // Calculate the checksum and look for a CRC
        if (calculateCRC(firmwareVersionArr, 4) != firmwareVersionArr[4]) {
            sensor.setStatus(SensorStatus::SENSOR_ERR_IO);
            return;
        }

        // Array for tick count
        uint8_t tickCountArr[4];
        std::memcpy(tickCountArr, &PINPOINT_TICKS_PER_MM_2_IN_REV, tickCountArr);

        // Write the tickcount for reading from the REV encoder
        if (sensor.writeDeviceRegister(PINPOINT_DEVICE_TICKSIZE_REG, &tickCountArr, sizeof(tickCountArr), lock) != ESP_OK) {
            sensor.setStatus(SensorStatus::SENSOR_ERR_IO);
            return;
        }

        //TODO: Add the following
            // Set the directional position
            // Calibrate the IMU
            // Set XY to 0
    }

    template <size_t N>
    void addOffsets(Sensor<N>& sensor) {
        // NOTE: ALL VALUES ARE LITTLE ENDIAN IN GOBILDA ENCODER

        // OFFSET SETUP FOR PACKET
        // 1 : xPod Offset, yPod Offset, Yaw Offset

        // Sensor offset from center of the roboto
        sensor.appendOffset("xPod", 0, PINPOINT_X_POD_OFFSET_REG, 0, 0, SensorUtils::REG_16_BIT_LOW_FIRST);
        sensor.appendOffset("yPod", 0, PINPOINT_Y_POD_OFFSET_REG, 0, 1, SensorUtils::REG_16_BIT_LOW_FIRST);
        sensor.appendOffset("yawOffset", 0, PINPOINT_YAW_OFFSET_REG, 0, 2, SensorUtils::REG_16_BIT_LOW_FIRST);

        sensor.appendVariable("reverseX", 0);
        sensor.appendVariable("reverseY", 0);
    }
}