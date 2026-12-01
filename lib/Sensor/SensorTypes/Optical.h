#pragma once
#include "SensorUtils.h"
#include "i2cUtils.h"
#include "Vec3.h"

#include "freertos/FreeRTOS.h"

// MEMORY REGISTRIES
#define OTOS_PRODUCT_ID 0x00
#define OTOS_CALIB_REG   0x06
#define OTOS_OFFSET_X   0x10
#define OTOS_OFFSET_Y   0x12
#define OTOS_OFFSET_H   0x14
#define OTOS_STATUS     0x1F
#define OTOS_READ_START 0x20

// REGISTRY VALUES
#define OTOS_ID_VALUE 0x5F          // IN OTOS_PRODUCT ID
#define STATUS_FATAL 0xC0           // IN OTOS_STATUS
#ifndef IMU_CALIB_SAMPLE_SIZE
#define IMU_CALIB_SAMPLE_SIZE 255   // IN OTOS_CALIB_REG
#endif

#ifndef IMU_CALIB_TIMEOUT
#define IMU_CALIB_TIMEOUT 1000000
#endif


namespace OpticalSensor {

    template <std::size_t N>
    void setupOptical(Sensor<N>& sensor, LockGuard& lock) {
        // Setup the optical sensor, running IMU calibration for the optical

        uint8_t otosProductID{};

        if (sensor.readDeviceRegister(OTOS_PRODUCT_ID, &otosProductID, sizeof(otosProductID), lock) != ESP_OK){
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }
        if (otosProductID != OTOS_ID_VALUE) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }

        // Calibrate the IMU. The robot needs to stay still for this
        esp_err_t status = sensor.writeDeviceRegister(OTOS_CALIB_REG, IMU_CALIB_SAMPLE_SIZE, lock);
        if (status != ESP_OK) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }

        // 3ms delay
        esp_rom_delay_us(3000);

        const int64_t maxTime = esp_timer_get_time() + IMU_CALIB_TIMEOUT;
        uint8_t remainingSamples = IMU_CALIB_SAMPLE_SIZE;

        while (remainingSamples != 0){ // Stops when remaining is 0
            if (esp_timer_get_time() > maxTime) {
                sensor.setStatus(SensorUtils::SENSOR_ERR_TIMEOUT);
                return;
            }

            // 10 ms delay, lets other tasks run
            vTaskDelay(1);

            if (sensor.readDeviceRegister(OTOS_CALIB_REG, &remainingSamples, 1, lock) != ESP_OK){
                sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
                return;
            }
        }

        uint8_t statusReader{};

        if (sensor.readDeviceRegister(OTOS_STATUS, &statusReader, 1, lock) != ESP_OK){
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }
        if (statusReader & STATUS_FATAL) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_FAULT);
            return;
        }

        ESP_LOGI("OTOS", "%s: calibrated, status=0x%02X", sensor.getName().data(), statusReader);
    }

    template <std::size_t N>
    void readOptical(Sensor<N>& sensor, LockGuard& lock){
        uint8_t rawData[6]{};
        if (sensor.readDeviceRegister(OTOS_READ_START, rawData, sizeof(rawData), lock) != ESP_OK) {
            return;
        }

        const uint16_t x = static_cast<int16_t>(i2cUtils::convertTo16Bits(&rawData[0]));
        const uint16_t y = static_cast<int16_t>(i2cUtils::convertTo16Bits(&rawData[2]));
        const uint16_t h = static_cast<int16_t>(i2cUtils::convertTo16Bits(&rawData[4]));

        sensor.setReadings(Vec3<uint16_t>({x, y, h}));
    }

    template <std::size_t N>
    void addOpticalOffsets(Sensor<N>& sensor) {
        constexpr auto layout = SensorUtils::OffsetLayout::REG_16_BIT_LOW_FIRST;
        constexpr uint8_t positionSection = 0;

        // OTOS position offset registers for X, Y, and heading.
        sensor.appendOffset("offsetX", 0, OTOS_OFFSET_X, positionSection, 0, layout);
        sensor.appendOffset("offsetY", 0, OTOS_OFFSET_Y, positionSection, 1, layout);
        sensor.appendOffset("offsetH", 0, OTOS_OFFSET_H, positionSection, 2, layout);
    }
}