#pragma once
#include "SensorUtils.h"
#include "i2cUtils.h"
#include "Vec3.h"

#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

// MEMORY REGISTRIES
#define OTOS_PRODUCT_ID 0x00
#define OTOS_CALIB      0x06
#define OTOS_RESET      0x07
#define OTOS_OFFSET_X   0x10
#define OTOS_OFFSET_Y   0x12
#define OTOS_OFFSET_H   0x14
#define OTOS_STATUS     0x1F
#define OTOS_READ_START 0x20

// REGISTRY VALUES
#define OTOS_ID_VALUE           0x5F    // IN OTOS_PRODUCT ID
#define OTOS_RESET_VALUE        0x01    // IN OTOS_RESET
#define STATUS_FATAL            0xC0    // IN OTOS_STATUS

#ifndef IMU_CALIB_SAMPLE_SIZE
#define IMU_CALIB_SAMPLE_SIZE   255     // IN OTOS_CALIB
#endif

#ifndef IMU_CALIB_TIMEOUT
#define IMU_CALIB_TIMEOUT 1000000
#endif

#ifndef IMU_BOOT_TIMEOUT
#define IMU_BOOT_TIMEOUT 1000000
#endif

#ifndef IMU_BOOT_DELAY_MS
#define IMU_BOOT_DELAY_MS 10
#endif


namespace OpticalSensor {

    template <std::size_t N>
    void setupOptical(Sensor<N>& sensor, LockGuard& lock) {
        // Setup the optical sensor, running IMU calibration for the optical

        uint8_t otosProductID{};

        // Confirm the product ID on the Optical sensor.
        // The one dilemma is that the ESP may boot faster than the optical on power-up.
        // In that case, check the optical after a delay. The delay will only run when
        // the ID fails.
        if (sensor.readDeviceRegister(OTOS_PRODUCT_ID, &otosProductID, sizeof(otosProductID), lock) != ESP_OK){
            // Find when we should time out the sensor
            const int64_t bootDeadline = esp_timer_get_time() + IMU_BOOT_TIMEOUT;

            // Check until timeout
            while (esp_timer_get_time() <= bootDeadline) {
                // Wait until we get the success, the product ID will be rewritten and a success will give it
                // for the if block checking it.
                if (sensor.readDeviceRegister(OTOS_PRODUCT_ID, &otosProductID, sizeof(otosProductID), lock) == ESP_OK) {
                    sensor.setStatus(SensorUtils::SENSOR_ERR_NOT_READY);
                    break;
                }

                vTaskDelay(pdMS_TO_TICKS(IMU_BOOT_DELAY_MS));
            }

            if (sensor.getStatus() != SensorUtils::SENSOR_ERR_NOT_READY) {
                sensor.setStatus(SensorUtils::SENSOR_ERR_TIMEOUT);
                return;
            }
        }

        if (otosProductID != OTOS_ID_VALUE) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }

        // Calibrate the IMU. The robot needs to stay still for this
        esp_err_t status = sensor.writeDeviceRegister(OTOS_CALIB, IMU_CALIB_SAMPLE_SIZE, lock);
        if (status != ESP_OK) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }

        // 3ms delay
        esp_rom_delay_us(3000);

        const int64_t maxTime = esp_timer_get_time() + IMU_CALIB_TIMEOUT;
        uint8_t remainingSamples = IMU_CALIB_SAMPLE_SIZE;

        while (remainingSamples != 0){ // Stops when remaining is 0
            // Have we reached the deadline
            if (esp_timer_get_time() > maxTime) {
                sensor.setStatus(SensorUtils::SENSOR_ERR_TIMEOUT);
                return;
            }

            // 10 ms delay, lets other tasks run
            vTaskDelay(1);

            // Check the number of remaining samples for calibration
            if (sensor.readDeviceRegister(OTOS_CALIB, &remainingSamples, 1, lock) != ESP_OK){
                sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
                return;
            }
        }

        uint8_t statusReader{};

        // Check the sensor's status
        if (sensor.readDeviceRegister(OTOS_STATUS, &statusReader, 1, lock) != ESP_OK){
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }
        if (statusReader & STATUS_FATAL) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_FAULT);
            return;
        }

        // Reset the tracking
        if (sensor.writeDeviceRegister(OTOS_RESET, OTOS_RESET_VALUE, lock) != ESP_OK) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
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