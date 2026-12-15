#pragma once
#include "SensorUtils.h"
#include "i2cUtils.h"
#include "Vec3.h"
#include "Float16.h"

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

    // OTOS register scaling (SparkFun sfDevOTOS.h): signed 16-bit registers,
    // position covers +/-10 m, heading covers +/-pi rad.
    constexpr float COUNTS_PER_MM  = 32768.0f / 10000.0f;      // 1 count = 0.305 mm
    constexpr float COUNTS_PER_RAD = 32768.0f / 3.14159265f;   // 1 count = 0.0055 deg

    // Heading offsets arrive in degrees: degrees -> radians -> counts
    constexpr float DEG_TO_RAD     = 3.14159265f / 180.0f;
    constexpr float COUNTS_PER_DEG = DEG_TO_RAD * COUNTS_PER_RAD;   // = 32768 / 180

    // Incoming offset: float16 from RS485 -> OTOS register value as uint16_t.
    //   component 0/1 (X/Y) arrive in mm, component 2 (heading) in degrees.
    //   The fraction of a count is dropped (truncated toward zero):
    //   1.5 mm * 3.2768 = 4.9 -> 4 -> 0x0004.
    //   NaN (the comp code's "unused") becomes UNUSED_REGISTER.
    inline uint16_t toRegister(uint16_t float16Bits, uint8_t component) {
        const float value = Float16::toFloat(float16Bits);
        if (std::isnan(value)) {
            return Float16::UNUSED_REGISTER;
        }

        const float countsPerUnit = (component == 2) ? COUNTS_PER_DEG : COUNTS_PER_MM;
        float counts = value * countsPerUnit;

        // Keep within the signed 16-bit register range before casting
        if (counts > 32767.0f)  { counts = 32767.0f; }
        if (counts < -32768.0f) { counts = -32768.0f; }

        // Cast drops the fraction; signed count stored as uint16_t bits
        return static_cast<uint16_t>(static_cast<int16_t>(counts));
    }

    // Outgoing reading: OTOS register value -> float16 for RS485.
    //   component 0/1 (X/Y) go out in mm, component 2 (heading) in rad,
    //   which is what the comp code expects.
    //   0x0CCD = 3277 counts / 3.2768 = 1000.1 mm -> 0x63D0
    //   0x4000 = 16384 counts / 10430.4 = 1.5708 rad -> 0x3E48
    inline uint16_t fromRegister(uint16_t registerValue, uint8_t component) {
        const int16_t counts = static_cast<int16_t>(registerValue);   // register is signed
        const float countsPerUnit = (component == 2) ? COUNTS_PER_RAD : COUNTS_PER_MM;
        return Float16::fromFloat(counts / countsPerUnit);
    }

    template <std::size_t N>
    bool calibrateImu(Sensor<N>& sensor, LockGuard& lock) {
        // Remove the gyro and accelerometer bias (~612 ms for 255 samples).
        // The robot must be flat and still. Sets the status and returns false on failure.
        if (sensor.writeDeviceRegister(OTOS_CALIB, IMU_CALIB_SAMPLE_SIZE, lock) != ESP_OK) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return false;
        }

        // 3ms delay
        esp_rom_delay_us(3000);

        const int64_t maxTime = esp_timer_get_time() + IMU_CALIB_TIMEOUT;
        uint8_t remainingSamples = IMU_CALIB_SAMPLE_SIZE;

        while (remainingSamples != 0){ // Stops when remaining is 0
            // Have we reached the deadline
            if (esp_timer_get_time() > maxTime) {
                sensor.setStatus(SensorUtils::SENSOR_ERR_TIMEOUT);
                return false;
            }

            // 10 ms delay, lets other tasks run
            vTaskDelay(1);

            // Check the number of remaining samples for calibration
            if (sensor.readDeviceRegister(OTOS_CALIB, &remainingSamples, 1, lock) != ESP_OK){
                sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
                return false;
            }
        }
        return true;
    }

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
    void resetTracking(Sensor<N>& sensor, LockGuard& lock) {
        // Recalibrate the IMU, then zero the OTOS position, velocity and
        // acceleration estimates. Mounting offsets and other settings are kept.
        if (!calibrateImu(sensor, lock)) {
            return;
        }

        const esp_err_t status = sensor.writeDeviceRegister(OTOS_RESET, OTOS_RESET_VALUE, lock);
        if (status != ESP_OK) {
            sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
            return;
        }

        // Then set the position registers (X, Y, H at 0x20-0x25) to 0
        for (uint8_t reg = OTOS_READ_START; reg < OTOS_READ_START + 6; reg++) {
            if (sensor.writeDeviceRegister(reg, 0x00, lock) != ESP_OK) {
                sensor.setStatus(SensorUtils::SENSOR_ERR_IO);
                return;
            }
        }
    }

    template <std::size_t N>
    void readOptical(Sensor<N>& sensor, LockGuard& lock){
        uint8_t rawData[6]{};
        if (sensor.readDeviceRegister(OTOS_READ_START, rawData, sizeof(rawData), lock) != ESP_OK) {
            return;
        }

        // Raw OTOS counts (signed 16-bit, low byte first)
        const uint16_t x = i2cUtils::convertTo16Bits(&rawData[0]);
        const uint16_t y = i2cUtils::convertTo16Bits(&rawData[2]);
        const uint16_t h = i2cUtils::convertTo16Bits(&rawData[4]);

        // Store as float16 bits in real units: X/Y in mm, heading in rad.
        // These go straight into the RS485 reply.
        sensor.setReadings(Vec3<uint16_t>({
            fromRegister(x, 0),
            fromRegister(y, 1),
            fromRegister(h, 2)
        }));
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