#pragma once
#include <ARC_Sensor.h>
#include "SensorUtils.h"
#include "i2cUtils.h"
#include "Vec3.h"

#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

// MEMORY REGISTRIES
    // CORE STATUSES
#define ENCODER_DEVICE_ID_REG       0x01
#define ENCODER_DEVICE_VERSION_REG  0x02
#define ENCODER_DEVICE_STATUS_REG   0x03

    // LOOP TIME
#define ENCODER_LOOP_TIME_REG       0x05

    // OFFSETS
#define ENCODER_X_POD_OFFSET_REG    0x0F
#define ENCODER_Y_POD_OFFSET_REG    0x10
#define ENCODER_YAW_OFFSET_REG      0x11



// REGISTRY VALUES

namespace EncoderSensor {
    template <size_t N>
    void addEncoderOffsets(Sensor<N>& sensor) {
        // NOTE: ALL VALUES ARE LITTLE ENDIAN IN GOBILDA ENCODER

        // OFFSET SETUP FOR PACKET
        // 1 : xPod Offset, yPod Offset, Yaw Offset

        // Sensor offset from center of the roboto
        sensor.appendOffset("xPod", 0, ENCODER_X_POD_OFFSET_REG, 0, 0, SensorUtils::REG_16_BIT_LOW_FIRST);
        sensor.appendOffset("yPod", 0, ENCODER_Y_POD_OFFSET_REG, 0, 1, SensorUtils::REG_16_BIT_LOW_FIRST);
        sensor.appendOffset("yawOffset", 0, ENCODER_YAW_OFFSET_REG, 0, 2, SensorUtils::REG_16_BIT_LOW_FIRST);

        sensor.appendVariable("centerRelX", 0);
        sensor.appendVariable("centerRelY", 0);
    }
}