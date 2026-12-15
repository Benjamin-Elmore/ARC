#pragma once

#include "RS485Utils.h"
#include "SensorUtils.h"

#include "Optical.h"
#include "Temperature.h"

namespace SensorTypeConfig {

    // Register preset offsets once, before starting the sensor.
    template <std::size_t N>
    void addTypeData(Sensor<N>& sensor, SensorUtils::SensorConfig type) {

        if (sensor.getSensorType() != type) {
            // Change the type, but don't add offsets, this prevents a potential
            // recursion issue by recalling addOffsets
            sensor.setSensorTypeWoOffset(type);
        }

        switch (type) {
            case SensorUtils::SensorConfig::TEMPERATURE:
                // NO SETUP
                TemperatureSensor::addTemperatureOffsets(sensor);           // Offsets
                sensor.setReadFunction(TemperatureSensor::readTemperature); // Read Function
                sensor.setToRegisterFunction(TemperatureSensor::toRegister);     // deg C -> counts
                sensor.setFromRegisterFunction(TemperatureSensor::fromRegister); // counts -> deg C
                break;

            case SensorUtils::SensorConfig::OPTICAL:
                OpticalSensor::addOpticalOffsets(sensor);               // Offsets
                sensor.appendSetupFunc(OpticalSensor::setupOptical);    // Setup Function
                sensor.setReadFunction(OpticalSensor::readOptical);     // Read Function
                sensor.setResetFunction(OpticalSensor::resetTracking);
                sensor.setToRegisterFunction(OpticalSensor::toRegister);
                sensor.setFromRegisterFunction(OpticalSensor::fromRegister);
                break;

            case SensorUtils::SensorConfig::NONE:
            case SensorUtils::SensorConfig::COLOR:
                break;
            case SensorUtils::SensorConfig::ENCODER:
                break;
            default:
                sensor.setStatus(SensorUtils::SENSOR_ERR_ARG);
                break;
        }
    }
}
