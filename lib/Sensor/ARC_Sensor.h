// BASE INCLUDES
#pragma once
#include <stdio.h>
#include <functional>
#include <initializer_list>
#include <unordered_map>
#include <string_view>
#include <list>
#include <string>
#include <atomic>
#include <cstdio>
#include <cinttypes>

// RTOS
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

// OUTSIDE IMPORTS
#include "SensorUtils.h"
#include "LockGuard.h"
#include "Vec3.h"
#include "I2CBus.h"
#include "RS485Comm.h"
#include "RS485InterfaceSensor.h"
#include "RS485Instance.h"
#include "SensorTypes/SensorTypeConfig.h"

// MAXIMUM VALUES PER SENSOR
#ifndef SENSOR_MAX_FILTERS
#define SENSOR_MAX_FILTERS 4  // Maximum filter callbacks stored per sensor.
#endif
#ifndef SENSOR_MAX_METHODS
#define SENSOR_MAX_METHODS 6  // Maximum named command callbacks per sensor.
#endif
#ifndef SENSOR_MAX_ON_SETUP
#define SENSOR_MAX_ON_SETUP 4  // Maximum named command callbacks per sensor.
#endif
#ifndef SENSOR_MAX_ON_LOOP
#define SENSOR_MAX_ON_LOOP 4  // Maximum named command callbacks per sensor.
#endif
#ifndef SENSOR_USER_SLOTS
#define SENSOR_USER_SLOTS  4  // Number of per-sensor int scratch values.
#endif
#ifndef TASK_STACK_SIZE
#define TASK_STACK_SIZE 8192
#endif
#ifndef DEFAULT_PRIORITY
#define DEFAULT_PRIORITY 2
#endif
#ifndef LOCK_FAIL_DELAY
#define LOCK_FAIL_DELAY 50
#endif

template <size_t N>
class Sensor : public RS485InterfaceSensor {
    public:
        using FunctionCallback = SensorUtils::FunctionCallback<N>;
        using LockedFuncCallback = SensorUtils::LockedFuncCallback<N>;
        using CountConversionCallback = SensorUtils::CountConversionCallback;

        // CONSTRUCTOR:
        // Establish the fields for the sensor to be accessed later
        // If the Sensor is utilized through the mux, then provide the channel that
        // the mux exists on.
        Sensor (
                const char* name,                                                               // NAME of the Sensor
                I2CBus<N>& sensorCommBus,                                                       // BUS CLASS for Sensor
                uint8_t deviceAddrI2C,                                                          // I2C ADDRESS
                uint8_t deviceID,                                                               // DEVICE ID
                bool printReadings = false,                                                     // PRINT READINGS
                SensorUtils::SensorConfig sensorType = SensorUtils::SensorConfig::NONE,         // SENSOR PRECONFIG
                uint8_t muxChannel = SensorUtils::UNUSED_MUX,                                   // MUX CHANNEL
                uint8_t priority = DEFAULT_PRIORITY,                                            // SENSOR TASK PRIORITY
                std::initializer_list <LockedFuncCallback> appendedOnSetup = {},                // STARTUP FUNCTIONS
                std::initializer_list<FunctionCallback> appendedOnLoop = {},                    // LOOP FUNCTIONS
                std::initializer_list<SensorUtils::AppendedMethod<N>> appendedMethods = {},     // APPENDED METHODS
                std::initializer_list<SensorUtils::AppendedVariable> appendedVariables = {},    // APPENDED VARIABLES
                std::initializer_list<SensorUtils::AppendedOffset> appendedOffsets = {},        // APPENDED OFFSETS
                LockedFuncCallback sensorReadFunction = NULL,                                   // READ FUNCTION
                LockedFuncCallback sensorResetFunction = NULL,                                  // TRACKING RESET
                CountConversionCallback toRegisterFunction = NULL,                              // TO REGISTER COUNT
                CountConversionCallback fromRegisterFunction = NULL                             // FROM REGISTER COUNT
            )
            : _name(name == nullptr ? "" : name),
                _outputReadings(printReadings),
                _sensorID(deviceID),
                _devAddrI2C(deviceAddrI2C),
                _sensorCommBusI2C(sensorCommBus),
                _muxChannel(muxChannel),
                _priority(priority)
        {

            // SET SENSOR TYPE
            // Offsets are added and type is changed
            if (sensorType != SensorUtils::SensorConfig::NONE) {
                // Set the sensor type
                setSensorType(sensorType);
            }

            // SETUP AND LOOP SETUP
            // the FuncHead fields hold the head of the linked list
            if (appendedOnSetup.size() != 0){
                // Appended functions are in the init list
                
                if (appendedOnSetup.size() > SENSOR_MAX_ON_SETUP) {
                    // Too many sensors in the setup
                    this->_status = SensorUtils::SENSOR_ERR_ARG;
                } else {
                    for (const LockedFuncCallback func : appendedOnSetup) {
                        appendSetupFunc(func);
                    }
                }
            }
            if (appendedOnLoop.size() != 0){
                // Appended functions are in the init list

                if (appendedOnLoop.size() > SENSOR_MAX_ON_LOOP) {
                    // Too many sensors in the loop
                    this->_status = SensorUtils::SENSOR_ERR_ARG;
                } else {
                    for (const FunctionCallback func : appendedOnLoop) {
                        appendLoopFunc(func);
                    }
                }
            }
            
            // APPENDED METHODS SETUP
            for (const SensorUtils::AppendedMethod<N>& method : appendedMethods) {
                this->appendMethod(method.methodName, method.method);
            }
            for (const SensorUtils::AppendedVariable& variable : appendedVariables) {
                this->appendVariable(variable.variableName, variable.variable);
            }
            for (const SensorUtils::AppendedOffset& offset : appendedOffsets) {
                this->appendOffset(offset.name, offset.value, offset.memoryRegistry,
                                   offset.packetSection, offset.component, offset.layout);
            }

            if (sensorReadFunction != NULL) {
                this->_readFunction = sensorReadFunction;
            } else if (this->_readFunction == NULL) {
                this->_status = SensorUtils::SENSOR_ERR_NO_READER;
            }

            if (sensorResetFunction != NULL) {
                this->_resetFunction = sensorResetFunction;
            }

            if (toRegisterFunction != NULL) {
                this->_toRegisterFunction = toRegisterFunction;
            }

            if (fromRegisterFunction != NULL) {
                this->_fromRegisterFunction = fromRegisterFunction;
            }
            

            // Throw error with a problem for any of the key arguments
            if (_name.empty() || _sensorID == 0 || _sensorID > 15) {
                _status = SensorUtils::SENSOR_ERR_ARG;
            }
        }

        // DESTRUCTOR:
        // Default for the sensor
        ~Sensor() {
            // If needed, end the RTOS task when the sensor is destroyed
            // Set the taskHandle_t to not point to anything
            if (this->_taskObject != NULL) {
                vTaskDelete(this->_taskObject);
                this->_taskObject = NULL;
            }
        }

        // NON COPY-ABILITY for the sensor class
        // This prevents misues of copied instances
        Sensor(const Sensor&) = delete;
        Sensor& operator=(const Sensor&) = delete;

        SensorUtils::sensor_status_t setup() {
            // Setup the sensor, and start the RTOS task
            // When a child class inherits this class, the super
            // of setup() must be called.

            if(this->_setupRan) {
                this->_status = SensorUtils::SENSOR_ERR_FUNC_CALL;
                return SensorUtils::SENSOR_ERR_FUNC_CALL;
            }

            // Register Sensor on the RS485Comm, even if it fails later. Ensures later
            // calls for it don't fail the full system
            const esp_err_t regStatus = this->registerSensor();

            if (regStatus != ESP_OK) {
                this->_status = SensorUtils::SENSOR_ERR_IO;
                this->fullStopFAIL();
                return SensorUtils::SENSOR_ERR_IO;
            }

            if (
                _type == SensorUtils::SensorConfig::NONE &&
                _status == SensorUtils::SENSOR_ERR_NO_READER
            ) {
                _status = SensorUtils::SENSOR_ERR_NOT_READY;
            }

            if (
                _status != SensorUtils::SENSOR_ERR_NOT_READY &&
                _status != SensorUtils::SENSOR_OK
            ) {
                return _status;
            }

            // A failed bus setup has no mutex to wait for.
            if (_sensorCommBusI2C.getMutex() == nullptr) {
                _status = SensorUtils::SENSOR_ERR_IO;
                return _status;
            }

            for (;;) {    
                LockGuard lock(_sensorCommBusI2C.getMutex());
                if (!lock.isMutexLocked()) {
                    vTaskDelay(pdMS_TO_TICKS(LOCK_FAIL_DELAY));
                    continue;
                }

                // Sensor may have been registered outside of this class,
                // we will not add the sensor if it has been added outside of
                // setup()
                if (!_sensorCommBusI2C.containsSensor(this->getName())) {
                    const esp_err_t busStatus = _sensorCommBusI2C.addSensorToBus(
                        getName(), _muxChannel, _devAddrI2C, lock
                    );

                    if (busStatus != ESP_OK) {
                        _status = SensorUtils::SENSOR_ERR_IO;
                        return _status;
                    }
                }

                if (runTypeSetup(lock) == SensorUtils::SENSOR_ERR_IO) {
                    return _status;
                }

                // Check the status of the sensor after running custom
                // setup functions
                if (_status != SensorUtils::SENSOR_ERR_NOT_READY &&
                    _status != SensorUtils::SENSOR_OK) {
                    return _status;
                }

                break; // Release the bus lock before creating the task.
            }

            // Setup succeeded; mark OK before the task can report errors
            this->_status = SensorUtils::SENSOR_OK;

            // Create the RTOS Task and store it in taskObject
            BaseType_t taskStatus = xTaskCreatePinnedToCore
            (
                _taskEntry,             //Task Loop
                this->_name.c_str(),    //Loop Name
                TASK_STACK_SIZE,        //Stack size
                this,                   //Ptr to task object
                this->_priority,        //Priority
                &(this->_taskObject),   //taskHandle_t in SensorParent
                this->_core             //Core
            );

            if (taskStatus != pdPASS) {
                this->_status = SensorUtils::SENSOR_ERR_FAULT;
                this->fullStopFAIL();
                return SensorUtils::SENSOR_ERR_FAULT;
            }

            // Setup is done
            this->_setupRan = true;

            return SensorUtils::SENSOR_OK;
        }

        void reset() override {
            if (_resetFunction != NULL) {
                LockGuard lock(this->_sensorCommBusI2C.getMutex());

                if (lock.isMutexLocked()) {
                    esp_err_t status = _sensorCommBusI2C.selectMuxChannel(this->_name, lock);
                    confirmStatus(status);

                    this->_resetFunction(*this, lock);
                } else {
                    this->setStatus(SensorUtils::SENSOR_ERR_IO);
                }
            }
        }

        void requestStop() {
            _stopRequested.store(true);
        }

        SensorUtils::sensor_status_t runTypeSetup(LockGuard& lock) {
            const esp_err_t muxStatus = _sensorCommBusI2C.selectMuxChannel(getName(), lock);
            // DEBUG (mux check): result of selecting this sensor's mux channel before setup

            printf("MUX CHECK: %s (ID %u) mux 0x%02X channel %u select: %s\n",
                   _name.c_str(), static_cast<unsigned>(_sensorID),
                   static_cast<unsigned>(0x70 + _muxChannel / 8),
                   static_cast<unsigned>(_muxChannel % 8), esp_err_to_name(muxStatus));

            if (muxStatus != ESP_OK) {
                _status = SensorUtils::SENSOR_ERR_IO;

                return _status;
            }

            // DEBUG: setup time (OTOS calibration) runs before ARC can reply
            const int64_t setupStartUs = esp_timer_get_time();

            for (const LockedFuncCallback function : _setupFuncs) {
                // Execute the setup functions
                function(*this, lock);
            }

            printf("SETUP CHECK: %s (ID %u) type setup took %lld ms, status %s\n",
                   _name.c_str(), static_cast<unsigned>(_sensorID),
                   static_cast<long long>((esp_timer_get_time() - setupStartUs) / 1000),
                   SensorUtils::sensor_status_str(_status.load()));

            return _status;
        }

        void setSensorType(SensorUtils::SensorConfig config) override {
            // Set the type of sensor and add the relevant values needed.

            LockGuard lock(this->_sensorCommBusI2C.getMutex());

            // Get the mutex, because we are accessing the read function.
            // This access hardware, so its a viable use of the lockguard.

            // If the sensor is ok, and the config is the same, we can return.
            // Otherwise, we would recalibrate and fall into a long reset loop.
            if (this->_type == config && this->_status == SensorUtils::SENSOR_OK) { return; }

            if (this->_type != config) {
                // Add all type data and clear out what was present before.

                this->_setupFuncs.clear();
                this->_defaultOffsetValues.clear();
                this->_appendedOffsets.clear();
                this->_readFunction = nullptr;
                this->_toRegisterFunction = nullptr;
                this->_fromRegisterFunction = nullptr;
                this->_resetFunction = nullptr;

                this->setSensorTypeWoOffset(config);
                SensorTypeConfig::addTypeData(*this, config);
            }

            if (_setupRan && lock.isMutexLocked()) {
                _status = SensorUtils::SENSOR_ERR_NOT_READY;
                runTypeSetup(lock);
                if (_status == SensorUtils::SENSOR_ERR_NOT_READY) {
                    _status = SensorUtils::SENSOR_OK;
                }

                ESP_LOGI("Sensor", "%s: type %u set over RS485, setup: %s",
                         getName().data(), static_cast<unsigned>(config),
                         SensorUtils::sensor_status_str(this->_status.load()));
            }
        }

        bool setSensorTypeWoOffset(SensorUtils::SensorConfig config) {
            // Set the type of sensor on its own

            // The type is already set
            if (this->_type == config) { return false; }

            this->_type = config;
            return true;
        }

        bool setReadFunction(SensorUtils::LockedFuncCallback<N> readFunc) {
            // Set the read function
            this->_readFunction = readFunc;
            return true;
        }

        bool setResetFunction(SensorUtils::LockedFuncCallback<N> resetFunc) {
            this->_resetFunction = resetFunc;
            return true;
        }

        // Incoming offset: float16 from RS485 -> this type's register value.
        // No converter (e.g. type NONE) gives UNUSED_OFFSETS, so the offset is skipped.
        uint16_t toRegister(uint16_t data, uint8_t compartment) override {
            if (this->_toRegisterFunction != NULL) {
                return this->_toRegisterFunction(data, compartment);
            } else {
                return SensorUtils::UNUSED_OFFSETS;
            }
        }

        // Outgoing reading: this type's register value -> float16 for RS485.
        uint16_t fromRegister(uint16_t data, uint8_t compartment) override {
            if (this->_fromRegisterFunction != NULL) {
                return this->_fromRegisterFunction(data, compartment);
            } else {
                return 0xFFFF;
            }
        }

        bool setToRegisterFunction(CountConversionCallback callback) {
            this->_toRegisterFunction = callback;
            return true;
        }

        bool setFromRegisterFunction(CountConversionCallback callback) {
            this->_fromRegisterFunction = callback;
            return true;
        }

        void appendMethod(std::string_view functionName, FunctionCallback function) {
            // Append a method to the hash table

            if (function == nullptr) {
                _status = SensorUtils::SENSOR_ERR_ARG;
                return;
            }

            if (_appendedMethods.contains(functionName)) {
                _status = SensorUtils::SENSOR_ERR_ARG;
                return;
            }

            if (this->_appendedMethods.size() >= SENSOR_MAX_METHODS) {
                this->_status = SensorUtils::SENSOR_ERR_FULL;
                return;
            }
            
            this->_appendedMethods.emplace(functionName, function);
        }
        void appendOffset(

            std::string_view offsetName, uint16_t offset, uint8_t memRegistry,
            uint8_t packetSection, uint8_t component, SensorUtils::OffsetLayout layout
        ) {

            if (
                packetSection >= MAX_OFFSET_VECTOR_COUNT ||
                component >= 3 ||
                _appendedOffsets.contains(offsetName)
            ) {
                _status = SensorUtils::SENSOR_ERR_ARG;
                return;
            }

            if (this->_appendedOffsets.size() >= SENSOR_USER_SLOTS) {
                this->_status = SensorUtils::SENSOR_ERR_FULL;
                return;
            }
            
            SensorUtils::AppendedOffset newOffset(
                offsetName,
                offset,
                memRegistry,
                packetSection,
                component,
                layout
            );

            this->_appendedOffsets.emplace(offsetName, newOffset);
            _defaultOffsetValues.emplace(offsetName, offset);
        }

        void appendVariable(std::string_view variableName, uint16_t variable) {
            // Append a variable to the hash table

            if (_appendedVariables.contains(variableName)) {
                _status = SensorUtils::SENSOR_ERR_ARG;
                return;
            }

            if (this->_appendedVariables.size() >= SENSOR_USER_SLOTS) {
                this->_status = SensorUtils::SENSOR_ERR_FULL;
                return;
            }
            
            this->_appendedVariables.emplace(variableName, variable);
            _defaultVariableValues.emplace(variableName, variable);
        }

        void executeAppendedMethod(char* methodName) {
            if (this->_appendedMethods.contains(methodName)) {
                this->_appendedMethods.at(methodName)(*this);
            } else {
                this->_status = SensorUtils::SENSOR_ERR_NOT_FOUND;
            }
        }

        uint16_t getAppendedVariable(char* variableName) {
            portENTER_CRITICAL(&_readingMux);
            const auto it = _appendedVariables.find(variableName);
            const bool found = it != _appendedVariables.end();
            const uint16_t value = found ? it->second : SensorUtils::FAULTY_VARIABLE;
            portEXIT_CRITICAL(&_readingMux);
            if (!found) {
                _status = SensorUtils::SENSOR_ERR_NOT_FOUND;
            }
            return value;
        }

        void setAppendedVariable(std::string_view variableName, uint16_t data) {
            portENTER_CRITICAL(&_readingMux);
            const auto it = _appendedVariables.find(variableName);
            const bool found = it != _appendedVariables.end();
            if (found) {
                it->second = data;
            }
            portEXIT_CRITICAL(&_readingMux);
            if (!found) {
                _status = SensorUtils::SENSOR_ERR_ARG;
            }
        }

        void appendSetupFunc(LockedFuncCallback function) {
            if (function == nullptr) {
                _status = SensorUtils::SENSOR_ERR_ARG;
                return;
            }

            if (this->_setupFuncs.size() >= SENSOR_MAX_ON_SETUP) {
                // Too many sensor in the setup
                this->_status = SensorUtils::SENSOR_ERR_FULL;
            } else {
                this->_setupFuncs.push_back(function);
            }
        }
        void appendLoopFunc(FunctionCallback function) {
            if (function == nullptr) {
                _status = SensorUtils::SENSOR_ERR_ARG;
                return;
            }

            if (this->_loopFuncs.size() >= SENSOR_MAX_ON_LOOP) {
                // Too many sensors in the loop
                this->_status = SensorUtils::SENSOR_ERR_FULL;
            } else {
                this->_loopFuncs.push_back(function);
            }
        }

        void setStatus(SensorUtils::sensor_status_t status) { this->_status = status; }
        SensorUtils::sensor_status_t getStatus() { return this->_status.load(); }

        // GETTERS

        uint8_t getAddressI2C() { return this->_devAddrI2C; }

        std::string_view getName() override { return this->_name; }

        uint8_t getMuxI2C() { return this->_muxChannel; }

        uint8_t getID() override { return this->_sensorID; }

        SensorUtils::SensorConfig getSensorType() { return this->_type; }

        void printReadings() {
            Vec3<uint16_t> reading{};
            if (getReadings(reading)) {
                printf("%s READINGS X: %u Y: %u H: %u\n", _name.c_str(),
                       static_cast<unsigned int>(reading.x),
                       static_cast<unsigned int>(reading.y),
                       static_cast<unsigned int>(reading.z));
            } else {
                printf("%s READINGS unavailable (status: %s)\n", _name.c_str(),
                       SensorUtils::sensor_status_str(_status.load()));
            }
            fflush(stdout);
        }

        // WRAPPERS FOR I2CBus
        esp_err_t readDeviceRegister(const uint8_t regAddr, uint8_t *data, const size_t length, LockGuard& lock) {
            if (!lock.isMutexLocked()) {
                return ESP_ERR_INVALID_STATE;
            }

            esp_err_t status = this->_sensorCommBusI2C.readRegister(this->_name, regAddr, data, length, lock);
            this->confirmStatus(status);

            if (status != ESP_OK) {
                // Could not read correctly
                this->invalidateReadings();
            }

            return status;
        }
        
        esp_err_t writeDeviceRegister(uint8_t regAddr, uint8_t data, LockGuard& lock) {
            if (!lock.isMutexLocked()) {
                return ESP_ERR_INVALID_STATE;
            }

            esp_err_t status = this->_sensorCommBusI2C.writeRegister(this->_name, regAddr, data, lock);
            this->confirmStatus(status);
            return status;
        }

        // OFFSET SETTER
        esp_err_t setOffsets(std::array<Vec3<uint16_t>, MAX_OFFSET_VECTOR_COUNT> offsetArr) override {
            LockGuard lock(_sensorCommBusI2C.getMutex());
            if (!lock.isMutexLocked()) {
                confirmStatus(ESP_ERR_INVALID_STATE);
                return ESP_ERR_INVALID_STATE;
            }

            // Create a multidimensional vector to access for the for loop
            std::array<std::array<uint16_t, 3>, MAX_OFFSET_VECTOR_COUNT> values{};

            for (size_t i = 0; i < offsetArr.size(); i++) {
                // Get the vector into a set of 3 for each row of the array
                values[i] = {offsetArr[i].x, offsetArr[i].y, offsetArr[i].z};
            }

            for (auto& [name, offset] : _appendedOffsets) {
                const uint16_t offsetValue = values[offset.packetSection][offset.component];

                if (offsetValue != SensorUtils::UNUSED_OFFSETS) {
                    offset.value = offsetValue;
                }
            }

            // Change the memory registry for the sensor offsets
            // Return the success
            return this->setHardwareOffsets(lock);
        }

        esp_err_t reboot() override {
            // Serialize with polling and offset register writes.
            LockGuard lock(_sensorCommBusI2C.getMutex());
            if (!lock.isMutexLocked()) {
                return ESP_ERR_INVALID_STATE;
            }

            for (const auto& [name, value] : _defaultOffsetValues) {
                _appendedOffsets.at(name).value = value;
            }

            portENTER_CRITICAL(&_readingMux);
            for (const auto& [name, value] : _defaultVariableValues) {
                _appendedVariables.at(name) = value;
            }
            _reading = {};
            _validPacket = false;
            _status = SensorUtils::SENSOR_ERR_NOT_READY;
            portEXIT_CRITICAL(&_readingMux);
            return ESP_OK;
        }

        // Read function setter
        void setReadings(const Vec3<uint16_t>& reading) {
            portENTER_CRITICAL(&_readingMux);
            _reading = reading;
            _validPacket = true;

            if (_status == SensorUtils::SENSOR_ERR_IO || _status == SensorUtils::SENSOR_ERR_NOT_READY) {
                _status = SensorUtils::SENSOR_OK;
            }

            portEXIT_CRITICAL(&_readingMux);
        }

        // Reading getter, used by RS485Comm when building a packet
        bool getReadings(Vec3<uint16_t>& out) override {
            portENTER_CRITICAL(&_readingMux);
            out = {this->_reading.x, this->_reading.y, this->_reading.z};
            const bool valid = _validPacket;
            portEXIT_CRITICAL(&_readingMux);

            // This return is important, as it will determine if we can accept the
            // packet as-is.
            return valid;
        }

        esp_err_t registerSensor() override {
            return RS485ARSENAL::addSensor(this);
        }

    protected:
        // Meant to be interfaced with in child classes

        // TASK OBJECT
        TaskHandle_t _taskObject = nullptr;

        // Constructor-defined variables
        std::string _name;
        bool _outputReadings{};

        LockedFuncCallback _readFunction = NULL;
        LockedFuncCallback _resetFunction = NULL;
        CountConversionCallback _toRegisterFunction = NULL;
        CountConversionCallback _fromRegisterFunction = NULL;

        // CRITICAL DATA:
        Vec3<uint16_t> _offsets{};
        uint8_t _sensorID{};
        bool _validPacket{};

        Vec3<uint16_t> _reading{};

        //OPTIONAL MEMBERS:
        uint8_t _devAddrI2C = SensorUtils::ADDR_NOT_INCLUDED;

        // SETUP AND LOOP FUNCTIONS, stored in linked list
        // Pointers to the head of each function list:
        std::list<LockedFuncCallback> _setupFuncs{};
        std::list<FunctionCallback> _loopFuncs{};

        //APPENDED METHODS AND VARIABLES, stored in hash tables
        std::unordered_map<std::string_view, FunctionCallback> _appendedMethods = {};
        std::unordered_map<std::string_view, uint16_t> _appendedVariables = {};
        std::unordered_map<std::string_view, SensorUtils::AppendedOffset> _appendedOffsets = {};

        void fullStopFAIL() {
            if (_taskObject != nullptr) {
                vTaskDelete(_taskObject);
                _taskObject = nullptr;
            }
        }

        void confirmStatus(esp_err_t status) {
            // Check the status of the mux, and if it's not ESP_OK,
            // change the bus's status.

            if (status != ESP_OK &&
                (_status == SensorUtils::SENSOR_OK || _status == SensorUtils::SENSOR_ERR_NOT_READY)) {
                this->_status = SensorUtils::SENSOR_ERR_IO;
            }
        }

        esp_err_t setHardwareOffsets(LockGuard& lock) {

            // Select the mux channel
            const esp_err_t muxStatus = _sensorCommBusI2C.selectMuxChannel(this->getName(), lock);

            confirmStatus(muxStatus);

            if (muxStatus != ESP_OK) {
                return muxStatus;
            }

            esp_err_t writeStatus{};
            using OffsetLayout = SensorUtils::OffsetLayout;

            // Iterate through each offset stored in the map
            for (auto& [name, offset] : _appendedOffsets) {
                switch (offset.layout) {
                    case (OffsetLayout::REG_8_BIT):
                        if (offset.value > 0xFF) {
                            return ESP_ERR_INVALID_ARG;
                        }

                        writeStatus = writeDeviceRegister(
                            offset.memoryRegistry,
                            static_cast<uint8_t>(offset.value),
                            lock
                        );
                    break;

                    case (OffsetLayout::REG_16_BIT_HIGH_FIRST):
                    case (OffsetLayout::REG_16_BIT_LOW_FIRST): {

                        if (offset.memoryRegistry == 0xFF) {
                            return ESP_ERR_INVALID_ARG;
                        }

                        const uint8_t low = static_cast<uint8_t>(offset.value & 0xFF);
                        const uint8_t high = static_cast<uint8_t>(offset.value >> 8);

                        const uint8_t buffer[2] = {
                            (offset.layout == OffsetLayout::REG_16_BIT_HIGH_FIRST) ? high : low,
                            (offset.layout == OffsetLayout::REG_16_BIT_HIGH_FIRST) ? low : high
                        };

                        writeStatus = _sensorCommBusI2C.writeArrayRegister(
                            this->getName(),
                            offset.memoryRegistry,
                            buffer,
                            lock
                        );
                        break;
                    }
                    default:
                        return ESP_ERR_INVALID_ARG;
                    break;
                }

                // After each loop occurance, check the write success
                // and return it if there is an error
                confirmStatus(writeStatus);
            }

            return ESP_OK;
        }

        void executeFunctionList(std::list<FunctionCallback>& funcList) {
            // Execute all of the functions in the linked list

            for (const FunctionCallback func : funcList){
                // Run each function with a reference to the Sensor
                func(*this);
            }
        }

        // TASK LOOP utilized within the actual RTOS task
        void taskLoop() {
            // Loop on RTOS TASK
            while (!_stopRequested.load()) {
                if (this->_readFunction == NULL) {
                    // The reader function does not exist, the delay needs to go in place
                    // This task is useless without the critical read function

                    vTaskDelay(pdMS_TO_TICKS(500));
                    this->_status = SensorUtils::SENSOR_ERR_NO_READER;
                }

                {
                    // Lock the bus mutex with a Lockguard, if it is not currently available
                    // we will run a delay on the mutex
                    LockGuard loopLock = LockGuard(this->_sensorCommBusI2C.getMutex());
                    if (!loopLock.isMutexLocked()) {
                        // Run a delay on the RTOS task, the mutex is not
                        // currently available
                        vTaskDelay(pdMS_TO_TICKS(LOCK_FAIL_DELAY));

                    } else if (this->_readFunction != NULL) {
                        // Run the preconfigured read function
                        // The if statement is for safety
                        const esp_err_t muxStatus = _sensorCommBusI2C.selectMuxChannel(this->getName(), loopLock);

                        if (muxStatus != ESP_OK){
                            this->confirmStatus(muxStatus);
                            invalidateReadings();
                        } else {
                            // Execute the read function
                            this->_readFunction(*this, loopLock);
                        }
                    }
                }

                //Execute Loop Functions outside of mutex lock
                if (!this->_loopFuncs.empty()){
                    this->executeFunctionList(this->_loopFuncs);
                }

                if (_outputReadings) {
                    this->printReadings();
                }

                vTaskDelay(pdMS_TO_TICKS(10));
            }

            // Exits when the stop is requested
            vTaskDelete(nullptr);
        }

        void invalidateReadings() {
            portENTER_CRITICAL(&_readingMux);
            _validPacket = false;
            portEXIT_CRITICAL(&_readingMux);
        }

    private:
        //STATUS FIELDS
        I2CBus<N>& _sensorCommBusI2C;
        uint8_t _muxChannel;

        uint8_t _core{1};
        uint8_t _priority{DEFAULT_PRIORITY};

        std::unordered_map<std::string_view, uint16_t> _defaultVariableValues;
        std::unordered_map<std::string_view, uint16_t> _defaultOffsetValues;

        SensorUtils::SensorConfig _type{};

        bool _exceededMaximums{false};
        bool _setupRan{false};
        // _status is atomic as the RS485Comm task has a route to change this from
        // its task loop
        std::atomic<SensorUtils::sensor_status_t> _status = {SensorUtils::SENSOR_ERR_NOT_READY};
        portMUX_TYPE _readingMux = portMUX_INITIALIZER_UNLOCKED;
        std::atomic<bool> _stopRequested{false};

        // WRAPPER ON TASK LOOP for RTOS Task
        static void _taskEntry(void* ptr) {
            reinterpret_cast<Sensor*>(ptr)->taskLoop();
        }
};
