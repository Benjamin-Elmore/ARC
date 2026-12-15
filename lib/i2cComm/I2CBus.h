#pragma once

#include <array>
#include <unordered_map>
#include <string>
#include <string_view>
#include <cstring>
#include <cstdio>

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

#include "LockGuard.h"

#define I2C_MASTER_SCL      GPIO_NUM_9
#define I2C_MASTER_SDA      GPIO_NUM_8
#define I2C_PORT            I2C_NUM_0

#define MUX_ADDR            0x70
#define MUX_CHANNEL_LENGTH  I2C_ADDR_BIT_LEN_7
#define UINT_MUX_LENGTH     7
#define MUX_CHANNEL_CT 8

struct SensorRegistry {
    //Sensor registry and mux

    uint8_t muxNumber{};
    uint8_t muxChannel{};
    i2c_master_dev_handle_t sensorHandle{};

    SensorRegistry(uint8_t addr, uint8_t channel) :
    muxNumber(addr), muxChannel(channel) {}
};

template <size_t N>
class I2CBus {
    // Bus Object for I2C communication to sensors,
    // encoders, and lighting

public:
    I2CBus(
        gpio_num_t gpioSCL,
        gpio_num_t gpioSDA,
        i2c_port_t i2cPort,
        gpio_num_t gpioReset = GPIO_NUM_NC,
        std::array<uint8_t, N> muxAddresses = {}
    ) : _gpioSCL(gpioSCL), _gpioSDA(gpioSDA), _gpioReset(gpioReset), _i2cPort(i2cPort), _muxAddresses(muxAddresses) {
        this->setupI2CBus();
    }

    // All sensors/tasks using this bus must be stopped before destruction.
    ~I2CBus() {
        for (const auto& entry : _registryMap) {
            if (entry.second.sensorHandle != nullptr) {
                i2c_master_bus_rm_device(entry.second.sensorHandle);
            }
        }

        for (const auto muxHandle : _muxHandles) {
            if (muxHandle != nullptr) {
                i2c_master_bus_rm_device(muxHandle);
            }
        }

        if (_busHandle != nullptr) {
            i2c_del_master_bus(_busHandle);
        }
        if (_busMutex != nullptr) {
            vSemaphoreDelete(_busMutex);
        }
    }

    I2CBus(const I2CBus&) = delete;
    I2CBus& operator=(const I2CBus&) = delete;

    void setupI2CBus() {
        // Setup the i2c bus for this class and add multiplexers if there
        // any in the array

        if (_intialized || _errorStatus != ESP_OK) {
            return;
        }

        // Add an error if the mux doesn't have the correct arguments passed
        // in the constructor
        if (N > 0 && _muxAddresses.size() == 0) {
            confirmStatus(ESP_ERR_INVALID_ARG, "setupI2CBus: missing mux addresses");
            return;
        }

        // For loop for validating the muxes in the bus
        // Mux Addresses cannot match, nested for loop below checks for this
        for (size_t i = 0; i < N; ++i) {
            if (_muxAddresses[i] == 0 || _muxAddresses[i] > 0x7F) {
                confirmStatus(ESP_ERR_INVALID_ARG, "setupI2CBus: invalid mux address");
                return;
            }
            for (size_t j = 0; j < i; ++j) {
                if (_muxAddresses[i] == _muxAddresses[j]) {
                    confirmStatus(ESP_ERR_INVALID_ARG, "setupI2CBus: duplicate mux address");
                    return;
                }
            }
        }

        // Configuration object for the bus
        i2c_master_bus_config_t i2cMasterConfig = {
            .i2c_port = _i2cPort,                   //I2C PORT
            .sda_io_num = _gpioSDA,                 //SDA PIN
            .scl_io_num = _gpioSCL,                 //SCL PIN
            .clk_source = I2C_CLK_SRC_DEFAULT,      //CLOCK SOURCE
            .glitch_ignore_cnt = GPIO_NUM_7,        //NOISE FILTER THRESHOLD
            .intr_priority = 0,                     //INTERRUPT PRIORITY
            .trans_queue_depth = 0,                 //TRANSACTION QUEUE FOR ASYNC
            .flags = {
                .enable_internal_pullup = true,     //INTERNAL PULL-UP RESISTOR
            },
        };

        // Create the master bus, controlled with the busHandle object
        if (!this->confirmStatus(i2c_new_master_bus(&i2cMasterConfig, &this->_busHandle), "setupI2CBus: create master bus")) {
            return;
        }
        
        // Include the muxes with the bus if needed, for loop will not run
        // if _muxAddresses is an empty list, as size = 0
        for (int i = 0; i < _muxAddresses.size(); i++) {
            // Create the muxConfig object

            this->_muxCurrentChannels.at(i) = 0xF;

            i2c_device_config_t muxConfig{};
            muxConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
            muxConfig.device_address = _muxAddresses.at(i);
            muxConfig.scl_speed_hz = 10000;

            // Add mux to the bus
            if (!this->confirmStatus(i2c_master_bus_add_device(this->_busHandle, &muxConfig, &this->_muxHandles.at(i)), "setupI2CBus: add mux device")) {
                return;
            }
        }

        // A mux may have RESET held high in hardware instead of wired to a GPIO.
        if (N > 0 && _gpioReset != GPIO_NUM_NC) {
            if (!this->confirmStatus(gpio_set_level(_gpioReset, 1), "setupI2CBus: set RESET high")) {
                return;
            }

            gpio_config_t config{};
            config.pin_bit_mask = 1ULL << _gpioReset;
            config.mode = GPIO_MODE_OUTPUT;
            config.pull_up_en = GPIO_PULLUP_DISABLE;
            config.pull_down_en = GPIO_PULLDOWN_DISABLE;
            config.intr_type = GPIO_INTR_DISABLE;

            if (!this->confirmStatus(gpio_config(&config), "setupI2CBus: configure RESET GPIO")) {
                return;
            }
        }

        // Once the muxes are added to the i2c bus, instantiate the RTOS mutex for the bus
        this->_busMutex = xSemaphoreCreateMutex();

        if (!_busMutex) {
            confirmStatus(ESP_ERR_NO_MEM, "setupI2CBus: create bus mutex");
            return;
        }

        LockGuard lock(this->getMutex());

        // resetMuxes() needs both the configured GPIO and the bus mutex.
        if (N > 0 && _gpioReset != GPIO_NUM_NC) {
            if (!this->confirmStatus(this->resetMuxes(lock), "setupI2CBus: reset muxes")) {
                return;
            }
        }

        this->_intialized = true;
    }

    esp_err_t addSensorToBus (std::string_view name, uint8_t muxChannel, uint8_t i2cAddress, LockGuard& lock) {
        if (!_intialized) {
            confirmStatus(ESP_ERR_INVALID_STATE, "addSensorToBus: bus not initialized");
            return ESP_ERR_INVALID_STATE;
        }

        if (!lock.isMutexLocked()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "addSensorToBus: bus lock not held");
            return ESP_ERR_INVALID_ARG;
        }

        // If the sensor was registered during its setup sequence or before,
        // the sensor already exists on the bus, and the registry is ok.
        // Nothing needs to happen here, since the Sensor is on the bus
        if (this->_registryMap.contains(std::string(name))) { return ESP_OK; }

        // Check for faulty arguments
        if (name.empty() || i2cAddress == 0 || i2cAddress > 0x7F ||
            (muxChannel != 0xFF && muxChannel / MUX_CHANNEL_CT >= N)) {
            confirmStatus(ESP_ERR_INVALID_ARG, "addSensorToBus: invalid sensor arguments");
            return ESP_ERR_INVALID_ARG;
        }

        // The channel is a single number value
        // Here, in the actual code, we split it to separate the mux itself
        // from its own channel.
        SensorRegistry newSensorRegistry {
            static_cast<uint8_t>(muxChannel / MUX_CHANNEL_CT),                // MUX Index
            static_cast<uint8_t>(muxChannel % MUX_CHANNEL_CT)                 // MUX Channel within Index
        };

        // Add the new sensor, sensorHandle will be added after config is completed
        
        i2c_device_config_t sensorConfig{};
        sensorConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        sensorConfig.device_address = i2cAddress;
        sensorConfig.scl_speed_hz = 100000;
        sensorConfig.scl_wait_us = 20000;   // 20 ms

        esp_err_t addConfigStatus = i2c_master_bus_add_device(
            this->_busHandle,                                   // Bus handle
            &sensorConfig,                                      // Sensor config obj
            &newSensorRegistry.sensorHandle                     // Sensor handle in the temp registry
        );
        confirmStatus(addConfigStatus, "addSensorToBus: add sensor device");

        if (addConfigStatus == ESP_OK) {
            this->_registryMap.emplace(std::string(name), newSensorRegistry);
        }

        return addConfigStatus;
    }

    // Caller holds the bus mutex.
    // Stop all users of this device before removing it.
    esp_err_t removeSensorFromBus(std::string_view name, LockGuard& lock) {
        
        if (!lock.isMutexLocked()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "removeSensorFromBus: bus lock not held");
            return ESP_ERR_INVALID_ARG;
        }

        const auto it = _registryMap.find(std::string(name));
        if (it == _registryMap.end()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "removeSensorFromBus: sensor not registered");
            return ESP_ERR_INVALID_ARG;
        }

        const esp_err_t status =
            i2c_master_bus_rm_device(it->second.sensorHandle);
        confirmStatus(status, "removeSensorFromBus: remove sensor device");
        if (status == ESP_OK) {
            _registryMap.erase(it);
        }

        return status;
    }

    // A mutex lock is required, so pass through the lock to prove it is a valid selection
    inline esp_err_t selectMuxChannel (const std::string_view sensorName, LockGuard& lock) {
        // Select a target channel on the mux
        // NOTE: Use only if a mux exists for the I2CBus instance

        if (!lock.isMutexLocked()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "selectMuxChannel: bus lock not held");
            return ESP_ERR_INVALID_ARG;
        }

        const auto sensorIt = this->_registryMap.find(std::string(sensorName));

        if (sensorIt == this->_registryMap.end()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "selectMuxChannel: sensor not registered");
            return ESP_ERR_INVALID_ARG;
        }

        SensorRegistry& targetSensor = sensorIt->second;

        const bool isUnused = targetSensor.muxNumber == 0xFF / MUX_CHANNEL_CT;

        if (!isUnused && targetSensor.muxNumber >= N) {
            confirmStatus(ESP_ERR_INVALID_ARG, "selectMuxChannel: invalid mux index");
            return ESP_ERR_INVALID_ARG;
        }

        // The channel for the mux is invalid
        if (targetSensor.muxChannel > UINT_MUX_LENGTH) {
            confirmStatus(ESP_ERR_INVALID_ARG, "selectMuxChannel: invalid mux channel");
            return ESP_ERR_INVALID_ARG;
        }

        // Disconnect muxes before going to the next channel
        for (size_t i = 0; i < N; ++i) {
            if (!isUnused && i == targetSensor.muxNumber) {
                continue;
            }

            const esp_err_t status = setMux(i, 0);
            if (status != ESP_OK) {
                // DEBUG (mux check): a mux that will not take "all channels off"
                printf("MUX CHECK FAIL: %.*s: disabling mux 0x%02X failed: %s\n",
                       static_cast<int>(sensorName.size()), sensorName.data(),
                       static_cast<unsigned>(0x70 + i), esp_err_to_name(status));
                return status;
            }
        }

        if (isUnused) {
            return ESP_OK;
        }

        // Target channel
        uint8_t controlRegister = static_cast<uint8_t>(1 << targetSensor.muxChannel);

        // Transmit the data through a stored mux handle within i2c bus
        esp_err_t ret = setMux(targetSensor.muxNumber, controlRegister);

        if (ret != ESP_OK){
            // DEBUG (mux check): the target channel could not be selected
            printf("MUX CHECK FAIL: %.*s: select mux 0x%02X channel %u failed: %s\n",
                   static_cast<int>(sensorName.size()), sensorName.data(),
                   static_cast<unsigned>(0x70 + targetSensor.muxNumber),
                   static_cast<unsigned>(targetSensor.muxChannel), esp_err_to_name(ret));
            this->_errorStatus = ret;
        } else {
            this->_muxCurrentChannels.at(targetSensor.muxNumber) = targetSensor.muxChannel;
        }

        // Return status
        return ret;
    }

    esp_err_t resetMuxes(LockGuard& lock) {
        if (N == 0 || _gpioReset == GPIO_NUM_NC) {
            confirmStatus(ESP_ERR_INVALID_ARG, "resetMuxes: no mux or RESET GPIO");
            return ESP_ERR_INVALID_ARG;
        }

        if (lock.isMutexLocked()){
            if (!this->confirmStatus(gpio_set_level(_gpioReset, 0), "resetMuxes: set RESET low")) {
                return _errorStatus;
            }

            esp_rom_delay_us(10);

            if (!this->confirmStatus(gpio_set_level(_gpioReset, 1), "resetMuxes: set RESET high")) {
                return _errorStatus;
            }

            esp_rom_delay_us(10);
        } else {
            this->confirmStatus(ESP_ERR_INVALID_STATE, "resetMuxes: mutex lock not held");
            return ESP_ERR_INVALID_STATE;
        }
        return ESP_OK;
    }

    bool confirmStatus(esp_err_t status, const char* location) {
        // Report every failure, while retaining the first error in getStatus().
        if (status != ESP_OK) {
            // Print the Error in I2CBus, with location and status

            ESP_LOGE("I2CBus", "%s: %s",
                    location,
                    esp_err_to_name(status)
            );

            if (status == ESP_ERR_TIMEOUT || status == ESP_ERR_INVALID_STATE) {
                // Run a full bus reset with bad data collection
                i2c_master_bus_reset(this->_busHandle);
            }

            if (this->_errorStatus == ESP_OK) {
                this->_errorStatus = status;
            }
        }

        return status == ESP_OK;
    }

    // Getter for the status of the bus, based on esp_err_t
    esp_err_t getStatus() { return this->_errorStatus; }

    SemaphoreHandle_t& getMutex(){ return this->_busMutex; }

    bool containsSensor(std::string_view name) {
        return _registryMap.contains(std::string(name));
    }
    
    esp_err_t readRegister(const std::string_view name, const uint8_t regAddr, uint8_t *data, const size_t length, LockGuard& lock) {
        //Read the data within the register, returns an esp status of the sensor
        
        // Check if the caller has a valid mutex
        if (!lock.isMutexLocked()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "readRegister: bus lock not held");
            return ESP_ERR_INVALID_ARG;
        }

        // If the name of the sensor isn't in the registry, return the error
        if (!this->_registryMap.contains(std::string(name))) {
            confirmStatus(ESP_ERR_INVALID_ARG, "readRegister: sensor not registered");
            return ESP_ERR_INVALID_ARG;
        }
        
        SensorRegistry existingRegistry = this->_registryMap.at(std::string(name));

        //Write, return the success
        const esp_err_t status = i2c_master_transmit_receive(existingRegistry.sensorHandle, &regAddr, 1, data, length, 1000);
        confirmStatus(status, "readRegister: sensor transmit/receive");
        return status;
    }

    esp_err_t writeRegister(const std::string_view name, uint8_t regAddr, uint8_t data, LockGuard& lock) {
        //Write data at a specific register to the optical Sensor

        // Check if the caller has a valid mutex
        if (!lock.isMutexLocked()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "writeRegister: bus lock not held");
            return ESP_ERR_INVALID_ARG;
        }

        // If the name of the sensor isn't in the registry, return the error
        if (!this->_registryMap.contains(std::string(name))) {
            confirmStatus(ESP_ERR_INVALID_ARG, "writeRegister: sensor not registered");
            return ESP_ERR_INVALID_ARG;
        }

        SensorRegistry existingRegistry = this->_registryMap.at(std::string(name));

        uint8_t writeBuffer[2] = {regAddr, data};
        
        const esp_err_t status = i2c_master_transmit(existingRegistry.sensorHandle, writeBuffer, sizeof(writeBuffer), 1000);
        confirmStatus(status, "writeRegister: sensor transmit");
        return status;
    }

    template<size_t S>
    esp_err_t writeArrayRegister(const std::string_view name, const uint8_t regAddr, const uint8_t (&array)[S], LockGuard& lock) {
        // Write an array of any length to a target

        // Check if the caller has a valid mutex
        if (!lock.isMutexLocked()) {
            confirmStatus(ESP_ERR_INVALID_ARG, "writeArrayRegister: bus lock not held");
            return ESP_ERR_INVALID_ARG;
        }

        // If the name of the sensor isn't in the registry, return the error
        if (!this->_registryMap.contains(std::string(name))) {
            confirmStatus(ESP_ERR_INVALID_ARG, "writeArrayRegister: sensor not registered");
            return ESP_ERR_INVALID_ARG;
        }

        SensorRegistry existingRegistry = this->_registryMap.at(std::string(name));

        // Create the writeBuffer with the registry
        // as the first element
        uint8_t writeBuffer[S + 1]{regAddr};

        // Copy over the passed array
        std::memcpy(writeBuffer + 1, array, S);

        const esp_err_t status = i2c_master_transmit(existingRegistry.sensorHandle, writeBuffer, sizeof(writeBuffer), 1000);
        confirmStatus(status, "writeArrayRegister: sensor transmit");
        return status;
    }


private:

    // Caller holds the bus mutex through mux selection and the sensor transfer.
    // mask is the control byte: 0 disables all channels; 1u << channel selects one.
    esp_err_t setMux(size_t index, uint8_t mask) {
        if (index >= N) {
            confirmStatus(ESP_ERR_INVALID_ARG, "setMux: invalid mux index");
            return ESP_ERR_INVALID_ARG;
        }

        const i2c_master_dev_handle_t muxHandle = _muxHandles[index];
        if (muxHandle == nullptr) {
            confirmStatus(ESP_ERR_INVALID_STATE, "setMux: missing mux handle");
            return ESP_ERR_INVALID_STATE;
        }

        const esp_err_t status = i2c_master_transmit(muxHandle, &mask, 1, 1000);
        confirmStatus(status, "setMux: mux control transmit");
        return status;
    }

    // Handle for I2C bus
    i2c_master_bus_handle_t _busHandle = nullptr;

    // I2C Port and pins
    const gpio_num_t _gpioSCL{};
    const gpio_num_t _gpioSDA{};
    const gpio_num_t _gpioReset{};
    const i2c_port_t _i2cPort{};

    // Bus Mutex
    SemaphoreHandle_t _busMutex{};

    // Addresses and handles for each mux
    const std::array<uint8_t, N> _muxAddresses{};
    std::array<i2c_master_dev_handle_t, N> _muxHandles{};
    std::array<uint8_t, N> _muxCurrentChannels{};

    std::unordered_map<std::string, SensorRegistry> _registryMap{};
    
    // Status of the mux
    esp_err_t _errorStatus = ESP_OK;
    bool _intialized{false};
};
