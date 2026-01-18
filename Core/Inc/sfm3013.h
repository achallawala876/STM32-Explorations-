#pragma once
#include <array>
#include <stdint.h>
#include "stm32f7xx_hal.h"

namespace sfm3013_sensor {

class sfm3013 {
    public:
        typedef enum {
            INIT_OK,
            PRODUCT_IDENTIFIER_ERROR,
            READ_OK,
            HAL_GAVE_ERROR,
            CRC_ERROR,
            UNKNOWN
        } SFM3013_status_t;

        typedef struct {
            int16_t flow;
            int16_t temperature;
            int16_t status_word;
            uint32_t timestamp;
            SFM3013_status_t measurement_status;
        } SFM3013_data_t;

        sfm3013(I2C_HandleTypeDef* i2c_handle) : i2c_handle_(i2c_handle) {}
        sfm3013(const sfm3013& other);
        ~sfm3013(void);

        SFM3013_status_t start(void);

        void read(void);

        int16_t get_flow(void) const {return data_.flow;}
        int16_t get_temperature(void) const {return data_.temperature;}
        int16_t get_status_word(void) const {return data_.status_word;}
        SFM3013_status_t get_measurement_status(void) const {return data_.measurement_status;}
        
    private:
        SFM3013_data_t data_;
        I2C_HandleTypeDef* i2c_handle_;
        static constexpr uint16_t sfm3013_i2c_address = 0x2F << 1;
        static constexpr std::array<uint8_t, 2> START_MEASUREMENT_COMMAND = {0x36, 0x08};

        static constexpr int FLOW_MSB = 0;
        static constexpr int FLOW_LSB = 1;
        static constexpr int FLOW_CRC = 2;
        static constexpr int TEMP_MSB = 3;
        static constexpr int TEMP_LSB = 4;
        static constexpr int TEMP_CRC = 5;
        static constexpr int STATUS_MSB = 6;
        static constexpr int STATUS_LSB = 7;
        static constexpr int STATUS_CRC = 8;

        uint8_t calculate_crc_8_(const uint8_t *data, int start_idx, int end_idx);
        bool is_crc_8_valid_(uint8_t &data_byte, uint8_t &crc_byte);
};
}