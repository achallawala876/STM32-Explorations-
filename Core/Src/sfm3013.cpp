#include "sfm3013.h" // STMCube clangd uses compile_commands.json in build directory to find the right headers for indexing into Drivers directory, and you need to include headers here
#include "stm32f7xx_hal.h"
#include "stm32f7xx_hal_i2c.h"

namespace sfm3013_sensor {

uint8_t sfm3013::calculate_crc_8_(const uint8_t *data, int start_idx, int end_idx) {
    uint8_t crc = 0xFF;
    for (uint8_t i = start_idx; i <= end_idx; ++i) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; ++j) {
            if (crc & 0x80) {
                crc = (uint8_t)(crc << 1) ^ 0x31;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

bool sfm3013::is_crc_8_valid_(uint8_t &data_byte, uint8_t &crc_byte) {
    return (data_byte == crc_byte);
}

sfm3013::SFM3013_status_t sfm3013::start(void) {
    if (HAL_OK != HAL_I2C_IsDeviceReady(i2c_handle_, sfm3013_i2c_address, 3, 2000)) { // what defines !HAL bro??
        return HAL_GAVE_ERROR;
    }

    // leave product/serial identifier for now

    // wtf is a const cast?
    if (HAL_OK != HAL_I2C_Master_Transmit(i2c_handle_, sfm3013_i2c_address, const_cast<uint8_t*>(START_MEASUREMENT_COMMAND.data()), 2, 1000)) {
        return HAL_GAVE_ERROR;
    }

    HAL_Delay(12); // 12 ms to start (ideally 30 for warm up)

    return INIT_OK;
}

void sfm3013::read(void) {
    sfm3013::SFM3013_status_t measurement_status = READ_OK; // thread safety considerations if you start updating data_ here? what is initial data_?
    
    std::array<uint8_t, 9> rx_buffer = {0};

    if (HAL_OK != HAL_I2C_Master_Receive(i2c_handle_, sfm3013_i2c_address, rx_buffer.data(), rx_buffer.size(), 2000)) 
    {
        measurement_status = HAL_GAVE_ERROR;
    }

    uint8_t calculated_crc_byte;
    
    // for loop, as we have the same logic
    calculated_crc_byte = calculate_crc_8_(rx_buffer.data(), FLOW_MSB, FLOW_LSB);
    if (is_crc_8_valid_(rx_buffer[FLOW_CRC], calculated_crc_byte)) 
    {
        data_.flow = ((int16_t)(((rx_buffer[FLOW_MSB] << 8) | rx_buffer[FLOW_LSB])) + 24576) / 170;  
    }

    else 
    {
        data_.flow = -1;
        measurement_status = CRC_ERROR;
    }

    calculated_crc_byte = calculate_crc_8_(rx_buffer.data(), TEMP_MSB, TEMP_LSB);
    if (is_crc_8_valid_(rx_buffer[TEMP_CRC], calculated_crc_byte)) 
    {
        data_.temperature = (int16_t)(((rx_buffer[TEMP_MSB] << 8) | rx_buffer[TEMP_LSB]) / 200);
    }

    else
    {
        data_.temperature = -1;
        measurement_status = CRC_ERROR;
    }

    calculated_crc_byte = calculate_crc_8_(rx_buffer.data(), STATUS_MSB, STATUS_LSB);
    if (is_crc_8_valid_(rx_buffer[STATUS_CRC], calculated_crc_byte)) 
    {
        data_.status_word = (int16_t)((rx_buffer[STATUS_MSB] << 8) | rx_buffer[STATUS_LSB]);
    }

    else
    {
        data_.status_word = -1;
        measurement_status = CRC_ERROR;
    }

    data_.timestamp = HAL_GetTick(); // tick in ms
    data_.measurement_status = measurement_status;

    // HAL_Delay(0.5); // recommended sfm3013 time between reads
    // but HAL_Delay only takes uint32_t ms, so we would need hardware timer implementation
}

} // namespace sfm3013_sensor