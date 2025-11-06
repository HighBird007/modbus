#include "modbus_input.h"

static uint16_t modbus_input_data[MODBUS_INPUT_REG_NUM] = {0};

void modbus_input_multiple_write(uint16_t start_address, uint16_t reg_count, uint16_t *data)
{
    for (uint16_t i = 0; i < reg_count; i++)
    {
        modbus_input_data[start_address + i] = data[i];
    }
}

void modbus_input_single_write(uint16_t address, uint16_t value)
{
    modbus_input_data[address] = value;
}

uint16_t modbus_input_read(uint16_t index)
{
    return modbus_input_data[index];
}
