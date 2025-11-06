#include "modbus_discrete.h"

static uint8_t modbus_discrete_data[MODBUS_DISCRETE_REG_NUM] = {0};

void modbus_discrete_multiple_write(uint16_t start_address, uint16_t reg_count, uint8_t *data)
{
    for (rt_uint16_t i = 0; i < reg_count; i++)
    {
        modbus_discrete_data[start_address + i] = data[i];
    }
}

void modbus_discrete_single_write(uint16_t address, uint8_t value)
{
    modbus_discrete_data[address] = value;
}

uint8_t modbus_discrete_read(uint16_t index)
{
    return modbus_discrete_data[index];
}
