#include "modbus_discrete.h"

static uint8_t modbus_discrete_data[MODBUS_DISCRETE_REG_NUM] = {0};

/**
 * @brief 写入多个离散输入寄存器的值
 * 
 * @param start_address 起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 */
void modbus_discrete_multiple_write(uint16_t start_address, uint16_t reg_count, uint8_t *data)
{
    for (rt_uint16_t i = 0; i < reg_count; i++)
    {
        modbus_discrete_data[start_address + i] = data[i];
    }
}

/**
 * @brief 写入单个离散输入寄存器的值
 * 
 * @param address 寄存器地址
 * @param value 写入的值
 */
void modbus_discrete_single_write(uint16_t address, uint8_t value)
{
    modbus_discrete_data[address] = value;
}

/**
 * @brief 读取单个离散输入寄存器的值
 * 
 * @param index 寄存器索引
 * @return uint8_t 返回离散输入寄存器的值
 */
uint8_t modbus_discrete_read(uint16_t index)
{
    return modbus_discrete_data[index];
}
