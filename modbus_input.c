#include "modbus_input.h"

static uint16_t modbus_input_data[MODBUS_INPUT_REG_NUM] = {0};

/**
 * @brief 写入多个输入寄存器的值
 * 
 * @param start_address 起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 */
void modbus_input_multiple_write(uint16_t start_address, uint16_t reg_count, uint16_t *data)
{
    for (uint16_t i = 0; i < reg_count; i++)
    {
        modbus_input_data[start_address + i] = data[i];
    }
}

/**
 * @brief 写入单个输入寄存器的值
 * 
 * @param address 寄存器地址
 * @param value 写入的值
 */
void modbus_input_single_write(uint16_t address, uint16_t value)
{
    modbus_input_data[address] = value;
}

/**
 * @brief 读取单个输入寄存器的值
 * 
 * @param index 寄存器索引
 * @return uint16_t 返回输入寄存器的值
 */
uint16_t modbus_input_read(uint16_t index)
{
    return modbus_input_data[index];
}
