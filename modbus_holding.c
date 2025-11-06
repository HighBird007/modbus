#include "modbus_holding.h"

static uint16_t modbus_holding_data[MODBUS_HOLDING_REG_NUM] = {0};

/**
 * @brief 写入多个保持寄存器
 * @param start_address 写入起始地址
 * @param reg_count 写入寄存器数量
 * @param data 写入数据指针
 */
void modbus_holding_multiple_write(uint16_t start_address, uint16_t reg_count, uint16_t *data)
{
    for (uint16_t i = 0; i < reg_count; i++)
    {
        modbus_holding_data[start_address + i] = data[i];
    }
}

/**
 * @brief 写入单个保持寄存器
 * 
 * @param address 寄存器地址
 * @param value 寄存器值
 */
void modbus_holding_single_write(uint16_t address, uint16_t value)
{
    modbus_holding_data[address] = value;
}

/**
 * @brief 读取保持寄存器数据
 * 
 * @param index 寄存器索引
 * @return uint16_t 返回寄存器内容
 */
uint16_t modbus_holding_read(uint16_t index)
{
    return modbus_holding_data[index];
}
