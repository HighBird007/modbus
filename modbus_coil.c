#include "modbus_coil.h"

static rt_uint8_t modbus_coil_data[MODBUS_COIL_REG_NUM] = {0};

/**
 * @brief 多个线圈寄存器写入
 *
 * @param start_address 起始地址
 * @param reg_count 寄存器数量
 * @param data 数据
 */
void modbus_coil_multiple_write(rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint8_t *data)
{
    for (rt_uint16_t i = 0; i < reg_count; i++)
    {
        modbus_coil_data[start_address + i] = data[i];
    }
}

/**
 * @brief 单个线圈寄存器写入
 * @param address 写入地址
 * @param value 写入值
 */
void modbus_coil_single_write(rt_uint16_t address, rt_uint8_t value)
{
    modbus_coil_data[address] = value;
}

/**
 * @brief 读取单个线圈寄存器
 *
 * @param index 读取地址
 * @return uint8_t 读取值
 */
uint8_t modbus_coil_read(uint16_t index)
{
    return modbus_coil_data[index];
}
