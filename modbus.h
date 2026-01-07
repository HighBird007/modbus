#ifndef __MODBUS_H__
#define __MODBUS_H__

#pragma anon_unions

#include "rtthread.h"
#include "modbus_config.h"
#include "modbus_coil.h"
#include "modbus_discrete.h"
#include "modbus_holding.h"
#include "modbus_input.h"

typedef enum
{
    MODBUS_COIL_REG,
    MODBUS_DISCRETE_REG,
    MODBUS_HOLDING_REG,
    MODBUS_INPUT_REG
} modbus_reg_t;

typedef enum
{
    MODBUS_OPERATION_READ,
    MODBUS_OPERATION_WRITE
} modbus_operation_t;

typedef enum
{
    MODBUS_EXCEPTION_NONE = 0x00,
    MODBUS_EXCEPTION_ILLEGAL_FUNCTION = 0x01,
    MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS = 0x02,
    MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE = 0x03,
    MODBUS_EXCEPTION_SERVER_DEVICE_FAILURE = 0x04
} modbus_exception_t;

typedef struct
{
    rt_uint8_t *msg_data;
    rt_uint16_t msg_length;
} modbus_tcp_message_t;

typedef struct
{
    rt_uint16_t transaction_id;
    rt_uint16_t protocol_id;
    rt_uint16_t msg_length;
    rt_uint8_t unit_id;
    rt_uint8_t function_code;
    rt_uint16_t start_address;
    rt_uint16_t reg_count;
    rt_uint16_t data;
    modbus_reg_t reg_type;
    modbus_operation_t operation;
    modbus_exception_t exception;
} modbus_tcp_message_info_t;

/**
 * @brief modbustcp消息解析函数
 * @param data 指向接收到的Modbus TCP消息的指针
 * @param length 消息的长度
 * @return modbus_tcp_message_t* 返回组装好的应答消息指针，解析失败返回RT_NULL
 * @warning 调用者在使用完返回的指针后需调用modbus_tcp_message_free释放内存
 * @see modbus_tcp_message_free
 */
modbus_tcp_message_t *modbus_tcp_message_interpretation(uint8_t *data, uint16_t length);

/**
 * @brief 释放modbus_tcp_message_t消息内存
 * @param msg 消息结构体指针
 */
void modbus_tcp_message_free(modbus_tcp_message_t *msg);

/**
 * @brief 该功能只负责读取线圈或离散输入的状态
 * @param type 寄存器类型（MODBUS_COIL_REG 或 MODBUS_DISCRETE_REG）
 * @param data 存储读取结果的数组
 * @param start_address 起始地址
 * @param reg_count 读取的寄存器数量
 * @return rt_err_t 返回RT_EOK表示读取成功，返回RT_ERROR表示读取失败
 */
rt_err_t modbus_bit_reg_read(modbus_reg_t type, rt_uint8_t *data, rt_uint16_t start_address, rt_uint16_t reg_count);

/**
 * @brief 该功能只负责写入线圈或离散输入的状态
 *
 * @param type 寄存器类型（MODBUS_COIL_REG 或 MODBUS_DISCRETE_REG）
 * @param start_address 寄存器起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 * @return rt_err_t 返回RT_EOK表示读取成功，返回RT_ERROR表示读取失败
 */
rt_err_t modbus_bit_reg_write(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint8_t *data);

/**
 * @brief 用于保持寄存器和输入寄存器的多寄存器读取操作
 *
 * @param type 寄存器类型（MODBUS_HOLDING_REG 或 MODBUS_INPUT_REG）
 * @param start_address 寄存器起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 * @return rt_err_t 返回RT_EOK表示读取成功，返回RT_ERROR表示读取失败
 */
rt_err_t modbus_halfword_reg_read(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint16_t *data);

/**
 * @brief 用于保持寄存器和输入寄存器的多寄存器写入操作
 *
 * @param type 寄存器类型（MODBUS_HOLDING_REG 或 MODBUS_INPUT_REG）
 * @param start_address 寄存器起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 * @return rt_err_t 返回RT_EOK表示写入成功，返回RT_ERROR表示写入失败
 */
rt_err_t modbus_halfword_reg_write(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint16_t *data);

#endif
