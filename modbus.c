/**
 * @file modbus.c
 * @author your name (you@domain.com)
 * @brief 只需要注意前5个函数就可以了 其余函数不必在意 当前版本不支持15 16 操作码
 * @version 0.1
 * @date 2025-11-06
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "modbus.h"

#define MODBUS_TCP_EXCEPTION_LENGTH 9
#define MODBUS_TCP_EXCEPTION_ILLEGAL_FUNCTION 0x01
#define MODBUS_TCP_EXCEPTION_OUT_OF_RANGE 0x02
#define MODBUS_TCP_EXCEPTION_DATA_VALUE_ERROR 0x03

#define MODBUS_TCP_MBAP_LENGTH 7
#define MODBUS_TCP_PROTOCOL_ID 0x0000
#define MODBUS_TCP_MESSAGE_MINIM_LENGTH 12

#define MODBUS_TCP_TRANSFER_ID_HIGH_INDEX 0
#define MODBUS_TCP_TRANSFER_ID_LOW_INDEX 1
#define MODBUS_TCP_PROTOCOL_ID_HIGH_INDEX 2
#define MODBUS_TCP_PROTOCOL_ID_LOW_INDEX 3
#define MODBUS_TCP_LENGTH_HIGH_INDEX 4
#define MODBUS_TCP_LENGTH_LOW_INDEX 5
#define MODBUS_TCP_UNIT_ID_INDEX 6
#define MODBUS_TCP_FUNCTION_CODE_INDEX 7
#define MODBUS_TCP_REG_START_ADDR_HIGH_INDEX 8
#define MODBUS_TCP_REG_START_ADDR_LOW_INDEX 9

#define MODBUS_TCP_READ_REG_COUNT_HIGH_INDEX 10
#define MODBUS_TCP_READ_REG_COUNT_LOW_INDEX 11

static rt_err_t modbus_message_valid(modbus_tcp_message_t *modbus_msg, modbus_tcp_message_info_t *msg_info);
static rt_err_t modbus_message_length_valid(rt_uint8_t *data, rt_uint16_t length);
static rt_err_t modbus_check_request_reg_address_valid(modbus_tcp_message_info_t *msg_info);

static rt_err_t modbus_bit_reg_read_cmd_message_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *buf);
static rt_err_t modbus_halfword_reg_read_cmd_message_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *buf);

static rt_uint8_t modbus_reg_to_byte_count(modbus_tcp_message_info_t *msg_info);

static modbus_tcp_message_t *modbus_tcp_reply_message_build(modbus_tcp_message_info_t *msg_info);

static modbus_tcp_message_t *modbus_reply_read_message_build(modbus_tcp_message_info_t *msg_info);
static modbus_tcp_message_t *modbus_reply_write_message_build(modbus_tcp_message_info_t *msg_info);
static modbus_tcp_message_t *modbus_exception_build(modbus_tcp_message_info_t *msg_info);

static rt_err_t modbus_mbap_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *msg);
static rt_err_t modbus_pdu_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *pdu);

static rt_err_t modbus_function_to_reg_type(modbus_tcp_message_info_t *msg_info);

/**
 * @brief modbustcp消息解析函数
 * @param data 指向接收到的Modbus TCP消息的指针
 * @param length 消息的长度
 * @return modbus_tcp_message_t* 返回组装好的应答消息指针，解析失败返回RT_NULL
 * @warning 调用者在使用完返回的指针后需调用modbus_tcp_message_free释放内存
 * @see modbus_tcp_message_free
 */
modbus_tcp_message_t *modbus_tcp_message_interpretation(uint8_t *data, uint16_t length)
{
    if (data == RT_NULL)
    {
        return RT_NULL;
    }
    modbus_tcp_message_t modbus_msg;
    modbus_msg.msg_data = data;
    modbus_msg.msg_length = length;
    modbus_tcp_message_info_t msg_info;
    if (modbus_message_valid(&modbus_msg, &msg_info) != RT_EOK)
    {
        return RT_NULL;
    }

    return modbus_tcp_reply_message_build(&msg_info);
}

/**
 * @brief 该功能只负责读取线圈或离散输入的状态
 * @param type 寄存器类型（MODBUS_COIL_REG 或 MODBUS_DISCRETE_REG）
 * @param data 存储读取结果的数组
 * @param start_address 起始地址
 * @param reg_count 读取的寄存器数量
 * @return rt_err_t 返回RT_EOK表示读取成功，返回RT_ERROR表示读取失败
 */
rt_err_t modbus_bit_reg_read(modbus_reg_t type,
                             rt_uint8_t *data,
                             rt_uint16_t start_address,
                             rt_uint16_t reg_count)
{

    if (type == MODBUS_COIL_REG)
    {
        if (start_address + reg_count > MODBUS_COIL_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds coil register bounds. start_address=%u, reg_count=%u, max=%u\n", start_address, reg_count, MODBUS_COIL_REG_NUM);
            return RT_ERROR;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_coil_read(start_address + i);
        }
    }
    else if (type == MODBUS_DISCRETE_REG)
    {
        if ((start_address + reg_count) > MODBUS_DISCRETE_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds discrete register bounds. start_address=%u, reg_count=%u, max=%u\n", start_address, reg_count, MODBUS_DISCRETE_REG_NUM);
            return RT_ERROR;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_discrete_read(start_address + i);
        }
    }
    else
    {
        rt_kprintf("Invalid register type or address range for read operation.\n");
        return RT_ERROR;
    }
    return RT_EOK;
}

/**
 * @brief 该功能只负责写入线圈或离散输入的状态
 *
 * @param type 寄存器类型（MODBUS_COIL_REG 或 MODBUS_DISCRETE_REG）
 * @param start_address 寄存器起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 * @return rt_err_t 返回RT_EOK表示读取成功，返回RT_ERROR表示读取失败
 */
rt_err_t modbus_bit_reg_write(modbus_reg_t type,
                              rt_uint16_t start_address,
                              rt_uint16_t reg_count,
                              rt_uint8_t *data)
{
    if (data == NULL)
    {
        rt_kprintf("error: Data pointer is NULL.\n");
        return RT_ERROR;
    }

    if (MODBUS_COIL_REG == type)
    {
        if (start_address + reg_count > MODBUS_COIL_REG_NUM)
        {
            rt_kprintf("error: Write exceeds coil register bounds.\n");
            return RT_ERROR;
        }
        modbus_coil_multiple_write(start_address, reg_count, data);
    }
    else if (MODBUS_DISCRETE_REG == type)
    {
        if (start_address + reg_count > MODBUS_DISCRETE_REG_NUM)
        {
            rt_kprintf("error: Write exceeds discrete register bounds.\n");
            return RT_ERROR;
        }
        modbus_discrete_multiple_write(start_address, reg_count, data);
    }
    else
    {
        rt_kprintf("error: Invalid register type for write operation.\n");
        return RT_ERROR;
    }
    return RT_EOK;
}

/**
 * @brief 用于保持寄存器和输入寄存器的多寄存器读取操作
 *
 * @param type 寄存器类型（MODBUS_HOLDING_REG 或 MODBUS_INPUT_REG）
 * @param start_address 寄存器起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 * @return rt_err_t 返回RT_EOK表示读取成功，返回RT_ERROR表示读取失败
 */
rt_err_t modbus_halfword_reg_read(modbus_reg_t type,
                                  rt_uint16_t start_address,
                                  rt_uint16_t reg_count,
                                  rt_uint16_t *data)
{
    if (data == NULL)
    {
        rt_kprintf("error: Data pointer is NULL.\n");
        return RT_ERROR;
    }

    if (MODBUS_HOLDING_REG == type)
    {
        if ((start_address + reg_count) > MODBUS_HOLDING_REG_NUM)
        {
            rt_kprintf("error: Write exceeds holding register bounds.\n");
            return RT_ERROR;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_holding_read(start_address + i);
        }
    }
    else if (MODBUS_INPUT_REG == type)
    {
        if ((start_address + reg_count) > MODBUS_INPUT_REG_NUM)
        {
            rt_kprintf("error: Write exceeds input register bounds.\n");
            return RT_ERROR;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_input_read(start_address + i);
        }
    }
    else
    {
        rt_kprintf("error: Invalid register type \n");
        return RT_ERROR;
    }
    return RT_EOK;
}
/**
 * @brief 用于保持寄存器和输入寄存器的多寄存器写入操作
 *
 * @param type 寄存器类型（MODBUS_HOLDING_REG 或 MODBUS_INPUT_REG）
 * @param start_address 寄存器起始地址
 * @param reg_count 寄存器数量
 * @param data 数据指针
 * @return rt_err_t 返回RT_EOK表示写入成功，返回RT_ERROR表示写入失败
 */
rt_err_t modbus_halfword_reg_write(modbus_reg_t type,
                                   rt_uint16_t start_address,
                                   rt_uint16_t reg_count,
                                   rt_uint16_t *data)
{
    if (data == NULL)
    {
        rt_kprintf("error: Data pointer is NULL.\n");
        return RT_ERROR;
    }

    if (MODBUS_HOLDING_REG == type)
    {
        if (start_address + reg_count > MODBUS_HOLDING_REG_NUM)
        {
            rt_kprintf("error: Write exceeds holding register bounds.\n");
            return RT_ERROR;
        }
        modbus_holding_multiple_write(start_address, reg_count, data);
    }
    else if (MODBUS_INPUT_REG == type)
    {
        if (start_address + reg_count > MODBUS_INPUT_REG_NUM)
        {
            rt_kprintf("error: Write exceeds input register bounds.\n");
            return RT_ERROR;
        }
        modbus_input_multiple_write(start_address, reg_count, data);
    }
    else
    {
        rt_kprintf("error: Invalid register type for write operation.\n");
        return RT_ERROR;
    }
    return RT_EOK;
}

/**
 * @brief 释放modbus_tcp_message_t消息内存
 * @param msg 消息结构体指针
 */
void modbus_tcp_message_free(modbus_tcp_message_t *msg)
{
    if (msg != RT_NULL)
    {
        rt_free(msg->msg_data);
        rt_free(msg);
    }
    else
    {
        rt_kprintf("warning: modbus_tcp_message_free: msg is RT_NULL\n");
    }
}

/**
 * @brief 校验Modbus消息的有效性
 *
 * @param modbus_msg 指向modbus_tcp_message_t结构体的指针
 * @param msg_info 指向modbus_tcp_message_info_t结构体的指针
 * @return rt_err_t 无论消息正确与否均返回RT_EOK，只有在发生致命错误时才返回RT_ERROR，错误信息通过msg_info中的exception字段传递
 */
static rt_err_t modbus_message_valid(modbus_tcp_message_t *modbus_msg, modbus_tcp_message_info_t *msg_info)
{
    // 只有致命错误才会返回RT_ERROR 其他错误均返回RT_EOK，错误信息通过msg_info中的exception字段传递
    if (msg_info == RT_NULL)
    {
        return RT_EINVAL;
    }
    rt_uint8_t *data = modbus_msg->msg_data;
    if (modbus_message_length_valid(data, modbus_msg->msg_length) != RT_EOK)
    {
        msg_info->exception = MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE;
        return RT_EOK;
    }

    msg_info->transaction_id = (data[MODBUS_TCP_TRANSFER_ID_HIGH_INDEX] << 8) | data[MODBUS_TCP_TRANSFER_ID_LOW_INDEX];
    msg_info->protocol_id = (data[MODBUS_TCP_PROTOCOL_ID_HIGH_INDEX] << 8) | data[MODBUS_TCP_PROTOCOL_ID_LOW_INDEX];
    msg_info->msg_length = (data[MODBUS_TCP_LENGTH_HIGH_INDEX] << 8) | data[MODBUS_TCP_LENGTH_LOW_INDEX];
    msg_info->unit_id = data[MODBUS_TCP_UNIT_ID_INDEX];
    msg_info->function_code = data[MODBUS_TCP_FUNCTION_CODE_INDEX];
    msg_info->start_address = (data[MODBUS_TCP_REG_START_ADDR_HIGH_INDEX] << 8) | data[MODBUS_TCP_REG_START_ADDR_LOW_INDEX];

    modbus_function_to_reg_type(msg_info);

    if (msg_info->function_code >= 0x01 && msg_info->function_code <= 0x04)
    {
        msg_info->reg_count = (data[MODBUS_TCP_READ_REG_COUNT_HIGH_INDEX] << 8) | data[MODBUS_TCP_READ_REG_COUNT_LOW_INDEX];
        msg_info->operation = MODBUS_OPERATION_READ;
    }
    else if (msg_info->function_code == 0x05 || msg_info->function_code == 0x06)
    {
        msg_info->reg_count = 1;
        msg_info->operation = MODBUS_OPERATION_WRITE;
        msg_info->data = (rt_uint16_t)((data[10] << 8) | data[11]);
    }

    if (modbus_check_request_reg_address_valid(msg_info) != RT_EOK)
    {
        return RT_EOK;
    }

    return RT_EOK;
}

/**
 * @brief 校验Modbus消息长度是否有效
 *
 * @param data 指向Modbus消息的指针
 * @param length 消息的长度
 * @return rt_err_t 返回RT_EOK表示长度有效，返回RT_ERROR表示长度无效
 */
static rt_err_t modbus_message_length_valid(rt_uint8_t *data,
                                            rt_uint16_t length)
{
    if (data == RT_NULL || length < MODBUS_TCP_MESSAGE_MINIM_LENGTH)
    {
        return RT_ERROR;
    }

    rt_uint16_t pkg_length = (data[4] << 8) | data[5];
    if (pkg_length != length - MODBUS_TCP_MBAP_LENGTH + 1)
    {
        return RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief 校验Modbus请求的寄存器地址和数量是否有效
 *
 * @param type 寄存器类型
 * @param start_address 寄存器起始地址
 * @param reg_count 寄存器数量
 * @return rt_err_t 返回RT_EOK表示无错误，返回RT_ERROR表示出现错误
 */
static rt_err_t modbus_check_request_reg_address_valid(modbus_tcp_message_info_t *msg_info)
{
    rt_uint16_t reg_num = msg_info->start_address + msg_info->reg_count;
    msg_info->exception = MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    if (msg_info->reg_type == MODBUS_COIL_REG && reg_num > MODBUS_COIL_REG_NUM)
    {
        return RT_ERROR;
    }
    else if (msg_info->reg_type == MODBUS_DISCRETE_REG && reg_num > MODBUS_DISCRETE_REG_NUM)
    {
        return RT_ERROR;
    }
    else if (msg_info->reg_type == MODBUS_HOLDING_REG && reg_num > MODBUS_HOLDING_REG_NUM)
    {
        return RT_ERROR;
    }
    else if (msg_info->reg_type == MODBUS_INPUT_REG && reg_num > MODBUS_INPUT_REG_NUM)
    {
        return RT_ERROR;
    }
    msg_info->exception = MODBUS_EXCEPTION_NONE;
    return RT_EOK;
}

/**
 * @brief 计算寄存器类型对应的字节数
 *
 * @param type 寄存器类型
 * @param reg_count 寄存器数量
 * @return rt_uint8_t 返回对应的字节数
 */
static rt_uint8_t modbus_reg_to_byte_count(modbus_tcp_message_info_t *msg_info)
{
    rt_uint8_t byte_count = 0;

    if (msg_info->reg_type == MODBUS_COIL_REG || msg_info->reg_type == MODBUS_DISCRETE_REG)
    {
        byte_count = (msg_info->reg_count + 7) / 8; // 计算字节数: (数量+7)/8
    }
    else if (msg_info->reg_type == MODBUS_HOLDING_REG || msg_info->reg_type == MODBUS_INPUT_REG)
    {
        byte_count = msg_info->reg_count * 2; // 计算字节数: 数量*2
    }

    return byte_count;
}

/**
 * @brief 将功能码转换为寄存器类型
 * @param msg_info 指向modbus_tcp_message_info_t结构体的指针
 */
static rt_err_t modbus_function_to_reg_type(modbus_tcp_message_info_t *msg_info)
{
    switch (msg_info->function_code)
    {
    case 0x01:
    case 0x05:
        msg_info->reg_type = MODBUS_COIL_REG;
        break;
    case 0x02:
        msg_info->reg_type = MODBUS_DISCRETE_REG;
        break;
    case 0x03:
    case 0x06:
        msg_info->reg_type = MODBUS_HOLDING_REG;
        break;
    case 0x04:
        msg_info->reg_type = MODBUS_INPUT_REG;
        break;
    default:
        msg_info->exception = MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }
    return RT_EOK;
}

/**
 * @brief 组装Modbus异常响应消息
 *
 * @param msg 指向存储异常响应消息的缓冲区
 * @param transaction_id 事务ID
 * @param protocol_id 协议ID
 * @param unit_id 单元ID
 * @param func_code 功能码
 * @param exception_code 异常码
 * @return rt_uint8_t 返回异常响应消息的长度
 */
static modbus_tcp_message_t *modbus_exception_build(modbus_tcp_message_info_t *msg_info)
{
    if (msg_info == RT_NULL)
    {
        return RT_NULL;
    }
    modbus_tcp_message_t *msg = rt_calloc(1, sizeof(modbus_tcp_message_t));
    msg->msg_data = rt_calloc(1, MODBUS_TCP_EXCEPTION_LENGTH);
    if (msg->msg_data == RT_NULL)
    {
        rt_kprintf("Modbus TCP Memory Allocation Failed!\n");
        return RT_NULL;
    }
    modbus_mbap_build(msg_info, msg->msg_data);
    modbus_pdu_build(msg_info, msg->msg_data + MODBUS_TCP_MBAP_LENGTH);
    msg->msg_length = MODBUS_TCP_EXCEPTION_LENGTH;
    return msg;
}

/**
 * @brief 组装Modbus读取响应消息
 *
 * @param msg_info 指向modbus_tcp_message_info_t结构体的指针
 * @return modbus_tcp_message_t* 返回指向组装好的Modbus TCP消息的指针，如果发生内存分配失败则返回RT_NULL
 */
static modbus_tcp_message_t *modbus_reply_read_message_build(modbus_tcp_message_info_t *msg_info)
{
    if (msg_info == RT_NULL)
    {
        return RT_NULL;
    }
    rt_uint8_t pdu_length = 1 + 1 + modbus_reg_to_byte_count(msg_info);
    modbus_tcp_message_t *msg = rt_calloc(1, sizeof(modbus_tcp_message_t));
    msg->msg_data = rt_calloc(1, MODBUS_TCP_MBAP_LENGTH + pdu_length);
    if (msg == RT_NULL || msg->msg_data == RT_NULL)
    {
        rt_kprintf("Modbus TCP Memory Allocation Failed!\n");
        rt_free(msg->msg_data);
        rt_free(msg);
        return RT_NULL;
    }
    modbus_mbap_build(msg_info, msg->msg_data);
    modbus_pdu_build(msg_info, msg->msg_data + MODBUS_TCP_MBAP_LENGTH);
    msg->msg_length = MODBUS_TCP_MBAP_LENGTH + pdu_length;
    return msg;
}

/**
 * @brief 组装Modbus写入响应消息并更新寄存器值
 *
 * @param msg_info 指向modbus_tcp_message_info_t结构体的指针
 * @return modbus_tcp_message_t* 返回指向组装好的Modbus TCP消息的指针，如果发生内存分配失败则返回RT_NULL
 */
static modbus_tcp_message_t *modbus_reply_write_message_build(modbus_tcp_message_info_t *msg_info)
{
    if (msg_info == RT_NULL)
    {
        return RT_NULL;
    }
    modbus_tcp_message_t *msg = rt_calloc(1, sizeof(modbus_tcp_message_t));
    msg->msg_data = rt_calloc(1, MODBUS_TCP_MBAP_LENGTH + 5);
    if (msg == RT_NULL || msg->msg_data == RT_NULL)
    {
        rt_kprintf("Modbus TCP Memory Allocation Failed!\n");
        rt_free(msg->msg_data);
        rt_free(msg);
        return RT_NULL;
    }
    modbus_mbap_build(msg_info, msg->msg_data);
    modbus_pdu_build(msg_info, msg->msg_data + MODBUS_TCP_MBAP_LENGTH);
    msg->msg_length = MODBUS_TCP_MBAP_LENGTH + 5;

    if (msg_info->reg_type == MODBUS_COIL_REG)
    {
        modbus_bit_reg_write(msg_info->reg_type, msg_info->start_address, msg_info->reg_count, msg_info->data == 0xFF00 ? (rt_uint8_t[]){1} : (rt_uint8_t[]){0});
    }
    else if (msg_info->reg_type == MODBUS_HOLDING_REG)
    {
        modbus_halfword_reg_write(msg_info->reg_type, msg_info->start_address, msg_info->reg_count, &msg_info->data);
    }

    return msg;
}

/**
 * @brief 组装Modbus MBAP头部
 *
 * @param msg 指向存储MBAP头部的缓冲区
 * @param transaction_id 事务ID
 * @param protocol_id 协议ID
 * @param length 长度
 * @param unit_id 单元ID
 * @return rt_err_t 返回RT_EOK表示组装成功，返回RT_ERROR表示参数无效
 */
static rt_err_t modbus_mbap_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *msg)
{
    if (msg_info == RT_NULL)
    {
        return RT_ERROR;
    }
    msg[0] = (msg_info->transaction_id >> 8) & 0xFF; // 事务ID 高位
    msg[1] = msg_info->transaction_id & 0xFF;        // 事务ID 低位
    msg[2] = (msg_info->protocol_id >> 8) & 0xFF;    // 协议ID 高位
    msg[3] = msg_info->protocol_id & 0xFF;           // 协议ID 低位
    msg[4] = (msg_info->msg_length >> 8) & 0xFF;     // 长度 高位
    msg[5] = msg_info->msg_length & 0xFF;            // 长度 低位
    msg[6] = msg_info->unit_id;                      // 单元ID
    return RT_EOK;
}

/**
 * @brief 组装Modbus PDU
 *
 * @param pdu 指向存储PDU的缓冲区
 * @param func_code 功能码
 * @param start_address 起始地址
 * @param reg_count 寄存器数量
 * @return rt_err_t 返回RT_EOK表示组装成功，返回RT_ERROR表示参数无效
 */
static rt_err_t modbus_pdu_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *msg)
{
    if (msg == RT_NULL)
    {
        return RT_EINVAL;
    }

    if (msg_info->exception != MODBUS_EXCEPTION_NONE)
    {
        msg[0] = msg_info->function_code | 0x80; // 异常响应功能码
        msg[1] = msg_info->exception;            // 异常码
        return RT_EOK;
    }

    // 写操作直接返回功能码、起始地址和寄存器数量
    if (msg_info->operation == MODBUS_OPERATION_WRITE)
    {
        msg[0] = msg_info->function_code;
        msg[1] = (msg_info->start_address >> 8) & 0xFF; // 起始地址 高位
        msg[2] = msg_info->start_address & 0xFF;        // 起始地址 低位
        msg[3] = (msg_info->data >> 8) & 0xFF;          // 寄存器数量 高位
        msg[4] = msg_info->data & 0xFF;                 // 寄存器数量 低位
        return RT_EOK;
    }

    modbus_reg_t reg_type = msg_info->reg_type;

    msg[0] = msg_info->function_code;
    msg[1] = modbus_reg_to_byte_count(msg_info);

    if (reg_type == MODBUS_COIL_REG || reg_type == MODBUS_DISCRETE_REG)
    {
        modbus_bit_reg_read_cmd_message_build(msg_info, msg + 2);
    }
    else if (reg_type == MODBUS_HOLDING_REG || reg_type == MODBUS_INPUT_REG)
    {
        modbus_halfword_reg_read_cmd_message_build(msg_info, msg + 2);
    }
    return RT_EOK;
}

/**
 * @brief 适用于组装读取线圈或离散输入的响应消息
 * @details 根据传入的寄存器类型、起始地址和寄存器数量，组装相应的响应消息。
 *          该函数会根据寄存器类型调用相应的读取函数，并将结果存储在buf中。
 * @param type 寄存器类型（MODBUS_COIL_REG 或 MODBUS_DISCRETE_REG）
 * @param buf 存储响应消息的缓冲区
 * @param start_address 起始地址
 * @param reg_count 读取的寄存器数量
 * @return 返回组装的消息长度
 * @note 该函数假设寄存器的数量不会超过预定义的最大值。
 *       如果超过了最大值，将不会进行读取操作，并打印错误信息。
 *      该函数不处理写入操作。
 */
static rt_err_t modbus_bit_reg_read_cmd_message_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *buf)
{
    rt_uint16_t byte_count = (msg_info->reg_count + 7) / 8;
    rt_uint16_t reg_num = msg_info->start_address + msg_info->reg_count;

    if ((msg_info->reg_type == MODBUS_COIL_REG && reg_num > MODBUS_COIL_REG_NUM) ||
        (msg_info->reg_type == MODBUS_DISCRETE_REG && reg_num > MODBUS_DISCRETE_REG_NUM))
    {
        rt_kprintf("error %s: out of range.\n", __FUNCTION__);
        return RT_ERROR;
    }

    for (rt_uint16_t i = 0; i < byte_count; i++)
    {
        buf[i] = 0;
        for (rt_uint8_t j = 0; j < 8 && (j + 8 * i) < msg_info->reg_count; j++)
        {
            rt_uint16_t addr = msg_info->start_address + i * 8 + j;

            if (msg_info->reg_type == MODBUS_COIL_REG)
            {
                if (modbus_coil_read(addr))
                    buf[i] |= (1 << j);
            }
            else if (msg_info->reg_type == MODBUS_DISCRETE_REG)
            {
                if (modbus_discrete_read(addr))
                    buf[i] |= (1 << j);
            }
        }
    }
    return RT_EOK;
}

/**
 * @brief 组装Modbus半字寄存器读取响应消息
 *
 * @param type 寄存器类型（MODBUS_HOLDING_REG 或 MODBUS_INPUT_REG）
 * @param buf 存储响应消息的缓冲区
 * @param start_address 起始地址
 * @param reg_count 读取的寄存器数量
 * @return rt_err_t
 */
static rt_err_t modbus_halfword_reg_read_cmd_message_build(modbus_tcp_message_info_t *msg_info, rt_uint8_t *buf)
{
    rt_uint16_t reg_num = msg_info->start_address + msg_info->reg_count;

    if ((msg_info->reg_type == MODBUS_HOLDING_REG && reg_num > MODBUS_HOLDING_REG_NUM) ||
        (msg_info->reg_type == MODBUS_INPUT_REG && reg_num > MODBUS_INPUT_REG_NUM))
    {
        rt_kprintf("error %s: out of range.\n", __FUNCTION__);
        return RT_ERROR;
    }

    for (rt_uint16_t i = 0; i < msg_info->reg_count; i++)
    {
        rt_uint16_t addr = msg_info->start_address + i;
        rt_uint16_t value = 0;

        if (msg_info->reg_type == MODBUS_HOLDING_REG)
        {
            value = modbus_holding_read(addr);
        }
        else if (msg_info->reg_type == MODBUS_INPUT_REG)
        {
            value = modbus_input_read(addr);
        }

        buf[i * 2] = value >> 8;       // High byte
        buf[i * 2 + 1] = value & 0xFF; // Low byte
    }
    return RT_EOK;
}

/**
 * @brief 组装Modbus TCP响应消息
 *
 * @param msg_info 指向modbus_tcp_message_info_t结构体的指针
 * @return modbus_tcp_message_t* 返回指向组装好的Modbus TCP消息的指针，如果发生内存分配失败则返回RT_NULL
 */
static modbus_tcp_message_t *modbus_tcp_reply_message_build(modbus_tcp_message_info_t *msg_info)
{
    if (msg_info->exception != MODBUS_EXCEPTION_NONE)
    {
        return modbus_exception_build(msg_info); // 异常码0x02：非法数据地址
    }

    if (msg_info->operation == MODBUS_OPERATION_READ)
    {
        return modbus_reply_read_message_build(msg_info);
    }
    else if (msg_info->operation == MODBUS_OPERATION_WRITE)
    {
        return modbus_reply_write_message_build(msg_info);
    }
    return RT_NULL;
}
