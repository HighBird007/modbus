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

#define MODBUS_SLAVE_ID 0x01
#define MODBUS_SEND_BUF_SIZE 256

static rt_uint16_t msg_order;
static rt_uint16_t msg_protocol;
static rt_uint16_t msg_length;
static rt_uint8_t slave_id;
static rt_uint8_t function_code;
static rt_uint16_t start_address;
static rt_uint16_t reg_count;

static rt_uint8_t modbus_send_buf[MODBUS_SEND_BUF_SIZE];

static rt_uint16_t modbus_bit_reg_read_cmd_message_build(modbus_reg_t type, rt_uint8_t *buf, rt_uint16_t start_address, rt_uint16_t reg_count);
static rt_uint16_t modbus_halfword_reg_read_cmd_message_build(modbus_reg_t type, rt_uint8_t *buf, rt_uint16_t start_address, rt_uint16_t reg_count);
static rt_uint8_t modbus_function_0x05_handle(rt_uint8_t *data, rt_uint32_t length);
static rt_uint8_t modbus_function_0x06_handle(rt_uint8_t *data, rt_uint32_t length);

/**
 *   @brief  Send Modbus message
 *   @details 这里封装了一层函数，本质上modbus并不关心具体的发送方式
 *          只需要将数据发送出去即可。
 */
__WEAK void modbus_message_send(rt_uint8_t *data, rt_uint32_t length)
{

}

/**
 * @brief 该功能只负责读取线圈或离散输入的状态
 * @details 根据传入的类型和起始地址读取相应的寄存器值，并将结果存储在data数组中。
 * @param type 寄存器类型（MODBUS_COIL_REG 或 MODBUS_DISCRETE_REG）
 * @param data 存储读取结果的数组
 * @param start_address 起始地址
 * @param reg_count 读取的寄存器数量
 * @note 该函数假设寄存器的数量不会超过预定义的最大值。
 *       如果超过了最大值，将不会进行读取操作，并打印错误信息。
 * @attention 该功能不作为Modbus协议组装的函数，只作为应用程序读取数据
 */
void modbus_bit_reg_read(modbus_reg_t type, rt_uint8_t *data, rt_uint16_t start_address, rt_uint16_t reg_count)
{

    if ((type == MODBUS_COIL_REG))
    {
        if (start_address + reg_count > MODBUS_COIL_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds coil register bounds. start_address=%u, reg_count=%u, max=%u\n", start_address, reg_count, MODBUS_COIL_REG_NUM);
            return;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_coil_read(start_address + i);
        }
    }
    else if ((type == MODBUS_DISCRETE_REG))
    {
        if ((start_address + reg_count) > MODBUS_DISCRETE_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds discrete register bounds. start_address=%u, reg_count=%u, max=%u\n", start_address, reg_count, MODBUS_DISCRETE_REG_NUM);
            return;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_discrete_read(start_address + i);
        }
    }
    else
    {
        rt_kprintf("Invalid register type or address range for read operation.\n");
    }
}

void modbus_bit_reg_write(modbus_reg_t type, uint16_t start_address, uint16_t reg_count, uint8_t *data)
{
    if (data == NULL)
    {
        rt_kprintf("Error: Data pointer is NULL.\n");
        return;
    }

    if (type == MODBUS_COIL_REG)
    {
        if (start_address + reg_count > MODBUS_COIL_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds coil register bounds.\n");
            return;
        }
        modbus_coil_write(start_address, reg_count, data);
    }
    else if (type == MODBUS_DISCRETE_REG)
    {
        if (start_address + reg_count > MODBUS_DISCRETE_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds discrete register bounds.\n");
            return;
        }
        modbus_discrete_write(start_address, reg_count, data);
    }
    else
    {
        rt_kprintf("Invalid register type for write operation.\n");
    }
}

void modbus_halfword_reg_read(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint16_t *data)
{
    if (data == NULL)
    {
        rt_kprintf("Error: Data pointer is NULL.\n");
        return;
    }

    if ((type == MODBUS_HOLDING_REG))
    {
        if ((start_address + reg_count) > MODBUS_HOLDING_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds holding register bounds.\n");
            return;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_holding_read(start_address + i);
        }
    }
    else if ((type == MODBUS_INPUT_REG))
    {
        if ((start_address + reg_count) > MODBUS_INPUT_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds input register bounds.\n");
            return;
        }

        for (uint16_t i = 0; i < reg_count; i++)
        {
            data[i] = modbus_input_read(start_address + i);
        }
    }
    else
    {
        rt_kprintf("Invalid register type \n");
    }
}

void modbus_halfword_reg_write(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint16_t *data)
{
    if (data == NULL)
    {
        rt_kprintf("Error: Data pointer is NULL.\n");
        return;
    }

    if (type == MODBUS_HOLDING_REG)
    {
        if (start_address + reg_count > MODBUS_HOLDING_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds holding register bounds.\n");
            return;
        }
        modbus_holding_write(start_address, reg_count, data);
    }
    else if (type == MODBUS_INPUT_REG)
    {
        if (start_address + reg_count > MODBUS_INPUT_REG_NUM)
        {
            rt_kprintf("Error: Write exceeds input register bounds.\n");
            return;
        }
        modbus_input_write(start_address, reg_count, data);
    }
    else
    {
        rt_kprintf("Invalid register type for write operation.\n");
    }
}
/**
 * @brief modbus解析并组装消息
 * @details 将接收到的Modbus TCP消息进行解析，并根据功能码调用相应的处理函数。
 *         该函数会检查消息的协议标识、长度和从站ID是否正确。
 *        然后根据功能码调用相应的处理函数，并组装响应消息。
 *       最后返回组装好的响应消息的长度。
 * @param data 接收到的Modbus TCP消息
 * @param length 消息的长度
 * @return 返回组装好的响应消息的长度，如果解析失败则返回0
 * @note 该函数假设消息的格式符合Modbus TCP协议规范。
 */
rt_uint16_t modbus_tcp_message_interpretation(rt_uint8_t *data, rt_uint32_t length)
{
    if (length < 12 || data == RT_NULL)
    {
        rt_kprintf("Modbus TCP message too short, length = %d or data is NULL \n", length);
        return 0;
    }
    msg_order = data[0] << 8 | data[1];
    msg_protocol = data[2] << 8 | data[3];
    msg_length = data[4] << 8 | data[5];
    slave_id = data[6];
    function_code = data[7];
    start_address = (data[8] << 8) | data[9];
    reg_count = (data[10] << 8) | data[11];
    msg_length = data[4] << 8 | data[5];
    slave_id = data[6];
    function_code = data[7];
    start_address = (data[8] << 8) | data[9];
    reg_count = (data[10] << 8) | data[11];

    // The value '6' here refers to the Modbus TCP protocol header length (Transaction ID, Protocol ID, Length, Unit ID)
    if (msg_length != length - 6)
    {
        rt_kprintf("Modbus TCP Length Error!\n");
        return 0;
    }

    if (slave_id != MODBUS_SLAVE_ID)
    {
        rt_kprintf("Modbus TCP Slave ID Error!\n");
        return 0;
    }

    modbus_send_buf[0] = data[0]; // Transaction ID high byte
    modbus_send_buf[1] = data[1]; // Transaction ID low byte
    modbus_send_buf[2] = 0x00;    // Protocol ID high byte
    modbus_send_buf[3] = 0x00;    // Protocol ID low byte
    // 4 5 存放长度 后续会更新
    modbus_send_buf[6] = MODBUS_SLAVE_ID; // Unit ID
    modbus_send_buf[7] = function_code;   // Function Code (Read Coils)

    rt_uint16_t len = 0;
    switch (function_code)
    {
    case 0x01:
    case 0x02:
        len = modbus_bit_reg_read_cmd_message_build(function_code == 0x01 ? MODBUS_COIL_REG : MODBUS_DISCRETE_REG, &modbus_send_buf[9], start_address, reg_count);
        modbus_send_buf[8] = len;
        len += 3;                      // 等于消息体的总长 不包含TCP头消息体长度 总长度 = ADDR + FUNC + BYTECNT + DATA
        modbus_send_buf[4] = len >> 8; // Length high byte
        modbus_send_buf[5] = len;      // Length low byte
        return len + 6;                //+6 是加上modbus的头部长度
    case 0x03:
    case 0x04:
        len = modbus_halfword_reg_read_cmd_message_build(function_code == 0x03 ? MODBUS_HOLDING_REG : MODBUS_INPUT_REG, &modbus_send_buf[9], start_address, reg_count);
        modbus_send_buf[8] = len;
        len += 3;                      // 等于消息体的总长 不包含TCP头消息体长度 总长度 = ADDR + FUNC + BYTECNT + DATA
        modbus_send_buf[4] = len >> 8; // Length high byte
        modbus_send_buf[5] = len;      // Length low byte
        return len + 6;                //+6 是加上modbus的头部长度
    case 0x05:
        return modbus_function_0x05_handle(data, length);
    case 0x06:
        return modbus_function_0x06_handle(data, length);
    default:
        rt_kprintf("Modbus TCP Function Code: Unknown (0x%02X)\n", function_code);
        break;
    }
    return 0;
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
static rt_uint16_t modbus_bit_reg_read_cmd_message_build(modbus_reg_t type, rt_uint8_t *buf, rt_uint16_t start_address, rt_uint16_t reg_count)
{
    rt_uint16_t byte_count = (reg_count + 7) / 8;
    rt_uint16_t reg_num = start_address + reg_count;

    if ((type == MODBUS_COIL_REG && reg_num > MODBUS_COIL_REG_NUM) ||
        (type == MODBUS_DISCRETE_REG && reg_num > MODBUS_DISCRETE_REG_NUM))
    {
        rt_kprintf("error %s: out of range.\n", __FUNCTION__);
        return 0;
    }

    for (rt_uint16_t i = 0; i < byte_count; i++)
    {
        buf[i] = 0;
        for (rt_uint8_t j = 0; j < 8 && (j + 8 * i) < reg_count; j++)
        {
            rt_uint16_t addr = start_address + i * 8 + j;

            if (type == MODBUS_COIL_REG)
            {
                if (modbus_coil_read(addr))
                    buf[i] |= (1 << j);
            }
            else if (type == MODBUS_DISCRETE_REG)
            {
                if (modbus_discrete_read(addr))
                    buf[i] |= (1 << j);
            }
        }
    }

    return byte_count;
}

static rt_uint16_t modbus_halfword_reg_read_cmd_message_build(modbus_reg_t type, rt_uint8_t *buf, rt_uint16_t start_address, rt_uint16_t reg_count)
{
    rt_uint16_t byte_count = reg_count * 2;
    rt_uint16_t reg_num = start_address + reg_count;

    if ((type == MODBUS_HOLDING_REG && reg_num > MODBUS_HOLDING_REG_NUM) ||
        (type == MODBUS_INPUT_REG && reg_num > MODBUS_INPUT_REG_NUM))
    {
        rt_kprintf("error %s: out of range.\n", __FUNCTION__);
        return 0;
    }

    for (rt_uint16_t i = 0; i < reg_count; i++)
    {
        rt_uint16_t addr = start_address + i;
        rt_uint16_t value = 0;

        if (type == MODBUS_HOLDING_REG)
        {
            value = modbus_holding_read(addr);
        }
        else if (type == MODBUS_INPUT_REG)
        {
            value = modbus_input_read(addr);
        }

        buf[i * 2] = value >> 8;       // High byte
        buf[i * 2 + 1] = value & 0xFF; // Low byte
    }

    return byte_count;
}

static rt_uint8_t modbus_function_0x05_handle(rt_uint8_t *data, rt_uint32_t length)
{
    if (length < 12)
    {
        rt_kprintf("Modbus TCP Function Code 0x05: Invalid Length\n");
        return 0;
    }

    rt_uint16_t coil_addr = (data[8] << 8) | data[9];
    rt_uint16_t coil_value = (data[10] << 8) | data[11];

    if (coil_value == 0xFF00)
    {
        modbus_bit_reg_write(MODBUS_COIL_REG, coil_addr, 1, (rt_uint8_t[]){1}); // 写1
    }
    else if (coil_value == 0x0000)
    {
        modbus_bit_reg_write(MODBUS_COIL_REG, coil_addr, 1, (rt_uint8_t[]){0}); // 写0
    }
    else
    {
        rt_kprintf("Invalid Coil Value: 0x%04X\n", coil_value);
        return 0;
    }

    // 应答报文 = 请求报文原样回显
    modbus_send_buf[7] = data[7];   // 功能码
    modbus_send_buf[8] = data[8];   // Address Hi
    modbus_send_buf[9] = data[9];   // Address Lo
    modbus_send_buf[10] = data[10]; // Value Hi
    modbus_send_buf[11] = data[11]; // Value Lo

    // 长度 = 功能码(1) + 地址(2) + 值(2) + 单元ID(1) = 6
    modbus_send_buf[4] = 0; // Length high byte
    modbus_send_buf[5] = 6; // Length low byte
    return 12;              // 总长度 = 6 + 6 = 12
}

static rt_uint8_t modbus_function_0x06_handle(rt_uint8_t *data, rt_uint32_t length)
{
    if (length < 12)
    {
        rt_kprintf("Modbus TCP Function Code 0x06: Invalid Length\n");
        return 0;
    }

    rt_uint16_t reg_addr = (data[8] << 8) | data[9];
    rt_uint16_t reg_value = (data[10] << 8) | data[11];

    modbus_halfword_reg_write(MODBUS_HOLDING_REG, reg_addr, 1, &reg_value);

    // 应答报文 = 请求报文原样回显
    modbus_send_buf[7] = data[7];   // 功能码
    modbus_send_buf[8] = data[8];   // Address Hi
    modbus_send_buf[9] = data[9];   // Address Lo
    modbus_send_buf[10] = data[10]; // Value Hi
    modbus_send_buf[11] = data[11]; // Value Lo

    // 长度 = 功能码(1) + 地址(2) + 值(2) + 单元ID(1) = 6
    modbus_send_buf[4] = 0; // Length high byte
    modbus_send_buf[5] = 6; // Length low byte
    return 12;              // 总长度 = 6 + 6 = 12
}

static void mb_bit_read(int argc, char **argv)
{
    if (argc != 4)
    {
        rt_kprintf("Usage: modbus_bit_read <type| 0 = coil 1 = discrete> <start_address> <reg_count>\n");
        return;
    }

    rt_uint8_t type = (rt_uint8_t)atoi(argv[1]);
    rt_uint16_t start_address = atoi(argv[2]);
    rt_uint16_t reg_count = atoi(argv[3]);

    if (type > 1)
    {
        rt_kprintf("Error: Invalid type. Must be 0 (coil) or 1 (discrete).\n");
        return;
    }

    if (start_address + reg_count > MODBUS_COIL_REG_NUM)
    {
        rt_kprintf("Error: Read exceeds register bounds.\n");
        return;
    }

    // 打印表头
    rt_kprintf("+--------+--------+--------+--------+--------+--------+--------+--------+\n");
    rt_kprintf("| Addr   | Val0   | Val1   | Val2   | Val3   | Val4   | Val5   | Val6   |\n");
    rt_kprintf("+--------+--------+--------+--------+--------+--------+--------+--------+\n");

    for (rt_uint16_t i = 0; i < reg_count; i += 8)
    {
        rt_kprintf("| %05d |", start_address + i);

        for (rt_uint16_t j = 0; j < 8; j++)
        {
            rt_uint16_t index = start_address + i + j;

            if (index < start_address + reg_count)
            {
                int val = (type == 0) ? modbus_coil_read(index) : modbus_discrete_read(index);
                rt_kprintf(" %-6d|", val);
            }
            else
            {
                rt_kprintf("        |"); // 空位补齐
            }
        }
        rt_kprintf("\n");
    }

    rt_kprintf("+--------+--------+--------+--------+--------+--------+--------+--------+\n");
}
MSH_CMD_EXPORT(mb_bit_read, Read coil or discrete registers);

static void mb_hw_read(int argc, char **argv)
{
    if (argc != 4)
    {
        rt_kprintf("Usage: modbus_halfword_read <type| 0 = holding 1 = input> <start_address> <reg_count>\n");
        return;
    }

    rt_uint8_t type = (rt_uint8_t)atoi(argv[1]);
    rt_uint16_t start_address = atoi(argv[2]);
    rt_uint16_t reg_count = atoi(argv[3]);

    // 打印表头
    rt_kprintf("+--------+--------+--------+--------+--------+--------+--------+--------+\n");
    rt_kprintf("| Addr   | Val0   | Val1   | Val2   | Val3   | Val4   | Val5   | Val6   |\n");
    rt_kprintf("+--------+--------+--------+--------+--------+--------+--------+--------+\n");

    // 每行 8 个值
    for (rt_uint16_t i = 0; i < reg_count; i += 8)
    {
        rt_kprintf("| %05d |", start_address + i);

        for (rt_uint16_t j = 0; j < 8; j++)
        {
            rt_uint16_t index = start_address + i + j;

            if (index < start_address + reg_count)
            {
                int val = (type == 0) ? modbus_holding_read(index) : modbus_input_read(index);
                rt_kprintf(" %-6d|", val);
            }
            else
            {
                rt_kprintf("        |"); // 空位补齐
            }
        }
        rt_kprintf("\n");
    }

    rt_kprintf("+--------+--------+--------+--------+--------+--------+--------+--------+\n");
}
MSH_CMD_EXPORT(mb_hw_read, Read holding or input registers);
