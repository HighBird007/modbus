#ifndef __MODBUS_H__
#define __MODBUS_H__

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

rt_uint16_t modbus_tcp_message_interpretation(rt_uint8_t *data, rt_uint32_t length);

void modbus_bit_reg_read(modbus_reg_t type, rt_uint8_t *data, rt_uint16_t start_address, rt_uint16_t reg_count);

void modbus_bit_reg_write(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint8_t *data);

void modbus_halfword_reg_read(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint16_t *data);

void modbus_halfword_reg_write(modbus_reg_t type, rt_uint16_t start_address, rt_uint16_t reg_count, rt_uint16_t *data);

#endif
