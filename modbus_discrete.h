#ifndef __MODBUS_DISCRETE_H__
#define __MODBUS_DISCRETE_H__
#include "modbus.h"

void modbus_discrete_multiple_write(uint16_t start_address, uint16_t reg_count, uint8_t *data);

void modbus_discrete_single_write(uint16_t address, uint8_t value);

uint8_t modbus_discrete_read(uint16_t index);

#endif
