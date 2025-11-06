#ifndef __MODBUS_HOLDING_H__
#define __MODBUS_HOLDING_H__
#include "modbus.h"

void modbus_holding_multiple_write(uint16_t start_address, uint16_t reg_count, uint16_t *data);

void modbus_holding_single_write(uint16_t address, uint16_t value);

uint16_t modbus_holding_read(uint16_t index);

#endif
