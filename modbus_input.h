#ifndef __MODBUS_INPUT_H
#define __MODBUS_INPUT_H__
#include "modbus.h"

void modbus_input_multiple_write(uint16_t start_address, uint16_t reg_count, uint16_t *data);

void modbus_input_single_write(uint16_t address, uint16_t value);

uint16_t modbus_input_read(uint16_t index);

#endif
