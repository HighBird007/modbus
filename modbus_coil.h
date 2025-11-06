#ifndef __MODBUS_COIL_H__
#define __MODBUS_COIL_H__

#include "modbus.h"

void modbus_coil_single_write(uint16_t address, uint8_t value);

void modbus_coil_multiple_write(uint16_t start_address, uint16_t reg_count, uint8_t *data);

uint8_t modbus_coil_read(uint16_t index);

#endif
