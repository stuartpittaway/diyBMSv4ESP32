#ifndef DIYBMS_RS485_MODBUS_H_
#define DIYBMS_RS485_MODBUS_H_

#include <Arduino.h>
#include "defines.h"

// Number of bytes of the largest MODBUS request we make
constexpr uint16_t MAX_SEND_RS485_PACKET_LENGTH = 36;

// MODBUS requests waiting to be sent, each item is MAX_SEND_RS485_PACKET_LENGTH bytes
extern QueueHandle_t rs485_transmit_q_handle;

void ConfigureRS485();
void SetupRS485();

[[noreturn]] void service_rs485_transmit_q(void *);
[[noreturn]] void rs485_rx(void *);
[[noreturn]] void rs485_tx(void *);

#endif
