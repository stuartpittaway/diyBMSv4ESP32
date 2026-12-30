#ifndef DIYBMS_CANBUS_H_
#define DIYBMS_CANBUS_H_

#include <Arduino.h>

extern uint32_t canbus_messages_received;
extern uint32_t canbus_messages_received_error;
extern uint32_t canbus_messages_sent;
extern uint32_t canbus_messages_failed_sent;

void send_canbus_message(const uint32_t identifier, const uint8_t *buffer, const uint8_t length);
void send_ext_canbus_message(const uint32_t identifier, const uint8_t *buffer, const uint8_t length);

[[noreturn]] void canbus_tx(void *);
[[noreturn]] void canbus_rx(void *);

#endif
