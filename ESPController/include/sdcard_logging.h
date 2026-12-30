#ifndef DIYBMS_SDCARD_LOGGING_H_
#define DIYBMS_SDCARD_LOGGING_H_

#include <Arduino.h>
#include "defines.h"

// Notification bits for output_events_task
constexpr uint32_t OUTPUT_EVENT_SDCARD = 0x01;
constexpr uint32_t OUTPUT_EVENT_MQTT_RULES = 0x02;

extern bool _sd_card_installed;
extern CardAction card_action;

void mountSDCard();
void unmountSDCard();

[[noreturn]] void sdcardlog_task(void *);
[[noreturn]] void output_events_task(void *);

#endif
