#ifndef FAKE_CELL_DATA_H_
#define FAKE_CELL_DATA_H_

#pragma once

// Compile time test feature: define FAKE_CELL_DATA (see the esp32-devkitc-fakecells
// environment in platformio.ini) to replace the serial link to the cell modules with a
// simulated string of LiFePO4 modules matching the configured banks x modules.
//
// Requests that would normally be sent down the serial port are answered with the
// reply a real module string would send, after FAKE_SERIAL_ROUND_TRIP_MS, and fed
// into the normal reply queue.  Everything downstream (packet decoding, rules, web UI,
// MQTT, inverter emulation) therefore runs exactly as it does with real hardware.
//
// NEVER ship a firmware built with this flag.

#ifdef FAKE_CELL_DATA

#include "defines.h"
#include <driver/twai.h>

// Simulated time for a request to travel through the string and the reply to return.
// Real hardware is about 200ms; this is deliberately much longer (longer than the gap between
// packets, so replies queue up) to stress timing.  Override with -DFAKE_SERIAL_ROUND_TRIP_MS=
#ifndef FAKE_SERIAL_ROUND_TRIP_MS
#define FAKE_SERIAL_ROUND_TRIP_MS 1500
#endif

// Simulated CAN bus (no frames are sent or received, the TWAI driver is bypassed).
// Override any of these with -D in platformio.ini to stretch the timing and widen race windows.
//
// Time a transmit blocks for: base + random 0..jitter milliseconds (real hardware is
// typically a millisecond or so, up to 250ms when the inverter is not acknowledging; the
// defaults here are the worst case and are for stress testing)
#ifndef FAKE_CAN_TX_DELAY_MS
#define FAKE_CAN_TX_DELAY_MS 250
#endif
#ifndef FAKE_CAN_TX_JITTER_MS
#define FAKE_CAN_TX_JITTER_MS 250
#endif
// Milliseconds between messages "received" from the emulated inverter
#ifndef FAKE_CAN_RX_INTERVAL_MS
#define FAKE_CAN_RX_INTERVAL_MS 1000
#endif

// Milliseconds the next simulated CAN transmit should block for
uint32_t FakeCanbus_TxDelayMs();

// Fill in the next message from the emulated inverter, the caller waits
// FAKE_CAN_RX_INTERVAL_MS before calling this
void FakeCanbus_NextReceived(twai_message_t *message);

// Create the simulated serial link, call once after the reply queue has been created
void FakeSerial_Start();

// Replaces myPacketSerial.sendBuffer(), queues a request to be answered
void FakeSerial_Transmit(const PacketStruct *request);

#endif

#endif
