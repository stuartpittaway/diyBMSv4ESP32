#ifndef SHARED_DATA_LOCK_H_
#define SHARED_DATA_LOCK_H_

#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// Guards the data shared between the calculation tasks and the inverter tasks:
//  - the global "rules" object (published snapshot from rules_task)
//  - the global "currentMonitor" struct (published by the current monitor tasks)
//
// Writers build new values in a private copy, then copy them in whilst holding
// this lock. Readers that use several related values together (e.g. building an
// inverter CAN/RS485 message) hold a SharedDataLock so they never see a half
// updated object.
//
// Keep the lock held only briefly. Never wait on another mutex while holding it,
// except for the existing order: RS485 or VSPI mutex first, then this lock.
// Never hold it across anything that waits on a bus or external device (CAN, RS485,
// SPI, UART): copy what you need into a local, call unlock(), then transmit.
extern SemaphoreHandle_t shared_data_mutex;

class SharedDataLock
{
public:
    SharedDataLock()
    {
        if (shared_data_mutex != nullptr)
        {
            xSemaphoreTake(shared_data_mutex, portMAX_DELAY);
            held = true;
        }
    }
    // Release early (safe to call more than once, the destructor then does nothing)
    void unlock()
    {
        if (held)
        {
            held = false;
            xSemaphoreGive(shared_data_mutex);
        }
    }
    ~SharedDataLock()
    {
        unlock();
    }
    SharedDataLock(const SharedDataLock &) = delete;
    SharedDataLock &operator=(const SharedDataLock &) = delete;

private:
    bool held = false;
};

#endif
