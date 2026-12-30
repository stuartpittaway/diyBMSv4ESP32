/*
RS485 port and tasks, used as MODBUS master for external current monitors,
or for PylonTech battery emulation (see pylon_rs485.cpp)
*/

#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-rs485";

#include "rs485_modbus.h"
#include "controller.h"
#include "current_monitor.h"
#include "fake_cell_data.h"
#include "pylon_rs485.h"
#include "tft.h"
#include <driver/uart.h>

const uart_port_t rs485_uart_num = UART_NUM_1;

QueueHandle_t rs485_transmit_q_handle;

// Create PylonTech RS485 protocol emulation instance, passing references to necessary variables
PylonRS485 pylon_rs485(rs485_uart_num, mysettings, rules, currentMonitor, _controller_state, hal);

// Sets the RS485 serial parameters after they have been changed
void ConfigureRS485()
{

  if (hal.GetRS485Mutex())
  {
    ESP_LOGD(TAG, "Configure RS485");
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_parity(rs485_uart_num, mysettings.rs485parity));
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_stop_bits(rs485_uart_num, mysettings.rs485stopbits));
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_baudrate(rs485_uart_num, mysettings.rs485baudrate));
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_set_word_length(rs485_uart_num, mysettings.rs485databits));

    hal.ReleaseRS485Mutex();
  }
  else
  {
    ESP_ERROR_CHECK(ESP_FAIL);
  }
}

void SetupRS485()
{
  ESP_LOGD(TAG, "Setup RS485");
  /* TEST RS485 */

  // Zero all data to start with
  memset(&currentMonitor, 0, sizeof(currentmonitoring_struct));

  uart_config_t uart_config = {
      .baud_rate = mysettings.rs485baudrate,
      .data_bits = mysettings.rs485databits,
      .parity = mysettings.rs485parity,
      .stop_bits = mysettings.rs485stopbits,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .rx_flow_ctrl_thresh = 122,
  };

  // Configure UART parameters
  // Don't abort here - these are user settings, so a bad value would cause a permanent boot loop
  ESP_ERROR_CHECK_WITHOUT_ABORT(uart_param_config(rs485_uart_num, &uart_config));

  // Set UART1 pins(TX: IO23, RX: I022, RTS: IO18, CTS: Not used)
  ESP_ERROR_CHECK(uart_set_pin(rs485_uart_num, RS485_TX, RS485_RX, RS485_ENABLE, UART_PIN_NO_CHANGE));

  // Install UART driver (we don't need an event queue here)
  ESP_ERROR_CHECK(uart_driver_install(rs485_uart_num, 256, 256, 0, nullptr, 0));

  // Set RS485 half duplex mode
  ESP_ERROR_CHECK(uart_set_mode(rs485_uart_num, uart_mode_t::UART_MODE_RS485_HALF_DUPLEX));

  ConfigureRS485();
}

uint16_t calculateCRC(const uint8_t *f, uint8_t bufferSize)
{
  uint16_t flag;
  uint16_t temp;
  temp = 0xFFFF;
  for (unsigned char i = 0; i < bufferSize; i++)
  {
    temp = temp ^ f[i];
    for (unsigned char j = 1; j <= 8; j++)
    {
      flag = temp & 0x0001;
      temp >>= 1;
      if (flag)
        temp ^= 0xA001;
    }
  }

  return temp;
}

[[noreturn]] void service_rs485_transmit_q(void *)
{
  for (;;)
  {
    uint8_t cmd[MAX_SEND_RS485_PACKET_LENGTH];

    if (rs485_transmit_q_handle != nullptr)
    {
      // Wait for a item in the queue, blocking indefinately
      xQueueReceive(rs485_transmit_q_handle, &cmd, portMAX_DELAY);

      if (hal.GetRS485Mutex())
      {
        // Ensure we have empty receive buffer
        // uart_flush_input(rs485_uart_num);

        // Default of 8 bytes for a modbus request (including CRC)
        size_t packet_length = 8;

        if (cmd[1] == 15 || cmd[1] == 16)
        {
          // Calculate length of this packet, add on extra data
          // Force Multiple Coils (FC=15)
          // https://www.simplymodbus.ca/FC15.htm
          // Preset Multiple Registers (FC=16)
          // https://www.simplymodbus.ca/FC16.htm
          packet_length = 9 + cmd[6];
        }

        // Calculate the MODBUS CRC
        auto temp = calculateCRC(cmd, (uint8_t)(packet_length - 2));
        // Byte swap the Hi and Lo bytes
        auto crc16 = (uint16_t)(temp << 8) | (temp >> 8);
        cmd[packet_length - 2] = (uint8_t)(crc16 >> 8); // split crc into 2 bytes
        cmd[packet_length - 1] = (uint8_t)(crc16 & 0xFF);

        // Send the bytes (actually just put them into the TX FIFO buffer)
        uart_write_bytes(rs485_uart_num, (char *)cmd, packet_length);

        hal.ReleaseRS485Mutex();

        // Notify the receive task that a packet should be on its way
        if (rs485_rx_task_handle != nullptr)
        {
          xTaskNotify(rs485_rx_task_handle, 0x00, eNotifyAction::eNoAction);
        }

        ESP_LOGD(TAG, "Send addr=%u, func=%u, len=%u", cmd[0], cmd[1], packet_length);
        // Debug
        // ESP_LOG_BUFFER_HEXDUMP(TAG, cmd, packet_length, esp_log_level_t::ESP_LOG_DEBUG);

        // Once we have notified the receive task, we pause here to avoid sending
        // another request until the last one has been processed (or we timeout after 2 seconds)
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));
      }
    }
    else
    {
      ESP_LOGE(TAG, "rs485_transmit_q_handle is NULL");
    }
  }
}

// RS485 receive
[[noreturn]] void rs485_rx(void *)
{
  // Holds the received MODBUS reply, only used by this task
  uint8_t frame[256];

  for (;;)
  {
    // If Pylon Tech RS485 protocol emulation is enabled, MODBUS current shunt can't be used
    if (mysettings.protocol == ProtocolEmulation::RS485_PYLONTECH)
    {
      // For this protocol emulation, RS485 on diyBMS acts as a slave, waiting for queries from the inverter
      pylon_rs485.handle_rx();
    }
    else
    {
      // Original RS485 RX handler, RS485 port on diyBMS acts as a master
      // Wait until this task is triggered (sending queue task triggers it, or save of savechargeconfig form)
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

      // Delay 50ms for the data to arrive
      vTaskDelay(pdMS_TO_TICKS(50));

      uint16_t len = 0;

      if (hal.GetRS485Mutex())
      {
        // Wait 200ms before timeout
        len = (uint16_t)uart_read_bytes(rs485_uart_num, frame, sizeof(frame), pdMS_TO_TICKS(200));
        hal.ReleaseRS485Mutex();
      }

      // Min packet length of 5 bytes
      if (len > 5)
      {
        uint8_t id = frame[0];

        auto crc = (uint16_t)((frame[len - 2] << 8) | frame[len - 1]); // combine the crc Low & High bytes

        auto temp = calculateCRC(frame, (uint8_t)(len - 2));
        // Swap bytes to match MODBUS ordering
        auto calculatedCRC = (uint16_t)(temp << 8) | (uint16_t)(temp >> 8);

        // ESP_LOG_BUFFER_HEXDUMP(TAG, frame, len, esp_log_level_t::ESP_LOG_DEBUG);

        if (calculatedCRC == crc)
        {
          // if the calculated crc matches the recieved crc continue to process data...
          uint8_t RS485Error = frame[1] & B10000000;
          if (RS485Error == 0)
          {
            uint8_t cmd = frame[1] & B01111111;
            uint8_t length = frame[2];

            ESP_LOGD(TAG, "Recv %i bytes, id=%u, cmd=%u", len, id, cmd);
            // ESP_LOG_BUFFER_HEXDUMP(TAG, frame, len, esp_log_level_t::ESP_LOG_DEBUG);

            if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::PZEM_017)
            {
              if (cmd == 6 && id == 248)
              {
                ESP_LOGI(TAG, "Reply to broadcast/change address");
              }
              if (cmd == 6 && id == mysettings.currentMonitoringModBusAddress)
              {
                ESP_LOGI(TAG, "Reply to set param");
              }
              else if (cmd == 3 && id == mysettings.currentMonitoringModBusAddress)
              {
                SharedDataLock lock;
                // 75mV shunt (hard coded for PZEM)
                currentMonitor.modbus.shuntmillivolt = 75;

                // Shunt type 0x0000 - 0x0003 (100A/50A/200A/300A)
                switch (((uint32_t)frame[9] << 8 | (uint32_t)frame[10]))
                {
                case 0:
                  currentMonitor.modbus.shuntmaxcurrent = 100;
                  break;
                case 1:
                  currentMonitor.modbus.shuntmaxcurrent = 50;
                  break;
                case 2:
                  currentMonitor.modbus.shuntmaxcurrent = 200;
                  break;
                case 3:
                  currentMonitor.modbus.shuntmaxcurrent = 300;
                  break;
                default:
                  currentMonitor.modbus.shuntmaxcurrent = 0;
                }
              }
              else if (cmd == 4 && id == mysettings.currentMonitoringModBusAddress && len == 21)
              {
                // ESP_LOG_BUFFER_HEXDUMP(TAG, frame, len, esp_log_level_t::ESP_LOG_DEBUG);

                // memset(&currentMonitor.modbus, 0, sizeof(currentmonitor_raw_modbus));
                SharedDataLock lock;
                currentMonitor.validReadings = true;
                currentMonitor.timestamp = esp_timer_get_time();
                // voltage in 0.01V
                currentMonitor.modbus.voltage = (float)((uint32_t)frame[3] << 8 | (uint32_t)frame[4]) / (float)100.0;
                // current in 0.01A
                currentMonitor.modbus.current = (float)((uint32_t)frame[5] << 8 | (uint32_t)frame[6]) / (float)100.0;
                // power in 0.1W
                currentMonitor.modbus.power = ((uint32_t)frame[7] << 8 | (uint32_t)frame[8] | (uint32_t)frame[9] << 24 | (uint32_t)frame[10] << 16) / 10.0F;
              }
              else
              {
                // Dump out unhandled reply
                ESP_LOG_BUFFER_HEXDUMP(TAG, frame, len, esp_log_level_t::ESP_LOG_DEBUG);
              }
            }
            // ESP_LOGD(TAG, "CRC pass Id=%u F=%u L=%u", id, cmd, length);
            if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS)
            {
              if (id == mysettings.currentMonitoringModBusAddress && cmd == 3)
              {
                ProcessDIYBMSCurrentMonitorRegisterReply(frame, length);

                if (_tft_screen_available)
                {
                  // Refresh the TFT display
                  xTaskNotify(updatetftdisplay_task_handle, 0x00, eNotifyAction::eNoAction);
                }
              }
              else if (id == mysettings.currentMonitoringModBusAddress && cmd == 16)
              {
                ESP_LOGI(TAG, "Write multiple regs, success");
              }
              else
              {
                // Dump out unhandled reply
                ESP_LOG_BUFFER_HEXDUMP(TAG, frame, len, esp_log_level_t::ESP_LOG_DEBUG);
              }
            }
          }
          else
          {
            ESP_LOGE(TAG, "RS485 error");
            ESP_LOG_BUFFER_HEXDUMP(TAG, frame, len, esp_log_level_t::ESP_LOG_DEBUG);
          }
        }
        else
        {
          ESP_LOGE(TAG, "CRC error");
        }
      }
      else
      {
        // We didn't receive anything on RS485, record error and mark current monitor as invalid
        ESP_LOGE(TAG, "Short packet %i bytes", len);

        // Indicate that the current monitor values are now invalid/unknown
        // (not in demo mode, nothing is attached and the simulated readings stay valid)
#ifndef FAKE_CELL_DATA
        currentMonitor.validReadings = false;
#endif
      }

      // Notify sending queue, to continue
      xTaskNotify(service_rs485_transmit_q_task_handle, 0x00, eNotifyAction::eNoAction);
    }
  } // infinite loop
}

// RS485 transmit
[[noreturn]] void rs485_tx(void *)
{
  uint8_t cmd[MAX_SEND_RS485_PACKET_LENGTH];
  memset(&cmd, 0, sizeof(cmd));

  for (;;)
  {
    // Delay 4 seconds between requests
    vTaskDelay(pdMS_TO_TICKS(4000));

    if (mysettings.currentMonitoringEnabled == true)
    {
#ifdef FAKE_CELL_DATA
      // Demo mode: simulated readings for whichever current monitor type is selected
      ProcessFakeCurrentMonitor();
      continue;
#endif

      if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_INTERNAL)
      {
        if (currentmon_internal.Available())
        {
          // Take readings from internal INA229 chip (on controller board)
          if (hal.GetVSPIMutex())
          {
            currentmon_internal.TakeReadings();
            ProcessDIYBMSCurrentMonitorInternal();
            hal.ReleaseVSPIMutex();
          }
        }
        else
        {
          currentMonitor.validReadings = false;
        }
      }

      if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS)
      {
        // This is the request we send to diyBMS current monitor, it pulls back 38 registers
        // this is all the registers diyBMS current monitor has
        // Holding Registers = command 3
        cmd[0] = mysettings.currentMonitoringModBusAddress;
        // Input registers - 46 of them (92 bytes + headers + crc = 83 byte reply)
        cmd[1] = 3;
        cmd[5] = 46;
        xQueueSend(rs485_transmit_q_handle, &cmd, portMAX_DELAY);
      }

      if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::PZEM_017)
      {
        // ESP_LOGD(TAG, "RS485 TX");
        cmd[0] = mysettings.currentMonitoringModBusAddress;

        if (currentMonitor.modbus.shuntmillivolt == 0)
        {
          ESP_LOGD(TAG, "PZEM_017 Read params");
          cmd[1] = 0x03;
          cmd[5] = 0x04;
        }
        else
        {
          // ESP_LOGD(TAG, "PZEM_017 Read values");
          //  Read the standard voltage/current values
          //   Input registers
          cmd[1] = 0x04;
          // Read 8 registers (0 to 8)
          cmd[5] = 0x08;
        }
        xQueueSend(rs485_transmit_q_handle, &cmd, portMAX_DELAY);
      }
    } // end if
  }
}
