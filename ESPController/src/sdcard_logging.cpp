/*
SD card mounting, and logging of cell, current monitor and output status to CSV files
*/

#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-sdcard";

#include "sdcard_logging.h"
#include "controller.h"
#include "current_monitor.h"
#include "mqtt.h"
#include "string_utils.h"
#include "SD.h"

bool _sd_card_installed = false;

CardAction card_action = CardAction::Idle;

void mountSDCard()
{
  card_action = CardAction::Idle;

  if (_avrsettings.programmingModeEnabled)
  {
    ESP_LOGW(TAG, "Attempt to mount sd but AVR prog mode enabled");
    return;
  }

  ESP_LOGI(TAG, "Mounting SD card");

  _sd_card_installed = hal.MountSDCard();
}

void unmountSDCard()
{
  card_action = CardAction::Idle;

  if (_sd_card_installed == false)
    return;

  if (_avrsettings.programmingModeEnabled)
  {
    ESP_LOGW(TAG, "Attempt to UNMOUNT SD card but AVR prog mode enabled");
    return;
  }

  ESP_LOGI(TAG, "Unmounting SD card");
  hal.UnmountSDCard();
  _sd_card_installed = false;
}

bool check_sdcard_freespace()
{
  // Create a new file
  uint64_t freeSpace = SD.totalBytes() - SD.usedBytes();

  // Ensure there is more than 25MB of free space on SD card before creating a file
  if (freeSpace < (uint64_t)(25 * 1024 * 1024))
  {
    ESP_LOGE(TAG, "SD card has less than 25MiB remaining, logging stopped");
    // We had an error, so switch off logging (this is only in memory so not written perm.)
    mysettings.loggingEnabled = false;
    return false;
  }

  return true;
}

/// @brief Log cell monitoring data to SDCARD
/// @param filename path of file (read-only)
/// @param timeinfo local time snapshot (read-only)
void log_cell_monitoring_data_to_sdcard(const std::string &filename, const tm &timeinfo)
{
  if (!check_sdcard_freespace())
  {
    return;
  }

  File file;
  auto exists = SD.exists(filename.c_str());

  // Open/create file
  ESP_LOGD(TAG, "%s log %s", exists ? "Append" : "Create", filename.c_str());
  file = SD.open(filename.c_str(), exists ? FILE_APPEND : FILE_WRITE);

  if (!exists)
  {
    file.print("DateTime,");

    std::string header;
    header.reserve(150);

    for (auto i = 0; i < TotalNumberOfCells(); i++)
    {
      std::string n;
      n = std::to_string(i);

      header.clear();

      header.append("VoltagemV_")
          .append(n)
          .append(",InternalTemp_")
          .append(n)
          .append(",ExternalTemp_")
          .append(n)
          .append(",Bypass_")
          .append(n)
          .append(",PWM_")
          .append(n)
          .append(",BypassOverTemp_")
          .append(n)
          .append(",BadPackets_")
          .append(n)
          .append(",BalancemAh_")
          .append(n);

      if (i < TotalNumberOfCells() - 1)
      {
        header.append(",");
      }
      else
      {
        header.append("\r\n");
      }

      file.write((const uint8_t *)header.c_str(), header.length());
    }
  }

  std::string dataMessage;
  dataMessage.reserve(150);

  dataMessage.append(pad_zero(4, (uint16_t)timeinfo.tm_year))
      .append("-")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_mon))
      .append("-")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_mday))
      .append(" ")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_hour))
      .append(":")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_min))
      .append(":")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_sec))
      .append(",");

  for (auto i = 0; i < TotalNumberOfCells(); i++)
  {
    // This may output invalid data when controller is first powered up
    dataMessage.append(std::to_string(cmi[i].voltagemV))
        .append(",")
        .append(std::to_string(cmi[i].internalTemp))
        .append(",")
        .append(std::to_string(cmi[i].externalTemp))
        .append(",")
        .append(cmi[i].inBypass ? "Y" : "N")
        .append(",")
        .append(std::to_string((int)((float)cmi[i].PWMValue / (float)255.0 * 100)))
        .append(",")
        .append(cmi[i].bypassOverTemp ? "Y" : "N")
        .append(",")
        .append(std::to_string(cmi[i].badPacketCount))
        .append(",")
        .append(std::to_string(cmi[i].BalanceCurrentCount));

    if (i < TotalNumberOfCells() - 1)
    {
      dataMessage.append(",");
    }
    else
    {
      dataMessage.append("\r\n");
    }

    // Write the string out to file on each cell to avoid generating a huge string
    file.write((const uint8_t *)dataMessage.c_str(), dataMessage.length());

    // Start another string
    dataMessage.clear();
  }
  file.flush();
  file.close();

  ESP_LOGI(TAG, "Cell monitor log file");
}

/// @brief Log current monitoring data to SD CARD
/// @param cmon_filename
/// @param timeinfo
void log_current_data_to_sdcard(const std::string &cmon_filename, const tm &timeinfo)
{
  if (!check_sdcard_freespace())
  {
    return;
  }

  auto exists = SD.exists(cmon_filename.c_str());

  File file2;

  // Open existing file (assumes there is enough SD card space to log)
  file2 = SD.open(cmon_filename.c_str(), exists ? FILE_APPEND : FILE_WRITE);
  ESP_LOGD(TAG, "%s file %s", exists ? "Append" : "Create", cmon_filename.c_str());

  if (!exists)
  {
    file2.println("DateTime,valid,voltage,current,mAhIn,mAhOut,DailymAhIn,DailymAhOut,power,temperature,relayState");
  }

  std::string dataMessage;
  dataMessage.reserve(128);

  dataMessage.append(pad_zero(4, (uint16_t)timeinfo.tm_year))
      .append("-")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_mon))
      .append("-")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_mday))
      .append(" ")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_hour))
      .append(":")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_min))
      .append(":")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_sec))
      .append(",");

  dataMessage.append(currentMonitor.validReadings ? "1" : "0")
      .append(",")
      .append(float_to_string(currentMonitor.modbus.voltage))
      .append(",")
      .append(float_to_string(currentMonitor.modbus.current))
      .append(",")
      .append(std::to_string(currentMonitor.modbus.milliamphour_in))
      .append(",")
      .append(std::to_string(currentMonitor.modbus.milliamphour_out))
      .append(",")
      .append(std::to_string(currentMonitor.modbus.daily_milliamphour_in))
      .append(",")
      .append(std::to_string(currentMonitor.modbus.daily_milliamphour_out))
      .append(",")
      .append(float_to_string(currentMonitor.modbus.power))
      .append(",")
      .append(std::to_string(currentMonitor.modbus.temperature))
      .append(",")
      .append(currentMonitor.RelayState ? "1" : "0")
      .append("\r\n");

  file2.write((const uint8_t *)dataMessage.c_str(), dataMessage.length());
  file2.flush();
  file2.close();

  ESP_LOGI(TAG, "Current monitor log file");
}

// Output a status log to the SD Card in CSV format
[[noreturn]] void sdcardlog_task(void *)
{
  for (;;)
  {
    // Wait X seconds
    for (size_t i = 0; i < mysettings.loggingFrequencySeconds; i++)
    {
      // Delay 1 second
      vTaskDelay(pdMS_TO_TICKS(1000));
    }

    if (_sd_card_installed &&
        !_avrsettings.programmingModeEnabled &&
        mysettings.loggingEnabled &&
        _controller_state == ControllerState::Running)
    {

      struct tm timeinfo;
      // getLocalTime has delay() functions in it :-(
      if (getLocalTime(&timeinfo, 1))
      {
        timeinfo.tm_year += 1900;
        // Month is 0 to 11 based!
        timeinfo.tm_mon++;

        std::string filename;
        filename.reserve(32);
        filename.append("/data_").append(std::to_string(timeinfo.tm_year)).append(pad_zero(2, (uint16_t)timeinfo.tm_mon)).append(pad_zero(2, (uint16_t)timeinfo.tm_mday)).append(".csv");

        // Prevent other devices using the VSPI bus
        if (hal.GetVSPIMutex())
        {
          log_cell_monitoring_data_to_sdcard(filename, timeinfo);

          // Now log the current monitor
          if (mysettings.currentMonitoringEnabled)
          {
            std::string cmon_filename;
            cmon_filename.reserve(32);
            cmon_filename.append("/modbus")
                .append(pad_zero(2, mysettings.currentMonitoringModBusAddress))
                .append("_")
                .append(std::to_string(timeinfo.tm_year))
                .append(pad_zero(2, (uint16_t)timeinfo.tm_mon))
                .append(pad_zero(2, (uint16_t)timeinfo.tm_mday))
                .append(".csv");

            log_current_data_to_sdcard(cmon_filename, timeinfo);

          } // end of logging for current monitor

          // Must be the last thing...
          hal.ReleaseVSPIMutex();
        }
      }
      else
      {
        ESP_LOGE(TAG, "Invalid datetime");
      }
    }
  } // end for loop
}

void sdcardlog_output(const std::string &filename, const tm &timeinfo)
{
  if (!check_sdcard_freespace())
  {
    return;
  }

  File file;

  auto exists = SD.exists(filename.c_str());
  file = SD.open(filename.c_str(), exists ? FILE_APPEND : FILE_WRITE);
  if (!exists)
  {
    // Create the file
    ESP_LOGD(TAG, "Create log %s", filename.c_str());

    std::string header;
    header.reserve(128);

    header.append("DateTime,TCA6408,TCA9534,");

    for (uint8_t i = 0; i < RELAY_TOTAL; i++)
    {
      header.append("Output_").append(std::to_string(i));
      if (i < RELAY_TOTAL - 1)
      {
        header.append(",");
      }
    }
    header.append("\r\n");
    file.write((const uint8_t *)header.c_str(), header.length());
  }

  std::string dataMessage;
  dataMessage.reserve(128);

  dataMessage.append(pad_zero(4, (uint16_t)timeinfo.tm_year))
      .append("-")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_mon))
      .append("-")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_mday))
      .append(" ")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_hour))
      .append(":")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_min))
      .append(":")
      .append(pad_zero(2, (uint16_t)timeinfo.tm_sec))
      .append(",")
      .append(uint8_to_binary_string(hal.LastTCA6408Value()))
      .append(",")
      .append(uint8_to_binary_string(hal.LastTCA9534APWRValue()))
      .append(",");

  for (uint8_t i = 0; i < RELAY_TOTAL; i++)
  {
    // This may output invalid data when controller is first powered up
    dataMessage.append(previousRelayState[i] == RelayState::RELAY_ON ? "Y" : "N");
    if (i < RELAY_TOTAL - 1)
    {
      dataMessage.append(",");
    }
  }
  dataMessage.append("\r\n");
  file.write((const uint8_t *)dataMessage.c_str(), dataMessage.length());
  file.flush();
  file.close();

  ESP_LOGI(TAG, "Output State logging");
}

// Low priority worker for two jobs that are triggered by notification bits:
//  - OUTPUT_EVENT_SDCARD: write a status log of the OUTPUT STATES to the SD Card in CSV format
//  - OUTPUT_EVENT_MQTT_RULES: publish the rule/relay state over MQTT
[[noreturn]] void output_events_task(void *)
{
  for (;;)
  {
    // Wait until this task is triggered, and clear the bits we are about to handle
    uint32_t events = 0;
    xTaskNotifyWait(0, UINT32_MAX, &events, portMAX_DELAY);

    if (events & OUTPUT_EVENT_MQTT_RULES)
    {
      mqtt3(&rules, previousRelayState);
    }

    if ((events & OUTPUT_EVENT_SDCARD) &&
        _sd_card_installed &&
        !_avrsettings.programmingModeEnabled &&
        mysettings.loggingEnabled &&
        _controller_state == ControllerState::Running)
    {
      ESP_LOGD(TAG, "output_events_task: SD card");

      struct tm timeinfo;
      // getLocalTime has delay() functions in it :-(
      if (getLocalTime(&timeinfo, 1))
      {
        timeinfo.tm_year += 1900;
        // Month is 0 to 11 based!
        timeinfo.tm_mon++;

        std::string filename;
        filename.reserve(32);
        filename.append("/output_status_").append(std::to_string(timeinfo.tm_year)).append(pad_zero(2, (uint16_t)timeinfo.tm_mon)).append(pad_zero(2, (uint16_t)timeinfo.tm_mday)).append(".csv");

        // Prevent other devices using the VSPI bus
        if (hal.GetVSPIMutex())
        {
          sdcardlog_output(filename, timeinfo);
          // Must be the last thing...
          hal.ReleaseVSPIMutex();
        }
      }
      else
      {
        ESP_LOGE(TAG, "Invalid datetime");
      }
    } // end if
  }   // end for loop
}
