#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-webpost";

#include "webserver.h"
#include "webserver_json_post.h"
#include "webserver_helper_funcs.h"
#include <esp_netif.h>
#include "esp32_ota.h"
#include "esp_core_dump.h"
#include "event_log.h"

esp_err_t post_savebankconfig_json_handler(httpd_req_t *req, bool urlEncoded)
{
    uint8_t totalSeriesModules = 1;
    uint8_t totalBanks = 1;
    uint16_t baudrate = COMMS_BAUD_RATE;
    uint16_t interpacketgap = 6000;

    uint32_t tempVariable;

    if (GetKeyValue(httpbuf, "totalSeriesModules", &tempVariable, urlEncoded))
    {
        // Obviously could overflow
        totalSeriesModules = (uint8_t)tempVariable;

        if (GetKeyValue(httpbuf, "totalBanks", &tempVariable, urlEncoded))
        {
            // Obviously could overflow
            totalBanks = (uint8_t)tempVariable;

            if (GetKeyValue(httpbuf, "baudrate", &baudrate, urlEncoded))
            {

                if (GetKeyValue(httpbuf, "interpacketgap", &interpacketgap, urlEncoded))
                {
                    if (totalBanks <= maximum_number_of_banks && totalSeriesModules * totalBanks <= maximum_controller_cell_modules)
                    {
                        mysettings.totalNumberOfSeriesModules = totalSeriesModules;
                        mysettings.totalNumberOfBanks = totalBanks;
                        mysettings.baudRate = baudrate;
                        mysettings.interpacketgap = interpacketgap;
                        saveConfiguration();

                        return SendSuccess(req);
                    }
                }
            }
        }
    }

    return SendFailure(req);
}

esp_err_t post_saventp_json_handler(httpd_req_t *req, bool urlEncoded)
{
    // uint32_t tempVariable;
    if (GetKeyValue(httpbuf, "NTPZoneHour", &mysettings.timeZone, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "NTPZoneMin", &mysettings.minutesTimeZone, urlEncoded))
    {
    }

    if (GetTextFromKeyValue(httpbuf, "NTPServer", mysettings.ntpServer, sizeof(mysettings.ntpServer), urlEncoded))
    {
    }

    // HTML Boolean value, so element is not POST'ed if FALSE/OFF
    mysettings.daylight = false;
    if (GetKeyValue(httpbuf, "NTPDST", &mysettings.daylight, urlEncoded))
    {
    }

    saveConfiguration();

    configureSNTP(mysettings.timeZone * 3600 + mysettings.minutesTimeZone * 60, mysettings.daylight ? 3600 : 0, mysettings.ntpServer);

    return SendSuccess(req);
}

esp_err_t post_savemqtt_json_handler(httpd_req_t *req, bool urlEncoded)
{
    // Default to off
    mysettings.mqtt_enabled = false;
    mysettings.mqtt_basic_cell_reporting = false;

    // Username and password are optional and may not be HTTP posted from web browser
    memset(mysettings.mqtt_username, 0, sizeof(mysettings.mqtt_username));
    memset(mysettings.mqtt_password, 0, sizeof(mysettings.mqtt_password));

    GetKeyValue(httpbuf, "mqttEnabled", &mysettings.mqtt_enabled, urlEncoded);

    GetKeyValue(httpbuf, "mqttBasicReporting", &mysettings.mqtt_basic_cell_reporting, urlEncoded);

    GetTextFromKeyValue(httpbuf, "mqttTopic", mysettings.mqtt_topic, sizeof(mysettings.mqtt_topic), urlEncoded);

    GetTextFromKeyValue(httpbuf, "mqttUri", mysettings.mqtt_uri, sizeof(mysettings.mqtt_uri), urlEncoded);

    GetTextFromKeyValue(httpbuf, "mqttUsername", mysettings.mqtt_username, sizeof(mysettings.mqtt_username), urlEncoded);

    GetTextFromKeyValue(httpbuf, "mqttPassword", mysettings.mqtt_password, sizeof(mysettings.mqtt_password), urlEncoded);

    saveConfiguration();

    // As the settings have changed, force stop of MQTT.
    // At a later point in time, the loop() will reconnect MQTT client
    stopMqtt();

    return SendSuccess(req);
}

esp_err_t post_saveglobalsetting_json_handler(httpd_req_t *req, bool urlEncoded)
{
    if (GetKeyValue(httpbuf, "BypassOverTempShutdown", &mysettings.BypassOverTempShutdown, urlEncoded))
    {

        if (GetKeyValue(httpbuf, "BypassThresholdmV", &mysettings.BypassThresholdmV, urlEncoded))
        {

            if (prg.sendSaveGlobalSetting(mysettings.BypassThresholdmV, mysettings.BypassOverTempShutdown))
            {

                saveConfiguration();
                uint8_t totalModules = mysettings.totalNumberOfBanks * mysettings.totalNumberOfSeriesModules;

                for (uint8_t i = 0; i < totalModules; i++)
                {
                    if (cmi[i].valid)
                    {
                        cmi[i].BypassThresholdmV = mysettings.BypassThresholdmV;
                        cmi[i].BypassOverTempShutdown = mysettings.BypassOverTempShutdown;
                    }
                }

                // Just returns NULL
                return SendSuccess(req);
            }
        }
    }

    return SendFailure(req);
}

/*
Restart controller from web interface
*/
esp_err_t post_restartcontroller_json_handler(httpd_req_t *req, bool urlEncoded)
{
    // Reply first so the web page can wait for the restart, then restart
    SendSuccess(req);
    ESP32Ota_RestartAfterReply("Restart Controller");
}

esp_err_t post_saveinfluxdbsetting_json_handler(httpd_req_t *req, bool urlEncoded)
{
    mysettings.influxdb_enabled = false;
    if (GetKeyValue(httpbuf, "influxEnabled", &mysettings.influxdb_enabled, urlEncoded))
    {
    }

    mysettings.influxdb_loggingFreqSeconds = 15;
    if (GetKeyValue(httpbuf, "influxFreq", &mysettings.influxdb_loggingFreqSeconds, urlEncoded))
    {
    }

    if (GetTextFromKeyValue(httpbuf, "influxUrl", mysettings.influxdb_serverurl, sizeof(mysettings.influxdb_serverurl), urlEncoded))
    {
    }
    if (GetTextFromKeyValue(httpbuf, "influxDatabase", mysettings.influxdb_databasebucket, sizeof(mysettings.influxdb_databasebucket), urlEncoded))
    {
    }
    if (GetTextFromKeyValue(httpbuf, "influxOrgId", mysettings.influxdb_orgid, sizeof(mysettings.influxdb_orgid), urlEncoded))
    {
    }
    if (GetTextFromKeyValue(httpbuf, "influxToken", mysettings.influxdb_apitoken, sizeof(mysettings.influxdb_apitoken), urlEncoded))
    {
    }

    if (mysettings.influxdb_loggingFreqSeconds < 5)
    {
        // Safety check
        mysettings.influxdb_loggingFreqSeconds = 5;
    }

    saveConfiguration();

    return SendSuccess(req);
}

// Saves all the BMS controller settings to a JSON file in FLASH
esp_err_t post_saveconfigurationtoflash_json_handler(httpd_req_t *req, bool urlEncoded)
{
    JsonDocument doc;
    GenerateSettingsJSONDocument(doc, &mysettings);

    struct tm timeinfo;

    // getLocalTime has delay() functions in it :-(
    if (getLocalTime(&timeinfo, 1))
    {
        timeinfo.tm_year += 1900;
        // Month is 0 to 11 based!
        timeinfo.tm_mon++;
    }
    else
    {
        memset(&timeinfo, 0, sizeof(tm));
    }

    // LittleFS only supports short filenames
    char filename[32];
    snprintf(filename, sizeof(filename), "/cfg_%04u%02u%02u_%02u%02u%02u.json", timeinfo.tm_year, timeinfo.tm_mon, timeinfo.tm_mday, timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);

    // Get the file
    ESP_LOGI(TAG, "Generating LittleFS file %s", filename);

    // SD card not installed, so write to LITTLEFS instead (internal flash)
    File file = LittleFS.open(filename, "w");
    serializeJson(doc, file);
    file.close();

    return SendSuccess(req);
}

esp_err_t post_savewificonfigtosdcard_json_handler(httpd_req_t *req, bool)
{
    if (SaveWIFIJson(&_wificonfig))
    {
        return SendSuccess(req);
    }

    return SendFailure(req);
}

esp_err_t post_savesetting_json_handler(httpd_req_t *req, bool urlEncoded)
{
    uint32_t tempVariable;

    if (GetKeyValue(httpbuf, "m", &tempVariable, urlEncoded))
    {
        // Check before converting to uint8_t, otherwise 256 would become module zero
        if (tempVariable >= TotalNumberOfCells())
        {
            // request->send(500, "text/plain", "Wrong parameters");
            ESP_LOGE(TAG, "Invalid module %u", tempVariable);
            return httpd_resp_send_500(req);
        }
        else
        {
            auto m = (uint8_t)tempVariable;

            if (cmi[m].ChangesProhibited)
            {
                return SendFailure(req);
            }

            uint8_t BypassOverTempShutdown = 0xFF;
            uint16_t BypassThresholdmV = 0xFFFF;
            float Calibration = 0xFFFF;

            if (GetKeyValue(httpbuf, "BypassOverTempShutdown", &BypassOverTempShutdown, urlEncoded))
            {
                if (GetKeyValue(httpbuf, "BypassThresholdmV", &BypassThresholdmV, urlEncoded))
                {
                    if (GetKeyValue(httpbuf, "Calib", &Calibration, urlEncoded))
                    {
                        if (prg.sendSaveSetting(m, BypassThresholdmV, BypassOverTempShutdown, Calibration))
                        {

                            if (cmi[m].BoardVersionNumber == 490)
                            {
                                int16_t FanSwitchOnT = 30;
                                uint16_t RelayMinV = 1000;
                                uint16_t RelayRangemV = 5;
                                uint16_t RunAwayMinmV = 4000;
                                uint16_t RunAwayDiffmV = 100;

                                GetKeyValue(httpbuf, "FanSwitchOnT", &FanSwitchOnT, urlEncoded);
                                GetKeyValue(httpbuf, "RelayMinV", &RelayMinV, urlEncoded);
                                GetKeyValue(httpbuf, "RelayRange", &RelayRangemV, urlEncoded);

                                GetKeyValue(httpbuf, "RunAwayMinmV", &RunAwayMinmV, urlEncoded);
                                GetKeyValue(httpbuf, "RunAwayDiffmV", &RunAwayDiffmV, urlEncoded);

                                prg.sendSaveAdditionalSetting(m, FanSwitchOnT, RelayMinV, RelayRangemV, RunAwayMinmV, RunAwayDiffmV);
                            }

                            clearModuleValues(m);
                            return SendSuccess(req);
                        }
                    }
                }
            }
        }
    }
    return SendFailure(req);
}

esp_err_t post_savestorage_json_handler(httpd_req_t *req, bool urlEncoded)
{
    // HTML Boolean value, so element is not POST'ed if FALSE/OFF
    mysettings.loggingEnabled = false;
    if (GetKeyValue(httpbuf, "loggingEnabled", &mysettings.loggingEnabled, urlEncoded))
    {
    }

    if (GetKeyValue(httpbuf, "loggingFreq", &mysettings.loggingFrequencySeconds, urlEncoded))
    {
    }

    // Validate
    if (mysettings.loggingFrequencySeconds < 15 || mysettings.loggingFrequencySeconds > 600)
    {
        mysettings.loggingFrequencySeconds = 15;
    }

    saveConfiguration();

    return SendSuccess(req);
}

esp_err_t post_visibletiles_json_handler(httpd_req_t *req, bool urlEncoded)
{
    char keyBuffer[16];

    for (int i = 0; i < sizeof(mysettings.tileconfig) / sizeof(uint16_t); i++)
    {
        mysettings.tileconfig[i] = 0;
        snprintf(keyBuffer, sizeof(keyBuffer), "v%i", i);
        uint16_t temp;
        if (GetKeyValue(httpbuf, keyBuffer, &temp, urlEncoded))
        {
            ESP_LOGD(TAG, "%s=%u", keyBuffer, temp);
            mysettings.tileconfig[i] = temp;
        }
    }

    saveConfiguration();

    return SendSuccess(req);
}

esp_err_t post_savedisplaysetting_json_handler(httpd_req_t *req, bool urlEncoded)
{
    if (GetKeyValue(httpbuf, "VoltageHigh", &mysettings.graph_voltagehigh, urlEncoded))
    {
    }

    if (GetKeyValue(httpbuf, "VoltageLow", &mysettings.graph_voltagelow, urlEncoded))
    {
    }

    // Validate high is greater than low
    if (mysettings.graph_voltagelow > mysettings.graph_voltagehigh || mysettings.graph_voltagelow < 0)
    {
        mysettings.graph_voltagelow = 0;
    }

    if (GetTextFromKeyValue(httpbuf, "Language", mysettings.language, sizeof(mysettings.language), urlEncoded))
    {
    }

    uint8_t sleepSeconds;
    if (GetKeyValue(httpbuf, "TFTSleep", &sleepSeconds, urlEncoded) && sleepSeconds >= 15)
    {
        mysettings.tft_sleep_seconds = sleepSeconds;
    }

    uint8_t graphLabels;
    if (GetKeyValue(httpbuf, "GraphLabels", &graphLabels, urlEncoded) && graphLabels <= 2)
    {
        mysettings.graph_labels = graphLabels;
    }

    // Friendly name is optional, an empty value clears it. Read into a larger buffer so a
    // url encoded value is not truncated mid escape sequence, then limit to the stored size.
    char friendlyName[(sizeof(mysettings.friendly_name) - 1) * 3 + 1];
    if (GetTextFromKeyValue(httpbuf, "FriendlyName", friendlyName, sizeof(friendlyName), urlEncoded))
    {
        // Remove control characters
        size_t o = 0;
        for (size_t i = 0; friendlyName[i] != 0; i++)
        {
            if ((unsigned char)friendlyName[i] >= 0x20 && friendlyName[i] != 0x7F)
                friendlyName[o++] = friendlyName[i];
        }
        friendlyName[o] = 0;

        // Limit to 32 bytes, without cutting a UTF-8 multi-byte character in half
        size_t maxLen = sizeof(mysettings.friendly_name) - 1;
        if (strlen(friendlyName) > maxLen)
        {
            while (maxLen > 0 && ((unsigned char)friendlyName[maxLen] & 0xC0) == 0x80)
                maxLen--;
            friendlyName[maxLen] = 0;
        }
        strlcpy(mysettings.friendly_name, friendlyName, sizeof(mysettings.friendly_name));
    }

    saveConfiguration();

    return SendSuccess(req);
}

esp_err_t post_resetcounters_json_handler(httpd_req_t *req, bool)
{
    // Ask modules to reset bad packet counters
    // If this fails, queue could be full so return error
    if (prg.sendBadPacketCounterReset() && prg.sendResetBalanceCurrentCounter())
    {
        canbus_messages_failed_sent = 0;
        canbus_messages_received = 0;
        canbus_messages_sent = 0;
        canbus_messages_received_error = 0;

        for (auto i = 0; i < maximum_controller_cell_modules; i++)
        {
            cmi[i].badPacketCount = 0;
            cmi[i].PacketReceivedCount = 0;
        }

        // Reset internal counters on CONTROLLER
        receiveProc.ResetCounters();
        prg.ResetCounters();

        return SendSuccess(req);
    }

    return SendFailure(req);
}

// Switch back to the firmware that was running before the last update, then restart
esp_err_t post_swapfirmware_json_handler(httpd_req_t *req, bool)
{
    const char *error = nullptr;
    if (!ESP32Ota_SwitchToPreviousFirmware(&error))
    {
        // An expected refusal (no previous firmware, update running ...) with a message for the web page
        httpd_resp_set_type(req, "application/json");
        setNoStoreCacheControl(req);
        int len = snprintf(httpbuf, BUFSIZE, "{\"success\":false,\"message\":\"%s\"}", error);
        return httpd_resp_send(req, httpbuf, len);
    }

    // Reply first so the web page can wait for the restart, then restart
    SendSuccess(req);
    ESP32Ota_RestartAfterReply("Switch to previous firmware");
}

// Clear the event log (a "log cleared" entry is added)
esp_err_t post_clearevents_json_handler(httpd_req_t *req, bool)
{
    eventlog.Clear();
    return SendSuccess(req);
}

// Erase the saved core dump (crash report) from flash
esp_err_t post_erasecoredump_json_handler(httpd_req_t *req, bool)
{
    // Nothing saved is not an error, the end result is the same
    if (esp_core_dump_image_check() == ESP_OK)
    {
        esp_err_t result = esp_core_dump_image_erase();
        if (result != ESP_OK)
        {
            ESP_LOGE(TAG, "Core dump erase failed [%x]", result);
            return SendFailure(req);
        }
    }

    return SendSuccess(req);
}

esp_err_t post_sdmount_json_handler(httpd_req_t *req, bool)
{
    if (_avrsettings.programmingModeEnabled)
    {
        return SendFailure(req);
    }

    card_action = CardAction::Mount;
    // mountSDCard();

    return SendSuccess(req);
}
esp_err_t post_sdunmount_json_handler(httpd_req_t *req, bool)
{
    if (_avrsettings.programmingModeEnabled)
    {
        return SendFailure(req);
    }

    // Raise a flag to indicate the action we want, the actual SD card mount/unmount
    // takes place in loop()
    // unmountSDCard();
    card_action = CardAction::Unmount;

    return SendSuccess(req);
}

esp_err_t post_enableavrprog_json_handler(httpd_req_t *req, bool)
{
    // unmountSDCard();

    _avrsettings.programmingModeEnabled = true;

    return SendSuccess(req);
}
esp_err_t post_disableavrprog_json_handler(httpd_req_t *req, bool)
{
    _avrsettings.programmingModeEnabled = false;

    // Try and remount the SD card
    // mountSDCard();

    return SendSuccess(req);
}

esp_err_t post_savers485settings_json_handler(httpd_req_t *req, bool urlEncoded)
{
    uint32_t tempVariable;

    if (GetKeyValue(httpbuf, "rs485baudrate", &tempVariable, urlEncoded))
    {
        mysettings.rs485baudrate = (int)tempVariable;
    }

    if (GetKeyValue(httpbuf, "rs485databit", &tempVariable, urlEncoded))
    {
        mysettings.rs485databits = (uart_word_length_t)tempVariable;
    }

    if (GetKeyValue(httpbuf, "rs485parity", &tempVariable, urlEncoded))
    {
        mysettings.rs485parity = (uart_parity_t)tempVariable;
    }

    if (GetKeyValue(httpbuf, "rs485stopbit", &tempVariable, urlEncoded))
    {
        mysettings.rs485stopbits = (uart_stop_bits_t)tempVariable;
    }

    saveConfiguration();

    ConfigureRS485();
    return SendSuccess(req);
}

esp_err_t post_savechargeconfig_json_handler(httpd_req_t *req, bool urlEncoded)
{
    uint8_t temp;

    // If a user updates the charge config, reset the charging mode as well
    RequestChargingModeReset();

    if (GetKeyValue(httpbuf, "protocol", &temp, urlEncoded))
    {
        mysettings.protocol = (ProtocolEmulation)temp;
    }
    else
    {
        // Field not found/invalid, so disable
        mysettings.protocol = ProtocolEmulation::EMULATION_DISABLED;
        mysettings.canbusinverter = CanBusInverter::INVERTER_GENERIC;
        mysettings.canbusbaud = 500;
    }

    // Default value
    mysettings.canbusinverter = CanBusInverter::INVERTER_GENERIC;
    if (GetKeyValue(httpbuf, "canbusinverter", &temp, urlEncoded))
    {
        mysettings.canbusinverter = (CanBusInverter)temp;
    }

    GetKeyValue(httpbuf, "canbusbaud", &mysettings.canbusbaud, urlEncoded);

    GetKeyValue(httpbuf, "nominalbatcap", &mysettings.nominalbatcap, urlEncoded);
    GetKeyValue(httpbuf, "nominalcellmv", &mysettings.nominalcellmv, urlEncoded);
    GetKeyValue(httpbuf, "cellminmv", &mysettings.cellminmv, urlEncoded);
    GetKeyValue(httpbuf, "cellmaxmv", &mysettings.cellmaxmv, urlEncoded);
    GetKeyValue(httpbuf, "kneemv", &mysettings.kneemv, urlEncoded);
    GetKeyValue(httpbuf, "cellmaxspikemv", &mysettings.cellmaxspikemv, urlEncoded);

    float temp_float;

    if (GetKeyValue(httpbuf, "cur_val1", &temp_float, urlEncoded))
    {
        mysettings.current_value1 = (uint16_t)(10 * temp_float);
    }

    if (GetKeyValue(httpbuf, "cur_val2", &temp_float, urlEncoded))
    {
        mysettings.current_value2 = (uint16_t)(10 * temp_float);
    }

    if (GetKeyValue(httpbuf, "sensitivity", &temp_float, urlEncoded))
    {
        mysettings.sensitivity = (int16_t)(10 * temp_float);
    }
    if (GetKeyValue(httpbuf, "chargevolt", &temp_float, urlEncoded))
    {
        mysettings.chargevolt = (uint16_t)(10 * temp_float);
    }
    if (GetKeyValue(httpbuf, "chargecurrent", &temp_float, urlEncoded))
    {
        mysettings.chargecurrent = (uint16_t)(10 * temp_float);
    }
    if (GetKeyValue(httpbuf, "dischargecurrent", &temp_float, urlEncoded))
    {
        mysettings.dischargecurrent = (uint16_t)(10 * temp_float);
    }
    if (GetKeyValue(httpbuf, "dischargevolt", &temp_float, urlEncoded))
    {
        mysettings.dischargevolt = (uint16_t)(10 * temp_float);
    }
    mysettings.stopchargebalance = false;
    GetKeyValue(httpbuf, "stopchargebalance", &mysettings.stopchargebalance, urlEncoded);

    mysettings.socoverride = false;
    GetKeyValue(httpbuf, "socoverride", &mysettings.socoverride, urlEncoded);

    mysettings.socforcelow = false;
    GetKeyValue(httpbuf, "socforcelow", &mysettings.socforcelow, urlEncoded);

    mysettings.dynamiccharge = false;
    GetKeyValue(httpbuf, "dynamiccharge", &mysettings.dynamiccharge, urlEncoded);

    mysettings.preventcharging = false;
    GetKeyValue(httpbuf, "preventcharging", &mysettings.preventcharging, urlEncoded);

    mysettings.preventdischarge = false;
    GetKeyValue(httpbuf, "preventdischarge", &mysettings.preventdischarge, urlEncoded);

    GetKeyValue(httpbuf, "chargetemplow", &mysettings.chargetemplow, urlEncoded);
    GetKeyValue(httpbuf, "chargetemphigh", &mysettings.chargetemphigh, urlEncoded);
    GetKeyValue(httpbuf, "dischargetemplow", &mysettings.dischargetemplow, urlEncoded);
    GetKeyValue(httpbuf, "dischargetemphigh", &mysettings.dischargetemphigh, urlEncoded);

    GetKeyValue(httpbuf, "absorptimer", &mysettings.absorptiontimer, urlEncoded);

    if (GetKeyValue(httpbuf, "floatvolt", &temp_float, urlEncoded))
    {
        mysettings.floatvoltage = (uint16_t)(10 * temp_float);
    }
    GetKeyValue(httpbuf, "floattimer", &mysettings.floatvoltagetimer, urlEncoded);
    GetKeyValue(httpbuf, "socresume", &mysettings.stateofchargeresumevalue, urlEncoded);

    if (mysettings.protocol == ProtocolEmulation::EMULATION_DISABLED)
    {
        // Reset CAN counters if its disabled.
        canbus_messages_received = 0;
        canbus_messages_received_error = 0;
        canbus_messages_sent = 0;
        canbus_messages_failed_sent = 0;
    }

    // Default GENERIC inverter for VICTRON integration
    if (mysettings.protocol == ProtocolEmulation::CANBUS_VICTRON)
    {
        mysettings.canbusinverter = CanBusInverter::INVERTER_GENERIC;
    }

    GetKeyValue(httpbuf, "expected_cycles", &mysettings.soh_lifetime_battery_cycles, urlEncoded);
    GetKeyValue(httpbuf, "eol_capacity", &mysettings.soh_eol_capacity, urlEncoded);

    if (GetKeyValue(httpbuf, "total_ah_discharge", &mysettings.soh_total_milliamphour_out, urlEncoded))
    {
        mysettings.soh_total_milliamphour_out = mysettings.soh_total_milliamphour_out * 1000;
    }
    if (GetKeyValue(httpbuf, "total_ah_charge", &mysettings.soh_total_milliamphour_in, urlEncoded))
    {
        mysettings.soh_total_milliamphour_in = mysettings.soh_total_milliamphour_in * 1000;
    }

    CalculateStateOfHealth(&mysettings);

    saveConfiguration();

   // Notify the RS458 RX task that might be in bocking state (after enabling the RS485_PYLONTECH emulation)
   if (rs485_rx_task_handle != NULL)
   {
     xTaskNotify(rs485_rx_task_handle, 0x00, eNotifyAction::eNoAction);
   }

    return SendSuccess(req);
}

esp_err_t post_savecmrelay_json_handler(httpd_req_t *req, bool urlEncoded)
{
    currentmonitoring_struct newvalues;
    // Set everything to zero/false
    memset(&newvalues, 0, sizeof(currentmonitoring_struct));

    newvalues.TempCompEnabled = false;

    bool tempBool;

    if (GetKeyValue(httpbuf, "TempCompEnabled", &tempBool, urlEncoded))
    {
        newvalues.TempCompEnabled = tempBool;
    }

    if (GetKeyValue(httpbuf, "cmTMPOL", &tempBool, urlEncoded))
    {
        newvalues.RelayTriggerTemperatureOverLimit = tempBool;
    }

    if (GetKeyValue(httpbuf, "cmCURROL", &tempBool, urlEncoded))
    {
        newvalues.RelayTriggerCurrentOverLimit = tempBool;
    }

    if (GetKeyValue(httpbuf, "cmCURRUL", &tempBool, urlEncoded))
    {
        newvalues.RelayTriggerCurrentUnderLimit = tempBool;
    }

    if (GetKeyValue(httpbuf, "cmVOLTOL", &tempBool, urlEncoded))
    {
        newvalues.RelayTriggerVoltageOverlimit = tempBool;
    }

    if (GetKeyValue(httpbuf, "cmVOLTUL", &tempBool, urlEncoded))
    {
        newvalues.RelayTriggerVoltageUnderlimit = tempBool;
    }
    if (GetKeyValue(httpbuf, "cmPOL", &tempBool, urlEncoded))
    {
        newvalues.RelayTriggerPowerOverLimit = tempBool;
    }

    if (mysettings.currentMonitoringEnabled)
    {
        if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS)
        {
            CurrentMonitorSetRelaySettingsExternal(newvalues);
        }
        if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_INTERNAL)
        {
            CurrentMonitorSetRelaySettingsInternal(newvalues);
        }
    }

    return SendSuccess(req);
}

/// @brief Generates new home assistant API key and stored into flash
/// @param req
/// @param urlEncoded
/// @return
esp_err_t post_homeassistant_apikey_json_handler(httpd_req_t *req, bool urlEncoded)
{
    char buffer[32];

    // Compare existing key to stored value, if they match allow generation of new key
    if (GetTextFromKeyValue(httpbuf, "haAPI", buffer, sizeof(buffer), urlEncoded))
    {
        if (strncmp(mysettings.homeassist_apikey, buffer, strlen(mysettings.homeassist_apikey)) != 0)
        {
            ESP_LOGE(TAG, "Incorrect ApiKey in form variable %s", buffer);
            return SendFailure(req);
        }

        memset(&mysettings.homeassist_apikey, 0, sizeof(mysettings.homeassist_apikey));
        randomCharacters(mysettings.homeassist_apikey, sizeof(mysettings.homeassist_apikey) - 1);
        saveConfiguration();

        ESP_LOGI(TAG, "new ha apikey=%s", mysettings.homeassist_apikey);

        return SendSuccess(req);
    }

    return SendFailure(req);
}

esp_err_t post_savenetconfig_json_handler(httpd_req_t *req, bool urlEncoded)
{
    char buffer[32];

    uint32_t new_ip = 0;
    uint32_t new_netmask = 0;
    uint32_t new_gw = 0;
    uint32_t new_dns1 = 0;
    uint32_t new_dns2 = 0;

    ip4_addr_t ipadd;

    if (GetTextFromKeyValue(httpbuf, "new_ip", buffer, sizeof(buffer), urlEncoded))
    {
        if (ip4addr_aton(buffer, &ipadd))
        {
            new_ip = ipadd.addr;
        }
    }
    if (GetTextFromKeyValue(httpbuf, "new_netmask", buffer, sizeof(buffer), urlEncoded))
    {
        if (ip4addr_aton(buffer, &ipadd))
        {
            new_netmask = ipadd.addr;
        }
    }
    if (GetTextFromKeyValue(httpbuf, "new_gw", buffer, sizeof(buffer), urlEncoded))
    {
        if (ip4addr_aton(buffer, &ipadd))
        {
            new_gw = ipadd.addr;
        }
    }
    if (GetTextFromKeyValue(httpbuf, "new_dns1", buffer, sizeof(buffer), urlEncoded))
    {
        if (ip4addr_aton(buffer, &ipadd))
        {
            new_dns1 = ipadd.addr;
        }
    }
    if (GetTextFromKeyValue(httpbuf, "new_dns2", buffer, sizeof(buffer), urlEncoded))
    {
        if (ip4addr_aton(buffer, &ipadd))
        {
            new_dns2 = ipadd.addr;
        }
    }

    if (new_ip == 0)
    {
        // Default back to DHCP, clear all the manual settings
        _wificonfig.manualConfig = 0;
        _wificonfig.wifi_ip = 0;
        _wificonfig.wifi_netmask = 0;
        _wificonfig.wifi_gateway = 0;
        _wificonfig.wifi_dns1 = 0;
        _wificonfig.wifi_dns2 = 0;
    }
    else
    {
        // Basic validation for invalid address details
        if ((new_netmask == 0) || (new_gw == 0) || (new_dns1 == 0))
        {
            ESP_LOGE(TAG, "Invalid manual network values - rejected");
            return SendFailure(req);
        }

        _wificonfig.manualConfig = 1;
        _wificonfig.wifi_ip = new_ip;
        _wificonfig.wifi_netmask = new_netmask;
        _wificonfig.wifi_gateway = new_gw;
        _wificonfig.wifi_dns1 = new_dns1;
        _wificonfig.wifi_dns2 = new_dns2;
    }

    // Save WIFI config
    SaveWIFI(&_wificonfig);

    // Attempt to save to SD card - but this may not be installed
    SaveWIFIJson(&_wificonfig);

    return SendSuccess(req);
}

esp_err_t post_setsoc_json_handler(httpd_req_t *req, bool urlEncoded)
{
    float new_soc = 0;
    if (GetKeyValue(httpbuf, "setsoc", &new_soc, urlEncoded))
    {
        if (CurrentMonitorSetSOC(new_soc))
        {
            return SendSuccess(req);
        }
    }
    return SendFailure(req);
}

esp_err_t post_resetdailyahcount_json_handler(httpd_req_t *req, bool)
{
    if (CurrentMonitorResetDailyAmpHourCounters())
    {
        return SendSuccess(req);
    }
    return SendFailure(req);
}

esp_err_t post_savecmbasic_json_handler(httpd_req_t *req, bool urlEncoded)
{
    uint16_t shuntmaxcur = 0;
    if (GetKeyValue(httpbuf, "shuntmaxcur", &shuntmaxcur, urlEncoded))
    {
        uint16_t shuntmv = 0;
        if (GetKeyValue(httpbuf, "shuntmv", &shuntmv, urlEncoded))
        {
            uint16_t batterycapacity = 0;
            if (GetKeyValue(httpbuf, "cmbatterycapacity", &batterycapacity, urlEncoded))
            {
                float fullchargevolt = 0;
                if (GetKeyValue(httpbuf, "cmfullchargevolt", &fullchargevolt, urlEncoded))
                {
                    float tailcurrent = 0;
                    if (GetKeyValue(httpbuf, "cmtailcurrent", &tailcurrent, urlEncoded))
                    {
                        float chargeefficiency = 0;
                        if (GetKeyValue(httpbuf, "cmchargeefficiency", &chargeefficiency, urlEncoded))
                        {
                            CurrentMonitorSetBasicSettings(shuntmv, shuntmaxcur, batterycapacity, fullchargevolt, tailcurrent, chargeefficiency);
                            return SendSuccess(req);
                        }
                    }
                }
            }
        }
    }

    return SendFailure(req);
}

esp_err_t post_savecmadvanced_json_handler(httpd_req_t *req, bool urlEncoded)
{
    currentmonitoring_struct newvalues;
    // Set everything to zero/false
    memset(&newvalues, 0, sizeof(currentmonitoring_struct));

    // TODO: We need more validation here to check values are correct and all supplied.

    if (GetKeyValue(httpbuf, "cmcalibration", &newvalues.modbus.shuntcal, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "cmtemplimit", &newvalues.modbus.temperaturelimit, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "cmundervlimit", &newvalues.modbus.undervoltagelimit, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "cmovervlimit", &newvalues.modbus.overvoltagelimit, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "cmoverclimit", &newvalues.modbus.overcurrentlimit, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "cmunderclimit", &newvalues.modbus.undercurrentlimit, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "cmoverplimit", &newvalues.modbus.overpowerlimit, urlEncoded))
    {
    }
    if (GetKeyValue(httpbuf, "cmtempcoeff", &newvalues.modbus.shunttempcoefficient, urlEncoded))
    {
    }

    CurrentMonitorSetAdvancedSettings(newvalues);

    return SendSuccess(req);
}

esp_err_t post_avrprog_json_handler(httpd_req_t *req, bool urlEncoded)
{
    uint16_t filenumber;

    if (!GetKeyValue(httpbuf, "file", &filenumber, urlEncoded))
    {
        return SendFailure(req);
    }

    JsonDocument doc;

    int bufferused = 0;

    if (!_avrsettings.programmingModeEnabled)
    {
        httpd_resp_set_type(req, "application/json");
        setNoStoreCacheControl(req);

        doc["message"] = "Failed: Programming mode not enabled";
        bufferused += serializeJson(doc, httpbuf, BUFSIZE);

        return httpd_resp_send(req, httpbuf, bufferused);
    }

    auto manifestfilename = String("/avr/manifest.json");

    if (LittleFS.exists(manifestfilename))
    {
        JsonDocument jsonmanifest;
        File file = LittleFS.open(manifestfilename);
        DeserializationError error = deserializeJson(jsonmanifest, file);
        if (error != DeserializationError::Ok)
        {
            ESP_LOGE(TAG, "Error deserialize Json");
            return SendFailure(req);
        }
        else
        {
            // File open
            // ESP_LOGI(TAG, "Loaded manifest.json");

            JsonArray toplevel = jsonmanifest["avrprog"];

            int arraySize = jsonmanifest["avrprog"].size();

            if (filenumber > arraySize)
            {
                ESP_LOGE(TAG, "Index outsize array %i > %i", filenumber, arraySize);
                return SendFailure(req);
            }

            JsonObject x = toplevel[filenumber];

            _avrsettings.efuse = (uint8_t)strtoul(x["efuse"].as<String>().c_str(), nullptr, 16);
            _avrsettings.hfuse = (uint8_t)strtoul(x["hfuse"].as<String>().c_str(), nullptr, 16);
            _avrsettings.lfuse = (uint8_t)strtoul(x["lfuse"].as<String>().c_str(), nullptr, 16);
            _avrsettings.mcu = (uint32_t)strtoul(x["mcu"].as<String>().c_str(), nullptr, 16);

            String avrfilename = String("/avr/") + x["name"].as<String>();

            avrfilename.toCharArray(_avrsettings.filename, sizeof(_avrsettings.filename));
        }
        file.close();

        _avrsettings.progresult = 0xFF;
        _avrsettings.inProgress = true;

        ESP_LOGI(TAG, "Notify AVR task");
        // Fire task to start the AVR programming
        xTaskNotify(avrprog_task_handle, 0x00, eNotifyAction::eNoAction);
        httpd_resp_set_type(req, "application/json");
        setNoStoreCacheControl(req);

        doc["started"] = 1;
        doc["message"] = "Started";

        bufferused += serializeJson(doc, httpbuf, BUFSIZE);

        return httpd_resp_send(req, httpbuf, bufferused);
    }
    else
    {
        ESP_LOGE(TAG, "Cannot find file %s", manifestfilename);
    }

    // No files!
    return SendFailure(req);
}

esp_err_t post_savecurrentmon_json_handler(httpd_req_t *req, bool urlEncoded)
{
    // Clear out the values, they may be from a different device. This also restarts the "not responding"
    // timeout before monitoring is enabled, so the rules don't raise an error before the first reading.
    ResetCurrentMonitorReadings();

    mysettings.currentMonitoringEnabled = false;
    if (GetKeyValue(httpbuf, "CurrentMonEnabled", &mysettings.currentMonitoringEnabled, urlEncoded))
    {
    }

    if (GetKeyValue(httpbuf, "modbusAddress", &mysettings.currentMonitoringModBusAddress, urlEncoded))
    {
    }

    uint8_t CurrentMonDev;
    if (GetKeyValue(httpbuf, "CurrentMonDev", &CurrentMonDev, urlEncoded))
    {
        mysettings.currentMonitoringDevice = (CurrentMonitorDevice)CurrentMonDev;
    }

    if (mysettings.currentMonitoringEnabled == false)
    {
        // Switch off current monitor
        mysettings.currentMonitoringDevice = CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS;
        mysettings.currentMonitoringModBusAddress = 90;
    }

    saveConfiguration();

    return SendSuccess(req);
}
esp_err_t post_saverules_json_handler(httpd_req_t *req, bool urlEncoded)
{
    char textBuffer[32];

    char keyBuffer[32];

    // relaytype
    for (int i = 0; i < RELAY_TOTAL; i++)
    {
        snprintf(keyBuffer, sizeof(keyBuffer), "relaytype%i", (i + 1));

        if (GetTextFromKeyValue(httpbuf, keyBuffer, textBuffer, sizeof(textBuffer), urlEncoded))
        {
            ESP_LOGD(TAG, "%s=%s", keyBuffer, textBuffer);

            // Default
            RelayType oldValue = mysettings.relaytype[i];
            if (strcmp(textBuffer, "Pulse") == 0)
            {
                mysettings.relaytype[i] = RelayType::RELAY_PULSE;
            }
            else
            {
                mysettings.relaytype[i] = RelayType::RELAY_STANDARD;
            }

            if (oldValue != mysettings.relaytype[i])
            {
                // The type of relay has changed - we probably need to reset something here
                ESP_LOGI(TAG, "Type of relay has changed");
                previousRelayState[i] = RelayState::RELAY_X;
            }
        }
    }

    // Relay default
    for (int i = 0; i < RELAY_TOTAL; i++)
    {
        snprintf(keyBuffer, sizeof(keyBuffer), "defaultrelay%i", (i + 1));

        if (GetTextFromKeyValue(httpbuf, keyBuffer, textBuffer, sizeof(textBuffer), urlEncoded))
        {
            ESP_LOGD(TAG, "%s=%s", keyBuffer, textBuffer);

            // Default
            mysettings.rulerelaydefault[i] = RelayState::RELAY_OFF;
            if (strcmp(textBuffer, "On") == 0)
            {
                mysettings.rulerelaydefault[i] = RelayState::RELAY_ON;
            }
        }
    }

    for (int rule = 0; rule < RELAY_RULES; rule++)
    {
        snprintf(keyBuffer, sizeof(keyBuffer), "rule%ivalue", rule);

        int32_t tempint32;
        if (GetKeyValue(httpbuf, keyBuffer, &tempint32, urlEncoded))
        {
            ESP_LOGD(TAG, "%s=%i", keyBuffer, tempint32);

            mysettings.rulevalue[rule] = tempint32;
        }

        snprintf(keyBuffer, sizeof(keyBuffer), "rule%ihyst", rule);
        if (GetKeyValue(httpbuf, keyBuffer, &tempint32, urlEncoded))
        {
            ESP_LOGD(TAG, "%s=%i", keyBuffer, tempint32);

            mysettings.rulehysteresis[rule] = tempint32;
        }

        // Rule/relay processing
        for (int i = 0; i < RELAY_TOTAL; i++)
        {
            snprintf(keyBuffer, sizeof(keyBuffer), "rule%irelay%i", rule, (i + 1));

            if (GetTextFromKeyValue(httpbuf, keyBuffer, textBuffer, sizeof(textBuffer), urlEncoded))
            {
                ESP_LOGD(TAG, "%s=%s", keyBuffer, textBuffer);
                mysettings.rulerelaystate[rule][i] = strcmp(textBuffer, "X") == 0 ? RELAY_X : strcmp(textBuffer, "On") == 0 ? RelayState::RELAY_ON
                                                                                                                            : RelayState::RELAY_OFF;
            }
        }

        // Reset state of rules after updating the new values
        RequestRulesReset();
    }

    saveConfiguration();

    return SendSuccess(req);
}

esp_err_t post_restoreconfig_json_handler(httpd_req_t *req, bool urlEncoded)
{
    JsonDocument doc;

    bool success = false;

    if (_avrsettings.programmingModeEnabled)
    {
        return SendFailure(req);
    }

    char filename[128];
    // Prepend "/"
    strcpy(filename, "/");

    if (!GetTextFromKeyValue(httpbuf, "filename", &filename[1], sizeof(filename) - 1, urlEncoded))
    {
        ESP_LOGE(TAG, "Unable to decode filename");
        return SendFailure(req);
    }

    uint16_t flashram = 0;
    GetKeyValue(httpbuf, "flashram", &flashram, urlEncoded);

    if (flashram == 0)
    {
        if (!_sd_card_installed)
        {
            return SendFailure(req);
        }

        if (hal.GetVSPIMutex())
        {
            if (SD.exists(filename))
            {
                ESP_LOGI(TAG, "Restore SD config from %s", filename);

                File file = SD.open(filename, "r");

                // Deserialize the JSON document
                DeserializationError error = deserializeJson(doc, file);
                if (error)
                {
                    ESP_LOGE(TAG, "Deserialization Error");
                }
                else
                {
                    // Restore the config...
                    diybms_eeprom_settings myset;

                    JSONToSettings(doc, &myset);
                    // Repair any bad values
                    ValidateConfiguration(&myset);

                    // Copy the new settings over top of old
                    memcpy(&mysettings, &myset, sizeof(mysettings));

                    saveConfiguration();

                    success = true;
                }

                file.close();
            }
            else
            {
                ESP_LOGE(TAG, "File does not exist %s", filename);
            }

            hal.ReleaseVSPIMutex();
        }
    }

    if (flashram == 1)
    {
        if (LittleFS.exists(filename))
        {
            ESP_LOGI(TAG, "Restore LittleFS config from %s", filename);

            File file = LittleFS.open(filename, "r");

            // Deserialize the JSON document
            DeserializationError error = deserializeJson(doc, file);
            if (error)
            {
                ESP_LOGE(TAG, "Deserialization Error");
            }
            else
            {
                // Restore the config...
                diybms_eeprom_settings myset;
                JSONToSettings(doc, &myset);
                // Free up the memory
                doc.clear();
                // Repair any bad values
                ValidateConfiguration(&myset);

                // Copy the new settings over top of old
                memcpy(&mysettings, &myset, sizeof(mysettings));

                saveConfiguration();

                success = true;
            }

            file.close();
        }
        else
        {
            ESP_LOGE(TAG, "File does not exist %s", filename);
        }
    }

    if (success)
    {
        return SendSuccess(req);
    }

    return SendFailure(req);
}

// Delete a file from the SD card (the root folder only, never a folder)
esp_err_t post_deletefile_json_handler(httpd_req_t *req, bool urlEncoded)
{
    if (_avrsettings.programmingModeEnabled || !_sd_card_installed)
    {
        return SendFailure(req);
    }

    char filename[128];
    // Prepend "/"
    filename[0] = '/';

    if (!GetTextFromKeyValue(httpbuf, "filename", &filename[1], sizeof(filename) - 1, urlEncoded))
    {
        ESP_LOGE(TAG, "Unable to decode filename");
        return SendFailure(req);
    }

    // A plain file name only: no folders, no way of climbing out of the root folder
    if (filename[1] == 0 || strchr(&filename[1], '/') != nullptr || strchr(&filename[1], '\\') != nullptr ||
        strstr(&filename[1], "..") != nullptr)
    {
        ESP_LOGE(TAG, "Delete file refused, bad name");
        return SendFailure(req);
    }

    bool success = false;
    if (hal.GetVSPIMutex())
    {
        File f = SD.open(filename, "r");
        const bool isFile = f && !f.isDirectory();
        f.close();

        if (isFile)
        {
            success = SD.remove(filename);
            ESP_LOGI(TAG, "Delete SD file %s, result=%u", filename, (uint8_t)success);
        }
        else
        {
            ESP_LOGE(TAG, "Delete file refused, %s is not a file", filename);
        }

        hal.ReleaseVSPIMutex();
    }

    return success ? SendSuccess(req) : SendFailure(req);
}

esp_err_t save_data_handler(httpd_req_t *req)
{
    // ESP_LOGI(TAG, "JSON call");

    if (!getPostDataIntoBuffer(req))
    {
        // Fail...
        return httpd_resp_send_500(req);
    }

    bool urlEncoded = HasURLEncodedHeader(req);

    // Need to validate POST variable XSS....
    if (!validateXSSWithPOST(req, httpbuf, urlEncoded))
    {
        return ESP_FAIL;
    }

    // Lookup table lives in flash (const POD), not built on the stack per request
    struct PostRoute
    {
        const char *name;
        esp_err_t (*handler)(httpd_req_t *req, bool urlEncoded);
    };
    static const PostRoute routes[] = {
            {"savebankconfig", post_savebankconfig_json_handler},
            {"saventp", post_saventp_json_handler},
            {"saveglobalsetting", post_saveglobalsetting_json_handler},
            {"savemqtt", post_savemqtt_json_handler},
            {"saveinfluxdb", post_saveinfluxdbsetting_json_handler},
            {"saveconfigtofile", post_saveconfigurationtoflash_json_handler},
            {"wificonfigtofile", post_savewificonfigtosdcard_json_handler},
            {"savesetting", post_savesetting_json_handler},
            {"restartcontroller", post_restartcontroller_json_handler},
            {"saverules", post_saverules_json_handler},
            {"savedisplaysetting", post_savedisplaysetting_json_handler},
            {"savestorage", post_savestorage_json_handler},
            {"resetcounters", post_resetcounters_json_handler},
            {"erasecoredump", post_erasecoredump_json_handler},
            {"clearevents", post_clearevents_json_handler},
            {"swapfirmware", post_swapfirmware_json_handler},
            {"sdmount", post_sdmount_json_handler},
            {"sdunmount", post_sdunmount_json_handler},
            {"enableavrprog", post_enableavrprog_json_handler},
            {"disableavrprog", post_disableavrprog_json_handler},
            {"avrprog", post_avrprog_json_handler},
            {"savers485settings", post_savers485settings_json_handler},
            {"savecurrentmon", post_savecurrentmon_json_handler},
            {"savecmbasic", post_savecmbasic_json_handler},
            {"savecmadvanced", post_savecmadvanced_json_handler},
            {"savecmrelay", post_savecmrelay_json_handler},
            {"restoreconfig", post_restoreconfig_json_handler},
            {"deletefile", post_deletefile_json_handler},
            {"savechargeconfig", post_savechargeconfig_json_handler},
            {"visibletiles", post_visibletiles_json_handler},
            {"dailyahreset", post_resetdailyahcount_json_handler},
            {"setsoc", post_setsoc_json_handler},
            {"savenetconfig", post_savenetconfig_json_handler},
            {"newhaapikey", post_homeassistant_apikey_json_handler},
    };

    const char *name = req->uri;
    if (strncmp(name, "/post/", 6) == 0)
    {
        // skip over first 6 characters "/post/" characters
        name += 6;
    }

    for (const auto &route : routes)
    {
        if (strcmp(name, route.name) == 0)
        {
            // Found it
            ESP_LOGI(TAG, "API post: %s", name);
            return route.handler(req, urlEncoded);
        }
    }

    ESP_LOGE(TAG, "No API post match: %s", name);

    return httpd_resp_send_500(req);
}
