#include "ECMP-BATTERY.h"
#include <cstdio>
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../datalayer/datalayer_extended.h"  //For More Battery Info page
#include "../devboard/utils/events.h"
#include "../devboard/webserver/checked_html.h"

/* TODO:
This integration is still ongoing. The same integration can be used on multiple variants of the Stellantis platforms
- eCMP: Disable the isolation resistance requirement that opens contactors after 30s under load. Factory mode?

- MysteryVan: Map more values from constantly transmitted instead of PID
- ADD CAN sending towards the battery (CAN-logs of full vehicle wanted!)
  - Following CAN messages need to be sent towards it:
  - VCU: 4C9 , 565 , 398, 448, 458, 4F1 , 342,  3E2 , 402 , 422 , 482 4D1
  - CMM: 478 , 558, 1A8, 4B8 1F8 498 4E8
  - OBC: 531 441 541 551 3C1
  - BSIInfo_382
  - VCU_BSI_Wakeup_27A
  - V2_BSI_552
  - CRASH_4C8
  - EVSE plug in (optional): 108, 109, 119
  - CRASH_4C8
  - CRNT_SENS_095
  - MCU 526
  - JDD 55F NEW

- STLA medium: Everything missing
- ADD CAN sending towards the battery (CAN-logs of full vehicle wanted!)
*/

/* Do not change code below unless you are sure what you are doing */
void EcmpBattery::update_values() {

  if (!MysteryVan) {  //Normal eCMP platform
    datalayer_battery->status.real_soc = battery_soc * 10;

    // Pack SOH from UDS 0xD860 (bytes 1-2, Q12.4 = 1/16 % per bit) with 0xD4B5 min_cell_soh fallback
    uint16_t soh_raw = 0;
    if (pid_energy_capacity != NOT_SAMPLED_YET) {
      soh_raw = static_cast<uint16_t>(pid_energy_capacity & 0xFFFF);
    } else if (cell_soh_valid) {
      soh_raw = min_cell_soh;
    }
    if (soh_raw > 0 && soh_raw < 0xFFFF) {
      datalayer_battery->status.soh_pptt = raw_cell_soh_to_pptt(soh_raw);
    }

    datalayer_battery->status.voltage_dV = battery_voltage * 10;

    // If High Precision Current is available, use it
    if (pid_current != NOT_SAMPLED_YET && datalayer.system.status.system_status != FAULT) {
      datalayer_battery->status.current_dA = static_cast<int16_t>(pid_current / 100);
    } else {  //Low precision
      datalayer_battery->status.current_dA = -(battery_current * 10);
    }

    datalayer_battery->status.active_power_W =  //Power in watts, Negative = charging batt
        ((datalayer_battery->status.voltage_dV * datalayer_battery->status.current_dA) / 100);

    datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
        (static_cast<double>(datalayer_battery->status.real_soc) / 10000) * datalayer_battery->info.total_capacity_Wh);

    if (has_362_power_limits) {
      datalayer_battery->status.max_charge_power_W = battery_MaxChargePower30s_W;
      datalayer_battery->status.max_discharge_power_W = battery_MaxDischargePower30s_W;
    } else {
      datalayer_battery->status.max_charge_power_W =
          static_cast<uint32_t>(battery_AllowedMaxChargeCurrent) * battery_voltage;
      datalayer_battery->status.max_discharge_power_W =
          static_cast<uint32_t>(battery_AllowedMaxDischargeCurrent) * battery_voltage;
    }

    datalayer_battery->status.temperature_min_dC = battery_lowestTemperature * 10;

    datalayer_battery->status.temperature_max_dC = battery_highestTemperature * 10;

    // Initialize min and max, lets find which cells are min and max!
    uint16_t min_cell_mv_value = std::numeric_limits<uint16_t>::max();
    uint16_t max_cell_mv_value = 0;
    // Loop to find the min and max while ignoring zero values
    for (uint8_t i = 0; i < datalayer_battery->info.number_of_cells; ++i) {
      uint16_t voltage_mV = datalayer_battery->status.cell_voltages_mV[i];
      if (voltage_mV != 0) {  // Skip unread values (0)
        min_cell_mv_value = std::min(min_cell_mv_value, voltage_mV);
        max_cell_mv_value = std::max(max_cell_mv_value, voltage_mV);
      }
    }
    // If all array values are 0, reset min/max to 3700
    if (min_cell_mv_value == std::numeric_limits<uint16_t>::max()) {
      min_cell_mv_value = 3700;
      max_cell_mv_value = 3700;
    }

    datalayer_battery->status.cell_min_voltage_mV = min_cell_mv_value;
    datalayer_battery->status.cell_max_voltage_mV = max_cell_mv_value;
  } else {  //Some variant of the 50/75kWh battery that is not using the eCMP CAN mappings.
    // For these batteries we need to use the OBD2 PID polled values

    if (pid_energy_capacity != NOT_SAMPLED_YET) {
      datalayer_battery->status.remaining_capacity_Wh = pid_energy_capacity;
      // calculate SOC based on datalayer.battery.info.total_capacity_Wh and remaining_capacity_Wh
      datalayer_battery->status.real_soc = (uint16_t)(((float)datalayer_battery->status.remaining_capacity_Wh /
                                                       datalayer_battery->info.total_capacity_Wh) *
                                                      10000);
    }

    if (cell_soh_valid) {
      datalayer_battery->status.soh_pptt = raw_cell_soh_to_pptt(min_cell_soh);
    }

    if (pid_pack_voltage != NOT_SAMPLED_YET) {
      datalayer_battery->status.voltage_dV = pid_pack_voltage + 800;
    }

    if (pid_max_charge_10s != NOT_SAMPLED_YET) {
      datalayer_battery->status.max_charge_power_W = pid_max_charge_10s;
    }

    if (pid_max_discharge_10s != NOT_SAMPLED_YET) {
      datalayer_battery->status.max_discharge_power_W = pid_max_discharge_10s;
    }

    if ((pid_highest_temperature != 127) && (pid_lowest_temperature != 127)) {
      datalayer_battery->status.temperature_max_dC = pid_highest_temperature * 10;
      datalayer_battery->status.temperature_min_dC = pid_lowest_temperature * 10;
    }

    if ((pid_high_cell_voltage != NOT_SAMPLED_YET) && (pid_low_cell_voltage != NOT_SAMPLED_YET)) {
      datalayer_battery->status.cell_max_voltage_mV = pid_high_cell_voltage;
      datalayer_battery->status.cell_min_voltage_mV = pid_low_cell_voltage;
    }

    if (NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY <= MAX_AMOUNT_CELLS) {
      datalayer_battery->info.number_of_cells =
          NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY;  //50/75kWh sends valid cellcount
    }
  }

  if (battery_InterlockOpen) {
    set_event(EVENT_HVIL_FAILURE, 0, battery_index);
  } else {
    clear_event(EVENT_HVIL_FAILURE, battery_index);
  }

  if (pid_12v < 11000) {
    set_event(EVENT_12V_LOW, 11, battery_index);
  } else {
    clear_event(EVENT_12V_LOW, battery_index);
  }

  if (pid_reason_open == 7) {  //Invalid status
    set_event(EVENT_CONTACTOR_OPEN, 0, battery_index);
  } else {
    clear_event(EVENT_CONTACTOR_OPEN, battery_index);
  }
}

// ============================================================================
// Human-readable scaling & enum decoders for Stellantis eCMPv1 BMS telemetry
// ============================================================================
uint16_t EcmpBattery::raw_cell_soh_to_pptt(uint16_t raw_soh) {
  // Stellantis eCMP 0xD860 / 0xD4B5 uses Q12.4 fixed-point (1/16 % per LSB, 1600 = 100.00%).
  // Convert to parts-per-ten-thousand (0.01% per unit, clamped to 10000 = 100.00% for inverters).
  uint32_t pptt = (static_cast<uint32_t>(raw_soh) * 25U + 2U) / 4U;
  if (pptt > 10000U) {
    pptt = 10000U;
  }
  return static_cast<uint16_t>(pptt);
}

String EcmpBattery::format_soh_percent(uint16_t raw_soh) {
  // Show unclamped true BMS percentage (e.g. 103.31% on fresh CATL packs)
  uint32_t pptt = (static_cast<uint32_t>(raw_soh) * 25U + 2U) / 4U;
  char buf[36];
  snprintf(buf, sizeof(buf), "%lu.%02lu%% (raw %u)",
           static_cast<unsigned long>(pptt / 100UL),
           static_cast<unsigned long>(pptt % 100UL),
           raw_soh);
  return String(buf);
}

String EcmpBattery::format_odometer_km(uint32_t raw_val) {
  uint32_t tenths_km = static_cast<uint32_t>((static_cast<uint64_t>(raw_val) * 10ULL + 512ULL) / 1024ULL);
  char buf[48];
  snprintf(buf, sizeof(buf), "%lu.%lu km (raw %lu)",
           static_cast<unsigned long>(tenths_km / 10UL),
           static_cast<unsigned long>(tenths_km % 10UL),
           static_cast<unsigned long>(raw_val));
  return String(buf);
}

String EcmpBattery::format_duration_from_tenths(uint32_t tenths_sec) {
  uint32_t total_sec = tenths_sec / 10UL;
  uint32_t days = total_sec / 86400UL;
  uint32_t hours = (total_sec % 86400UL) / 3600UL;
  uint32_t mins = (total_sec % 3600UL) / 60UL;
  uint32_t secs = total_sec % 60UL;
  char buf[64];
  snprintf(buf, sizeof(buf), "%lud %02luh %02lum %02lus (%lu ticks)",
           static_cast<unsigned long>(days),
           static_cast<unsigned long>(hours),
           static_cast<unsigned long>(mins),
           static_cast<unsigned long>(secs),
           static_cast<unsigned long>(tenths_sec));
  return String(buf);
}

String EcmpBattery::format_minutes_human(uint32_t total_minutes) {
  uint32_t hours = total_minutes / 60UL;
  uint32_t mins = total_minutes % 60UL;
  char buf[48];
  snprintf(buf, sizeof(buf), "%luh %02lum (%lu min)",
           static_cast<unsigned long>(hours),
           static_cast<unsigned long>(mins),
           static_cast<unsigned long>(total_minutes));
  return String(buf);
}

String EcmpBattery::format_bms_timestamp(const uint8_t ts[6]) {
  char buf[48];
  snprintf(buf, sizeof(buf), "%02X %02X %02X %02X %02X %02X",
           ts[0], ts[1], ts[2], ts[3], ts[4], ts[5]);
  return String(buf);
}

String EcmpBattery::format_uds_nrc(uint8_t nrc) {
  char buf[64];
  const char* desc = "Unknown NRC";
  switch (nrc) {
    case 0x00: desc = "None"; break;
    case 0x11: desc = "Service Not Supported"; break;
    case 0x12: desc = "Sub-Function Not Supported"; break;
    case 0x13: desc = "Incorrect Message Length"; break;
    case 0x22: desc = "Conditions Not Correct"; break;
    case 0x24: desc = "Request Sequence Error"; break;
    case 0x31: desc = "Request Out Of Range"; break;
    case 0x33: desc = "Security Access Denied"; break;
    case 0x72: desc = "General Programming Failure"; break;
    case 0x78: desc = "Response Pending"; break;
    case 0x7E: desc = "Sub-Function Not Supported In Active Session"; break;
    case 0x7F: desc = "Service Not Supported In Active Session"; break;
    default: break;
  }
  snprintf(buf, sizeof(buf), "%s (0x%02X)", desc, nrc);
  return String(buf);
}

const char* EcmpBattery::decode_relay_state(uint8_t val) {
  switch (val) {
    case 0: return "Open (0)";
    case 1: return "Closed (1)";
    case 2: return "Closed / State 2 (2)";
    case 3: return "Closed / Engaged (3)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_fuse_state(uint8_t val) {
  switch (val) {
    case 0: return "OK / Intact (0)";
    case 1: return "Blown / Open (1)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_service_plug_state(uint8_t val) {
  switch (val) {
    case 0: return "Seated / Connected (0)";
    case 1: return "Removed / Open (1)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_battery_state(uint8_t val) {
  switch (val) {
    case 0: return "Normal / Standby (0)";
    case 1: return "Precharging (1)";
    case 2: return "Ready / Contactors Closed (2)";
    case 3: return "AC Charging (3)";
    case 4: return "DC Fast Charging (4)";
    case 5: return "Fault / Emergency Open (5)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_bms_state(uint8_t val) {
  switch (val) {
    case 0: return "OK / Standby (0)";
    case 1: return "Init / Precharge (1)";
    case 2: return "State 2 (2)";
    case 3: return "Active / HV Running (3)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_contactor_open_reason(uint8_t val) {
  switch (val) {
    case 0: return "Normal / None (0)";
    case 7: return "Invalid Status (7)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_recharge_status(uint8_t val) {
  switch (val) {
    case 0: return "Not Charging (0)";
    case 1: return "Standby / Ready (1)";
    case 2: return "Charging (2)";
    case 3: return "Charge Complete (3)";
    case 4: return "Charging Fault (4)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_factory_mode(uint8_t val) {
  switch (val) {
    case 0: return "Customer / Normal Mode (0)";
    case 1: return "Factory Mode Active (1)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_dfe1_status(uint8_t val) {
  switch (val) {
    case 1: return "Manual Test Active (1)";
    case 2: return "Test Completed (2)";
    case 3: return "Test Inhibited (3)";
    case 4: return "Stopped / Idle (4)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_imd_hw_state(uint8_t val) {
  switch (val) {
    case 0: return "OFF / Disabled (0)";
    case 1: return "ON / Active (1)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

const char* EcmpBattery::decode_dfe2_status(uint8_t val) {
  switch (val) {
    case 1: return "Balancing Active (1)";
    case 2: return "Completed / Idle (2)";
    case 3: return "Requested / Inhibited (3)";
    case 4: return "Stopped / Aborted (4)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

String EcmpBattery::format_contactor_counter(uint32_t count, uint32_t max_cycles) {
  char buf[64];
  uint64_t pct_x100 =
      (max_cycles > 0) ? ((static_cast<uint64_t>(count) * 10000ULL + (max_cycles / 2ULL)) / max_cycles) : 0ULL;
  snprintf(buf, sizeof(buf), "%lu / %lu cycles (%lu.%02lu%%)",
           static_cast<unsigned long>(count),
           static_cast<unsigned long>(max_cycles),
           static_cast<unsigned long>(pct_x100 / 100ULL),
           static_cast<unsigned long>(pct_x100 % 100ULL));
  return String(buf);
}

String EcmpBattery::format_ascii_or_hex(const uint8_t* buf, uint16_t len) {
  if (!buf || len == 0) {
    return String("N/A");
  }
  uint16_t trimmed = len;
  while (trimmed > 0 && (buf[trimmed - 1] == 0x00 || buf[trimmed - 1] == 0xFF || buf[trimmed - 1] == ' ')) {
    trimmed--;
  }
  bool printable = (trimmed > 0);
  for (uint16_t i = 0; i < trimmed; i++) {
    uint8_t c = buf[i];
    if (c < 0x20 || c > 0x7E) {
      printable = false;
      break;
    }
  }
  if (printable) {
    char out[40];
    uint16_t n = trimmed < (sizeof(out) - 1) ? trimmed : static_cast<uint16_t>(sizeof(out) - 1);
    for (uint16_t i = 0; i < n; i++) {
      char c = static_cast<char>(buf[i]);
      out[i] = (c == '<' || c == '>' || c == '&' || c == '"' || c == '\'') ? '_' : c;
    }
    out[n] = '\0';
    return String(out);
  }
  char hex[96];
  size_t pos = 0;
  uint16_t show = len > 24 ? 24 : len;
  for (uint16_t i = 0; i < show && pos + 4 < sizeof(hex); i++) {
    int written = snprintf(hex + pos, sizeof(hex) - pos, i == 0 ? "%02X" : " %02X", buf[i]);
    if (written > 0) {
      pos += static_cast<size_t>(written);
    }
  }
  if (len > show && pos + 4 < sizeof(hex)) {
    snprintf(hex + pos, sizeof(hex) - pos, "...");
  }
  return String(hex);
}

const char* EcmpBattery::decode_diag_session(uint8_t val) {
  switch (val) {
    case 0x01: return "Default Session (0x01)";
    case 0x02: return "Programming Session (0x02)";
    case 0x03: return "Extended Diagnostic Session (0x03)";
    case 0x50: return "Supplier Session - CATL (0x50)";
    case 255: return "N/A";
    default: return "Unknown";
  }
}

template <typename T>
inline String& operator<<(String& str, const T& value) {
  str += value;
  return str;
}

// Flash-resident JS helpers for the eCMP Advanced Controls tab (/advanced?tab=advanced).
// Keeps button markup tiny and off the ESP32 heap.
static const char ecmp_advanced_script[] =
    "<script>"
    "function ecmpFb(m,err){var e=document.getElementById('ecmp_fb');if(e){e.textContent=m;e.style.color=err?'#ff8a80':'#69f0ae';}}"
    "function ecmpSend(b,c,p1,p2,m,d){"
    "if(m&&!window.confirm(m))return;"
    "ecmpFb('Sending command...',false);"
    "var u='/ecmpCommand?battery='+b+'&cmd='+encodeURIComponent(c);"
    "if(p1!==null&&p1!==undefined)u+='&p1='+encodeURIComponent(p1);"
    "if(p2!==null&&p2!==undefined)u+='&p2='+encodeURIComponent(p2);"
    "fetch(u,{method:'POST'}).then(function(r){return r.text().then(function(t){return{ok:r.ok,s:r.status,t:t};});})"
    ".then(function(res){if(!res.ok){ecmpFb('Error ('+res.s+'): '+res.t,true);}else{ecmpFb(res.t||'Command sent',false);setTimeout(function(){location.reload();},d||1800);}})"
    ".catch(function(e){ecmpFb('Request failed: '+e,true);});}"
    "function ecmpBalCell(b){"
    "var c=parseInt(document.getElementById('ecmp_bal_cell').value,10);"
    "var s=parseInt(document.getElementById('ecmp_bal_dur').value,10);"
    "if(!(c>=1&&c<=108)){ecmpFb('Cell number must be 1..108',true);return;}"
    "if(!(s>=10&&s<=600)){ecmpFb('Duration must be 10..600 seconds',true);return;}"
    "ecmpSend(b,'bal_cell',c,s,'Start '+s+'s manual balancing on Cell '+c+' via 0xDFE2? (Requires Standby Mode)',2500);}"
    "function ecmpStopCell(b){"
    "var c=parseInt(document.getElementById('ecmp_bal_cell').value,10);"
    "if(!(c>=1&&c<=108)){ecmpFb('Cell number must be 1..108',true);return;}"
    "ecmpSend(b,'bal_stop_cell',c,0,'Stop manual balancing on Cell '+c+' via 0xDFE2?',2000);}"
    "function ecmpSetOdo(b){"
    "var k=parseInt(document.getElementById('ecmp_odo_km').value,10);"
    "if(!(k>=0&&k<=16777215)){ecmpFb('Odometer must be 0..16777215 km',true);return;}"
    "ecmpSend(b,'set_odometer',k,0,'Set emulated CAN 0x552 odometer to '+k+' km?',1200);}"
    "function ecmpBenchClose(b,rid,lbl){"
    "var s=parseFloat(document.getElementById('ecmp_bench_sec').value);"
    "if(!(s>=1&&s<=60)){ecmpFb('Duration must be 1..60 seconds',true);return;}"
    "var t=Math.round(s*10);"
    "ecmpSend(b,'bench_close',rid,t,'BENCH TEST: Close contactor '+lbl+' for '+s+'s? (Factory Mode ON required)',2000);}"
    "</script>";

bool EcmpBattery::execute_web_command(const String& cmd, int p1, int p2, String& out_msg) {
  // Standby / Drive mode hold toggles do not require UDS and should not cancel an in-flight routine
  if (cmd == "standby") {
    UserRequestStandbyHold = true;
    last_routine_outcome = "Standby Mode Active (Contactors Open)";
    out_msg = "Standby mode requested (opening contactors)";
    return true;
  }
  if (cmd == "drive") {
    UserRequestStandbyHold = false;
    last_routine_outcome = "Drive Mode Resumed (Contactors Closing)";
    out_msg = "Drive mode requested (closing contactors)";
    return true;
  }
  if (cmd == "set_odometer") {
    if (p1 < 0 || p1 > 16777215) {
      out_msg = "Odometer must be 0..16777215 km";
      return false;
    }
    set_odometer_km(static_cast<uint32_t>(p1));
    out_msg = "Emulated CAN 0x552 odometer set to " + String(p1) + " km";
    return true;
  }
  if (cmd == "read_dtc") {
    read_DTC();
    out_msg = "DTC scan queued";
    return true;
  }
  if (cmd == "clear_dtc") {
    reset_DTC();
    out_msg = "DTC erase queued";
    return true;
  }

  // Isolation Monitoring (0xDFE1)
  if (cmd == "iso_disable") {
    last_routine_id = 0xDFE1;
    last_routine_outcome = "Disable Isolation Requested...";
#ifdef AUTO_DISABLE_ISOLATION_ECMP
    auto_isolation_aborted_permanent_nrc = false;
    auto_isolation_retry_count = 0;
    auto_isolation_retry_cooldown = 0;
#endif
    disable_isolation_monitoring();
    out_msg = "Disable Isolation (0xDFE1 Start+Stop) queued";
    return true;
  }
  if (cmd == "iso_enable") {
    last_routine_id = 0xDFE1;
    last_routine_outcome = "Re-Enable Isolation Requested...";
    enable_isolation_monitoring();
    out_msg = "Re-Enable Isolation (0x10 0x01) queued";
    return true;
  }

  // Manual Cell Balancing (0xDFE2)
  if (cmd == "bal_highest") {
    int dur = (p1 == 0) ? 600 : p1;
    if (dur < 10 || dur > 600) {
      out_msg = "Duration must be 10..600 seconds";
      return false;
    }
    last_routine_id = 0xDFE2;
    last_routine_outcome = (dur <= 60) ? "Manual Balance Highest Cell (60s)..." : "Manual Balance Highest Cell...";
    start_manual_balancing_highest_cell(static_cast<uint16_t>(dur));
    out_msg = "Manual balancing highest cell for " + String(dur) + "s queued";
    return true;
  }
  if (cmd == "bal_cell") {
    if (p1 < 1 || p1 > 108) {
      out_msg = "Cell number must be 1..108";
      return false;
    }
    int dur = (p2 == 0) ? 600 : p2;
    if (dur < 10 || dur > 600) {
      out_msg = "Duration must be 10..600 seconds";
      return false;
    }
    last_routine_id = 0xDFE2;
    last_routine_outcome = "Manual Cell Balancing Requested...";
    start_manual_balancing_cell(static_cast<uint8_t>(p1 - 1), static_cast<uint16_t>(dur));
    out_msg = "Manual balancing Cell " + String(p1) + " for " + String(dur) + "s queued";
    return true;
  }
  if (cmd == "bal_stop_cell") {
    if (p1 < 1 || p1 > 108) {
      out_msg = "Cell number must be 1..108";
      return false;
    }
    uint8_t idx = static_cast<uint8_t>(p1 - 1);
    last_routine_id = 0xDFE2;
    last_routine_outcome = "Stop Cell Balancing Requested...";
    stop_manual_balancing_cell(static_cast<uint8_t>(idx / 6U), static_cast<uint8_t>(idx % 6U));
    out_msg = "Stop balancing Cell " + String(p1) + " queued";
    return true;
  }
  if (cmd == "bal_stop_all") {
    last_routine_id = 0xDFE2;
    last_routine_outcome = "Stop All Cell Balancing Requested...";
    stop_manual_balancing_all();
    out_msg = "Stop all cell balancing (0xDFE2) queued";
    return true;
  }
  if (cmd == "bal_status") {
    last_routine_id = 0xDFE2;
    last_routine_outcome = "Querying Balance Status (0xDFE2)...";
    query_manual_balancing_status();
    out_msg = "Balance status query (0xDFE2) queued";
    return true;
  }

  // Factory Mode (0xD900)
  if (cmd == "factory_on") {
    last_routine_id = 0xD900;
    last_routine_outcome = "Enable Factory Mode Requested...";
    set_factory_mode(true);
    out_msg = "Factory Mode ON (0xD900) queued";
    return true;
  }
  if (cmd == "factory_off") {
    last_routine_id = 0xD900;
    last_routine_outcome = "Disable Factory Mode Requested...";
    set_factory_mode(false);
    out_msg = "Factory Mode OFF (0xD900) queued";
    return true;
  }

  // Fault & Lockout Resets (UDS 0x31)
  if (cmd == "reset_contactor") {
    reset_contactor();
    out_msg = "Contactor lockout reset (0xDD35) queued";
    return true;
  }
  if (cmd == "reset_crash") {
    reset_crash();
    out_msg = "Collision lockout reset (0xDF60) queued";
    return true;
  }
  if (cmd == "reset_isolation") {
    clear_isolation();
    out_msg = "Isolation fault reset (0xDF46) queued";
    return true;
  }

  // Contactor Cycle Counter Resets (UDS 0x2E -> 0)
  if (cmd == "cnt_reset_all") {
    last_routine_id = PID_CONTACTOR_CLOSING_COUNTER;
    last_routine_outcome = "Resetting All 10 Contactor Counters...";
    reset_all_contactor_counters();
    out_msg = "Reset all 10 contactor counters queued";
    return true;
  }
  if (cmd == "cnt_main_a") {
    last_routine_id = PID_CONTACTOR_CLOSING_COUNTER;
    last_routine_outcome = "Resetting Main Contactor A Counters...";
    reset_contactor_pair(PID_CONTACTOR_CLOSING_COUNTER, PID_LIFETIME_COUNTER_D418);
    out_msg = "Zero Main Contactor A counters queued";
    return true;
  }
  if (cmd == "cnt_main_b") {
    last_routine_id = PID_LIFETIME_COUNTER_D417;
    last_routine_outcome = "Resetting Main Contactor B Counters...";
    reset_contactor_pair(PID_LIFETIME_COUNTER_D417, PID_CONTACTOR_MAIN_B_COUNTER_2);
    out_msg = "Zero Main Contactor B counters queued";
    return true;
  }
  if (cmd == "cnt_fc_a") {
    last_routine_id = PID_CONTACTOR_FC_A_COUNTER_1;
    last_routine_outcome = "Resetting Fast-Charge A Counters...";
    reset_contactor_pair(PID_CONTACTOR_FC_A_COUNTER_1, PID_CONTACTOR_FC_A_COUNTER_2);
    out_msg = "Zero Fast-Charge A counters queued";
    return true;
  }
  if (cmd == "cnt_fc_b") {
    last_routine_id = PID_CONTACTOR_FC_B_COUNTER_1;
    last_routine_outcome = "Resetting Fast-Charge B Counters...";
    reset_contactor_pair(PID_CONTACTOR_FC_B_COUNTER_1, PID_CONTACTOR_FC_B_COUNTER_2);
    out_msg = "Zero Fast-Charge B counters queued";
    return true;
  }
  if (cmd == "cnt_precharge") {
    last_routine_id = PID_CONTACTOR_PRECHARGE_COUNTER_1;
    last_routine_outcome = "Resetting Precharge Relay Counters...";
    reset_contactor_pair(PID_CONTACTOR_PRECHARGE_COUNTER_1, PID_CONTACTOR_PRECHARGE_COUNTER_2);
    out_msg = "Zero Precharge Relay counters queued";
    return true;
  }

  // Bench Contactor Actuation (0xDFE4..0xDFE8, Factory Mode required)
  if (cmd == "bench_close" || cmd == "bench_open") {
    if (p1 < 0xDFE4 || p1 > 0xDFE8) {
      out_msg = "Invalid bench contactor routine ID (expected 0xDFE4..0xDFE8)";
      return false;
    }
    uint16_t rid = static_cast<uint16_t>(p1);
    bool is_close = (cmd == "bench_close");
    int tenths = is_close ? ((p2 == 0) ? 50 : p2) : 0;
    if (is_close && (tenths < 10 || tenths > 600)) {
      out_msg = "Bench duration must be 10..600 tenths (1.0..60.0s)";
      return false;
    }
    last_routine_id = rid;
    last_routine_outcome = is_close ? "Bench Contactor Close Requested..." : "Bench Contactor Open Requested...";
    actuate_contactor_test(rid, is_close, static_cast<uint16_t>(tenths));
    char buf[64];
    snprintf(buf, sizeof(buf), "Contactor test 0x%04X %s queued", rid, is_close ? "Close" : "Open");
    out_msg = buf;
    return true;
  }

  // Experimental Runtime Firmware Routines (strict allowlist; bootloader 0xFF00/0xFF04 excluded)
  if (cmd == "routine") {
    const uint8_t arg_enable[1] = {0x01};
    switch (p1) {
      case 0x0400:
      case 0xDD0B:
      case 0xDFE3:
      case 0xDFFC:
        last_routine_id = static_cast<uint16_t>(p1);
        last_routine_outcome = "Firmware Routine Requested...";
        run_diagnostic_routine(static_cast<uint16_t>(p1), 0x01, nullptr, 0, true);
        break;
      case 0xDD39:
        last_routine_id = 0xDD39;
        last_routine_outcome = "Routine 0xDD39 Requested...";
        run_diagnostic_routine(0xDD39, 0x01, nullptr, 0, false);
        break;
      case 0xDD36:
      case 0xDD37:
        last_routine_id = static_cast<uint16_t>(p1);
        last_routine_outcome = "Factory Mode Routine Requested...";
        run_diagnostic_routine(static_cast<uint16_t>(p1), 0x01, arg_enable, 1, true);
        break;
      case 0xDD38:
      case 0xDFE9:
      case 0xDFEA:
        last_routine_id = static_cast<uint16_t>(p1);
        last_routine_outcome = "Firmware Routine Requested...";
        run_diagnostic_routine(static_cast<uint16_t>(p1), 0x01, arg_enable, 1, false);
        break;
      default:
        out_msg = "Unsupported or unsafe routine ID";
        return false;
    }
    char buf[48];
    snprintf(buf, sizeof(buf), "Routine 0x%04X queued", static_cast<unsigned>(p1));
    out_msg = buf;
    return true;
  }

  out_msg = "Unknown eCMP command";
  return false;
}

String EcmpBattery::get_uds_advanced_html() {
  CheckedHtml h;
  h.reserve(11500);

  const unsigned batt_num = static_cast<unsigned>(battery_index);
  const String bStr = String(batt_num);

  auto add_kv = [&](const char* key, const String& val, const char* color = nullptr) {
    h += "<div class='ecmp-kv'><span class='ecmp-k'>";
    h += key;
    h += "</span><span class='ecmp-v'";
    if (color) {
      h += " style='color:";
      h += color;
      h += "'";
    }
    h += ">";
    h += val;
    h += "</span></div>";
  };

  auto add_btn = [&](const char* cls, const char* cmd, const char* p1, const char* p2, const char* label,
                     const char* confirm_msg, const char* delay_ms) {
    h += "<button";
    if (cls && cls[0]) {
      h += " class='";
      h += cls;
      h += "'";
    }
    h += " onclick=\"ecmpSend(";
    h += bStr;
    h += ",'";
    h += cmd;
    h += "',";
    h += p1;
    h += ",";
    h += p2;
    h += ",";
    if (confirm_msg) {
      h += "'";
      h += confirm_msg;
      h += "'";
    } else {
      h += "null";
    }
    h += ",";
    h += delay_ms;
    h += ")\">";
    h += label;
    h += "</button>";
  };

  // Compute live highest cell & delta
  uint8_t default_cell = 1;
  uint16_t max_mv = 0;
  uint8_t ncells = datalayer_battery->info.number_of_cells;
  if (ncells == 0 || ncells > 108) {
    ncells = 108;
  }
  for (uint8_t i = 0; i < ncells; i++) {
    if (datalayer_battery->status.cell_voltages_mV[i] > max_mv) {
      max_mv = datalayer_battery->status.cell_voltages_mV[i];
      default_cell = static_cast<uint8_t>(i + 1U);
    }
  }
  if (max_mv == 0 && pid_highest_cell_voltage_num >= 1 && pid_highest_cell_voltage_num <= 108) {
    default_cell = pid_highest_cell_voltage_num;
  }
  uint16_t cell_delta_mv =
      (datalayer_battery->status.cell_max_voltage_mV >= datalayer_battery->status.cell_min_voltage_mV)
          ? (datalayer_battery->status.cell_max_voltage_mV - datalayer_battery->status.cell_min_voltage_mV)
          : 0;

  h += "<div id='ecmp_fb' class='ecmp-fb'></div>";

  // 1. Live Control Status Summary Card
  h += "<div class='ecmp-card'><h3>Live Control Status (Battery ";
  h += bStr;
  h += ")</h3><div class='ecmp-grid'>";

  const char* conn_str = "Invalid";
  if (battery_MainConnectorState == 0) {
    conn_str = "Contactors Open";
  } else if (battery_MainConnectorState == 0x01) {
    conn_str = "Precharged / Closed";
  }
  add_kv("Main Connector", String(conn_str), battery_MainConnectorState == 0x01 ? "#69f0ae" : "#ffd54f");

  if (!MysteryVan) {
    const char* mode_req = "Drive / Normal";
    const char* mode_col = "#69f0ae";
    if (datalayer.system.status.system_status == FAULT) {
      mode_req = "Open (System FAULT)";
      mode_col = "#ff8a80";
    } else if (UserRequestStandbyHold) {
      mode_req = "Standby (Manual Hold)";
      mode_col = "#ffd54f";
    } else if (is_auto_isolation_boot_hold_active()) {
      mode_req = "Standby (Auto-IMD Hold)";
      mode_col = "#ffd54f";
    }
    add_kv("Mode Request", String(mode_req), mode_col);

    const char* bms_mode = "Unknown";
    switch (battery_OperatingMode) {
      case 0x00: bms_mode = "Normal / Ready (0x00)"; break;
      case 0x20: bms_mode = "Standby / Complete (0x20)"; break;
      case 0x40: bms_mode = "Fault / Inhibited (0x40)"; break;
      case 0xA0: bms_mode = "Charging Active (0xA0)"; break;
      default: break;
    }
    add_kv("BMS Mode (0x358)", String(bms_mode));
    const char* imd_hw_col = nullptr;
    if (pid_insulation_monitor_state == 0) {
      imd_hw_col = "#69f0ae";
    } else if (pid_insulation_monitor_state == 1) {
      imd_hw_col = "#ff8a80";
    }
    add_kv("Live IMD HW (0xD478)", String(decode_imd_hw_state(pid_insulation_monitor_state)), imd_hw_col);
    const char* ka_str = "Off";
    const char* ka_col = nullptr;
    if (imd_override_active) {
      ka_str = "Active (2s 0x7FF)";
      ka_col = "#69f0ae";
    } else if (imd_session_lost) {
      ka_str = "Session Lost! (IMD Active)";
      ka_col = "#ff8a80";
    }
    add_kv("IMD Keep-Alive", String(ka_str), ka_col);
    add_kv("Diag Session (0xF186)", String(decode_diag_session(pid_active_diag_session)));
#ifdef AUTO_DISABLE_ISOLATION_ECMP
    const char* auto_iso = "Armed (Waiting CAN)";
    const char* auto_col = nullptr;
    if (auto_isolation_disabled_done && imd_override_active) {
      auto_iso = "Disabled (Locked + 0x7FF)";
      auto_col = "#69f0ae";
    } else if (imd_session_lost) {
      auto_iso = (battery_MainConnectorState == 0) ? "Re-Arming in Standby..." : "Session Lost (Needs Standby)";
      auto_col = "#ff8a80";
    } else if (auto_isolation_aborted_permanent_nrc) {
      auto_iso = (last_uds_nrc == 0) ? "Paused (Manual Re-Enable)" : "Stopped (BMS NRC)";
    } else if (bms_can_rx_seen && datalayer_battery->status.CAN_battery_still_alive > 0) {
      if (is_auto_isolation_boot_hold_active()) {
        auto_iso = "Boot Standby Hold...";
      } else if (auto_isolation_retry_count >= AUTO_ISOLATION_MAX_RETRIES) {
        auto_iso = "Paused (Retry Limit)";
      } else {
        auto_iso = "Pending / Retrying...";
      }
    }
    add_kv("Auto-Disable IMD", String(auto_iso), auto_col);
#endif
    add_kv("Manual Balance (0xDFE2)", String(decode_dfe2_status(last_dfe2_result_status)));
  }

  add_kv("Factory Mode (0xD900)", String(decode_factory_mode(pid_factory_mode_control)));

  {
    char cellBuf[48];
    if (max_mv > 0) {
      snprintf(cellBuf, sizeof(cellBuf), "Cell %u (%u mV, &Delta; %u mV)", static_cast<unsigned>(default_cell),
               static_cast<unsigned>(max_mv), static_cast<unsigned>(cell_delta_mv));
    } else {
      snprintf(cellBuf, sizeof(cellBuf), "Cell %u (&Delta; %u mV)", static_cast<unsigned>(default_cell),
               static_cast<unsigned>(cell_delta_mv));
    }
    add_kv("Highest Cell", String(cellBuf));
  }

  if (last_dfe2_target_cell == 0xFE) {
    add_kv("Last Balance Target", String("Stop All 108 Cells"));
  } else if (last_dfe2_target_cell < 108) {
    char balBuf[48];
    snprintf(balBuf, sizeof(balBuf), "Cell %u (M%u C%u, %us)",
             static_cast<unsigned>(last_dfe2_target_cell + 1U),
             static_cast<unsigned>((last_dfe2_target_cell / 6U) + 1U),
             static_cast<unsigned>((last_dfe2_target_cell % 6U) + 1U), static_cast<unsigned>(last_dfe2_duration_s));
    add_kv("Last Balance Target", String(balBuf));
  }

  if (pid_cellbalance_status_len > 0) {
    uint16_t active_bits = 0;
    for (uint8_t i = 0; i < pid_cellbalance_status_len; i++) {
      uint8_t b = pid_cellbalance_status[i];
      for (uint8_t bit = 0; bit < 8; bit++) {
        if (b & (1U << bit)) {
          active_bits++;
        }
      }
    }
    add_kv("Balance Flags (0xD46F)", String(active_bits) + " bit(s) set");
  }

  {
    char routineBuf[96];
    if (last_routine_id != 0) {
      snprintf(routineBuf, sizeof(routineBuf), "0x%04X: %s (0x%02X)", last_routine_id, last_routine_outcome,
               last_routine_status_byte);
      add_kv("Last Routine", String(routineBuf));
    } else {
      add_kv("Last Routine", String(last_routine_outcome));
    }
  }

  if (last_uds_nrc != 0) {
    char nrcBuf[96];
    snprintf(nrcBuf, sizeof(nrcBuf), "0x%02X -> %s", last_uds_nrc_service, format_uds_nrc(last_uds_nrc).c_str());
    add_kv("Last UDS NRC", String(nrcBuf), "#ff8a80");
  }
  h += "</div></div>";

  // 2. Contactor & Isolation Control Card
  h += "<div class='ecmp-card'><h3>Contactor &amp; Isolation Monitoring (0xDFE1)</h3>";
  h += "<div class='ecmp-row'>";
  add_btn(UserRequestStandbyHold ? "ecmp-ok" : "ecmp-warn", "standby", "0", "0", "Standby Mode (Open Contactors)",
          "Switch to Standby Mode (Open Contactors)?", "1200");
  add_btn(!UserRequestStandbyHold ? "ecmp-ok" : "", "drive", "0", "0", "Drive Mode (Close Contactors)",
          "Resume Drive Mode (Close Contactors)?", "1200");
  add_btn("", "iso_disable", "0", "0", "Disable Isolation (0xDFE1)",
          "Disable BMS Isolation Monitoring (0xDFE1 Start+Stop + 0x7FF Keep-Alive)?", "2500");
  add_btn("", "iso_enable", "0", "0", "Re-Enable Isolation (0x10 0x01)",
          "Re-Enable BMS Isolation Monitoring (Return to Default Session 0x10 0x01)?", "2000");
  h += "</div>";
  h += "<p class='ecmp-note'>Note: Disabling IMD requires Standby Mode (contactors open). The emulator runs "
       "0xDFE1 Start&rarr;Stop to lock IMD hardware OFF (0xD478=0) and sends 2s functional TesterPresent (0x7FF) "
       "so it stays OFF in Drive Mode. Running other diagnostic buttons resets the Extended Session and re-enables IMD.</p></div>";

  // 3. Manual Cell Balancing Card (0xDFE2)
  h += "<div class='ecmp-card'><h3>Manual Cell Balancing (0xDFE2)</h3>";
  h += "<div class='ecmp-row'>";
  add_btn("ecmp-ok", "bal_highest", "60", "0", "Balance Highest Cell (60s)",
          "Start 60s manual cell balancing on highest cell via 0xDFE2? (Requires Standby Mode)", "2500");
  add_btn("ecmp-ok", "bal_highest", "600", "0", "Balance Highest Cell (10m)",
          "Start 600s (10 min) manual cell balancing on highest cell via 0xDFE2? (Requires Standby Mode)", "2500");
  add_btn("ecmp-warn", "bal_stop_all", "0", "0", "Stop All Balancing",
          "Stop ALL manual and automatic cell balancing via 0xDFE2?", "2500");
  add_btn("", "bal_status", "0", "0", "Check Balance Status",
          "Query 0xDFE2 manual balancing status (0x31 0x03)?", "1800");
  h += "</div>";
  h += "<div class='ecmp-row' style='margin-top:10px'>";
  h += "<label for='ecmp_bal_cell'>Cell #:</label>";
  h += "<input id='ecmp_bal_cell' class='ecmp-in' type='number' min='1' max='108' value='";
  h += String(default_cell);
  h += "'>";
  h += "<label for='ecmp_bal_dur'>Seconds:</label>";
  h += "<input id='ecmp_bal_dur' class='ecmp-in' type='number' min='10' max='600' value='600'>";
  h += "<button class='ecmp-ok' onclick='ecmpBalCell(";
  h += bStr;
  h += ")'>Balance Cell #</button>";
  h += "<button onclick='ecmpStopCell(";
  h += bStr;
  h += ")'>Stop Cell #</button>";
  h += "</div>";
  h += "<p class='ecmp-note'>Requires Standby Mode (contactors open, speed 0 km/h). Duration range: 10-600s (10 min max).</p></div>";

  // 4. Fault, Lockout & DTC Controls
  h += "<div class='ecmp-card'><h3>Fault, Lockout &amp; DTC Controls</h3><div class='ecmp-row'>";
  add_btn("ecmp-warn", "reset_contactor", "0", "0", "Reset Contactor Lockout (0xDD35)",
          "Reset contactor lockout latch (0xDD35)?", "2500");
  add_btn("ecmp-warn", "reset_crash", "0", "0", "Reset Collision (0xDF60)",
          "Reset collision lockout (0xDF60)?", "2500");
  add_btn("ecmp-warn", "reset_isolation", "0", "0", "Reset Isolation Fault (0xDF46)",
          "Reset isolation fault (0xDF46)?", "2500");
  add_btn("", "read_dtc", "0", "0", "Read DTCs", nullptr, "2500");
  add_btn("ecmp-danger", "clear_dtc", "0", "0", "Erase DTCs", "Erase all stored DTCs?", "2500");
  h += "</div></div>";

  // 5. Factory Mode & Maintenance
  h += "<div class='ecmp-card'><h3>Factory Mode (0xD900) &amp; Emulated Odometer</h3>";
  h += "<div class='ecmp-row'>";
  add_btn("ecmp-warn", "factory_on", "0", "0", "Factory Mode ON (0xD900)",
          "Enable Factory Mode (0x2E 0xD900 = 0x01)?", "2000");
  add_btn("", "factory_off", "0", "0", "Factory Mode OFF (0xD900)",
          "Disable Factory Mode (0x2E 0xD900 = 0x00)?", "2000");
  h += "</div>";
  h += "<div class='ecmp-row' style='margin-top:10px'>";
  h += "<label for='ecmp_odo_km'>CAN 0x552 km:</label>";
  h += "<input id='ecmp_odo_km' class='ecmp-in' style='width:115px' type='number' min='0' max='16777215' value='";
  h += String(odometer_km_552);
  h += "'>";
  h += "<button onclick='ecmpSetOdo(";
  h += bStr;
  h += ")'>Set Odometer</button>";
  h += "</div></div>";

  // 6. Contactor Cycle Counter Resets (UDS 0x2E -> 0)
  h += "<div class='ecmp-card'><h3>Contactor Cycle Counter Resets (UDS 0x2E &rarr; 0)</h3><div class='ecmp-row'>";
  add_btn("ecmp-danger", "cnt_reset_all", "0", "0", "Reset ALL 10 Counters",
          "Reset ALL 10 contactor cycle counters (0xD416-0xD419, 0xD41E-0xD423) to 0?", "3500");
  add_btn("", "cnt_main_a", "0", "0", "Zero Main A", "Zero Main Contactor A counters (0xD416 &amp; 0xD418)?", "2000");
  add_btn("", "cnt_main_b", "0", "0", "Zero Main B", "Zero Main Contactor B counters (0xD417 &amp; 0xD419)?", "2000");
  add_btn("", "cnt_fc_a", "0", "0", "Zero FC A", "Zero Fast-Charge A counters (0xD422 &amp; 0xD423)?", "2000");
  add_btn("", "cnt_fc_b", "0", "0", "Zero FC B", "Zero Fast-Charge B counters (0xD420 &amp; 0xD421)?", "2000");
  add_btn("", "cnt_precharge", "0", "0", "Zero Precharge", "Zero Precharge Relay counters (0xD41E &amp; 0xD41F)?", "2000");
  h += "</div></div>";

  // 7. Bench Contactor Actuation (Collapsible)
  h += "<div class='ecmp-card'><details><summary>Bench Contactor Actuation (0xDFE4-0xDFE8, Factory Mode Required)</summary>";
  h += "<div class='ecmp-row' style='margin-top:8px'>";
  h += "<label for='ecmp_bench_sec'>Close Duration (s):</label>";
  h += "<input id='ecmp_bench_sec' class='ecmp-in' type='number' min='1' max='60' step='0.5' value='5'>";
  h += "</div><div class='ecmp-row'>";
  static const struct {
    const char* hex_id;
    const char* dec_id;
  } bench_rids[5] = {{"0xDFE4", "57316"}, {"0xDFE5", "57317"}, {"0xDFE6", "57318"}, {"0xDFE7", "57319"}, {"0xDFE8", "57320"}};
  for (int i = 0; i < 5; i++) {
    h += "<button class='ecmp-warn' onclick=\"ecmpBenchClose(";
    h += bStr;
    h += ",";
    h += bench_rids[i].dec_id;
    h += ",'";
    h += bench_rids[i].hex_id;
    h += "')\">Close ";
    h += bench_rids[i].hex_id;
    h += "</button>";
    String openMsg = String("BENCH TEST: Open contactor ") + bench_rids[i].hex_id + "?";
    String openLbl = String("Open ") + bench_rids[i].hex_id;
    add_btn("", "bench_open", bench_rids[i].dec_id, "0", openLbl.c_str(), openMsg.c_str(), "1800");
  }
  h += "</div></details></div>";

  // 8. Experimental Firmware Routines (Collapsible)
  h += "<div class='ecmp-card'><details><summary>Experimental Firmware Routines (UDS 0x31)</summary><div class='ecmp-row' style='margin-top:8px'>";
  add_btn("", "routine", "1024", "0", "0x0400", "Run firmware routine 0x0400?", "2000");
  add_btn("", "routine", "56587", "0", "0xDD0B", "Run firmware routine 0xDD0B?", "2000");
  add_btn("", "routine", "57315", "0", "0xDFE3", "Run firmware routine 0xDFE3?", "2000");
  add_btn("", "routine", "56633", "0", "0xDD39", "Run firmware routine 0xDD39?", "2000");
  add_btn("", "routine", "57340", "0", "0xDFFC", "Run firmware routine 0xDFFC?", "2000");
  add_btn("", "routine", "56630", "0", "0xDD36 (FM)", "Run Factory Mode routine 0xDD36 (arg=1)?", "2000");
  add_btn("", "routine", "56631", "0", "0xDD37 (FM)", "Run Factory Mode routine 0xDD37 (arg=1)?", "2000");
  add_btn("", "routine", "56632", "0", "0xDD38", "Run routine 0xDD38 (arg=1)?", "2000");
  add_btn("", "routine", "57321", "0", "0xDFE9", "Run routine 0xDFE9 (arg=1)?", "2000");
  add_btn("", "routine", "57322", "0", "0xDFEA", "Run routine 0xDFEA (arg=1)?", "2000");
  h += "</div></details></div>";

  h += ecmp_advanced_script;
  return h.take();
}

String EcmpBattery::get_uds_info_html() {
  String content;
  content.reserve(9000);

#define H4_COND(label, val, na_val, unit) \
  content << "<h4>" << label << ": " << (val == na_val ? "N/A" : String(val)) << (val == na_val ? "" : unit) << "</h4>"

#define H4_STR(label, val) content << "<h4>" << label << ": " << (val) << "</h4>"

#define H4_BOOL(label, flag) content << "<h4>" << label << ": " << ((flag) ? "Yes" : "No") << "</h4>"

#define H4_ENUM(label, val, decoder) \
  content << "<h4>" << label << ": " << decoder(val) \
          << ((val) != 255 && String(decoder(val)) == "Unknown" ? String(" (") + String(val) + ")" : String("")) << "</h4>"

  // clang-format off
  // Main Connector State
  content << "<h4>Main Connector State: ";
  switch (battery_MainConnectorState) {
    case 0:    content << "Contactors open"; break;
    case 0x01: content << "Precharged / Ready"; break;
    default:   content << "Invalid (" << String(battery_MainConnectorState) << ")";
  }
  content << "</h4>";

  // BMS Fault Level & Operating Mode (0x31B & 0x358)
  if (!MysteryVan) {
    char hexBuf[32];
    snprintf(hexBuf, sizeof(hexBuf), " [0x%02X 0x%02X]", battery_FaultFlags_B0, battery_FaultFlags_B1);
    content << "<h4>BMS Fault Level (0x31B): ";
    switch (battery_FaultLevel) {
      case 0: content << "Level 0: No fault (OK)"; break;
      case 1: content << "Level 1: Warning / Minor fault"; break;
      case 7: content << "Level 7: Critical fault / Contactor lockout"; break;
      default: content << "Level " << String(battery_FaultLevel); break;
    }
    content << hexBuf << "</h4>";

    H4_BOOL("BMS Fault / Lockout Active (0x31B)", battery_FaultActiveFlag);
    H4_BOOL("BMS Insulation Fault Flag (0x31B)", battery_InsulationFaultFlag);

    content << "<h4>BMS Operating Mode (0x358): ";
    switch (battery_OperatingMode) {
      case 0x00: content << "Normal / Ready (0x00)"; break;
      case 0x20: content << "Charge Complete / Standby"; break;
      case 0x40: content << "Fault / Contactors Inhibited"; break;
      case 0xA0: content << "Charging Active"; break;
      default:
        snprintf(hexBuf, sizeof(hexBuf), "Unknown (0x%02X)", battery_OperatingMode);
        content << hexBuf;
        break;
    }
    content << "</h4>";
  }

  // Interlock
  content << "<h4>Interlock: " << (battery_InterlockOpen ? "BROKEN!" : "Seated OK") << "</h4>";

  // Diagnostic Routine Execution Status (0x31 / 0x2E)
  {
    char routineBuf[96];
    if (last_routine_id != 0) {
      snprintf(routineBuf, sizeof(routineBuf), "0x%04X - %s (status 0x%02X)",
               last_routine_id, last_routine_outcome, last_routine_status_byte);
      H4_STR("Last Diagnostic Routine", String(routineBuf));
    } else {
      H4_STR("Last Diagnostic Routine", String(last_routine_outcome));
    }
    if (last_uds_nrc != 0) {
      char nrcBuf[96];
      snprintf(nrcBuf, sizeof(nrcBuf), "Service 0x%02X -> %s",
               last_uds_nrc_service, format_uds_nrc(last_uds_nrc).c_str());
      H4_STR("Last UDS Negative Response", String(nrcBuf));
    }
  }

  // Operating mode request & 0xDFE1 IMD status
  if (!MysteryVan) {
    const char* mode_req = "Drive / Normal (Contactors Closed)";
    if (datalayer.system.status.system_status == FAULT) {
      mode_req = "Open Contactors (System FAULT)";
    } else if (UserRequestStandbyHold) {
      mode_req = "Standby / Open Contactors (Manual Hold)";
    } else if (is_auto_isolation_boot_hold_active()) {
      mode_req = "Standby / Open Contactors (Auto-IMD Boot Hold)";
    }
    H4_STR("Operating Mode Request", mode_req);
    H4_ENUM("Live IMD Hardware (0xD478)", pid_insulation_monitor_state, decode_imd_hw_state);
    H4_STR("IMD Override Keep-Alive (0x7FF)",
           imd_override_active ? "Active (2.0s 0x7FF)"
                               : (imd_session_lost ? "SESSION LOST! (Switch to Standby)" : "Off"));
    H4_ENUM("Isolation Routine State (0xDFE1)", last_dfe1_result_status, decode_dfe1_status);
    H4_ENUM("Manual Cell Balancing State (0xDFE2)", last_dfe2_result_status, decode_dfe2_status);
    if (last_dfe2_target_cell == 0xFE) {
      H4_STR("Last Manual Balance Target (0xDFE2)", "Stop All 108 Cells");
    } else if (last_dfe2_target_cell < 108) {
      char balBuf[64];
      snprintf(balBuf, sizeof(balBuf), "Cell %u (Mod %u, Cell %u) - %us",
               static_cast<unsigned>(last_dfe2_target_cell + 1U),
               static_cast<unsigned>((last_dfe2_target_cell / 6U) + 1U),
               static_cast<unsigned>((last_dfe2_target_cell % 6U) + 1U),
               static_cast<unsigned>(last_dfe2_duration_s));
      H4_STR("Last Manual Balance Target (0xDFE2)", String(balBuf));
    }
  }

#ifdef AUTO_DISABLE_ISOLATION_ECMP
  if (!MysteryVan) {
    const char* auto_iso_status = "Armed (Waiting for BMS CAN)";
    if (auto_isolation_disabled_done && imd_override_active) {
      auto_iso_status = "Disabled (Locked OFF + 0x7FF Keep-Alive)";
    } else if (imd_session_lost) {
      auto_iso_status = (battery_MainConnectorState == 0) ? "Session Lost - Re-Arming in Standby..."
                                                          : "Session Lost - Switch to Standby to Re-Disable";
    } else if (auto_isolation_aborted_permanent_nrc) {
      auto_iso_status = (last_uds_nrc == 0) ? "Paused (Manually Re-Enabled)" : "Stopped (BMS NRC - see above)";
    } else if (bms_can_rx_seen && datalayer_battery->status.CAN_battery_still_alive > 0) {
      if (is_auto_isolation_boot_hold_active()) {
        auto_iso_status = "Boot Standby Hold (Disabling IMD...)";
      } else if (auto_isolation_retry_count >= AUTO_ISOLATION_MAX_RETRIES) {
        auto_iso_status = "Paused (Retry Limit)";
      } else {
        auto_iso_status = "Pending / Retrying...";
      }
    }
    H4_STR("Auto-Disable Isolation (0xDFE1)", auto_iso_status);
  }
#endif

  // Diagnostic & balancing controls live in the dedicated "Advanced Controls" tab (/advanced?tab=advanced).


  // Pack & Cell SOH (0xD860 & 0xD4B5, Q12.4 = 1/16 % per bit)
  if (!MysteryVan) {
    if (pid_energy_capacity != NOT_SAMPLED_YET) {
      H4_STR("Pack SOH (0xD860)", format_soh_percent(static_cast<uint16_t>(pid_energy_capacity & 0xFFFF)));
    } else {
      H4_STR("Pack SOH (0xD860)", "N/A (waiting for poll)");
    }
  }
  if (cell_soh_valid) {
    uint32_t avg_pptt = (static_cast<uint32_t>(avg_cell_soh) * 25U + 2U) / 4U;
    uint32_t min_pptt = (static_cast<uint32_t>(min_cell_soh) * 25U + 2U) / 4U;
    uint32_t max_pptt = (static_cast<uint32_t>(max_cell_soh) * 25U + 2U) / 4U;
    uint32_t spread_pptt = max_pptt >= min_pptt ? (max_pptt - min_pptt) : 0;
    char sohBuf[128];
    snprintf(sohBuf, sizeof(sohBuf), "avg %lu.%02lu%% (min %lu.%02lu%% / max %lu.%02lu%%, spread %lu.%02lu%%)",
             static_cast<unsigned long>(avg_pptt / 100UL), static_cast<unsigned long>(avg_pptt % 100UL),
             static_cast<unsigned long>(min_pptt / 100UL), static_cast<unsigned long>(min_pptt % 100UL),
             static_cast<unsigned long>(max_pptt / 100UL), static_cast<unsigned long>(max_pptt % 100UL),
             static_cast<unsigned long>(spread_pptt / 100UL), static_cast<unsigned long>(spread_pptt % 100UL));
    H4_STR("Cell SOH (108-cell 0xD4B5)", String(sohBuf));
  } else {
    H4_STR("Cell SOH (108-cell 0xD4B5)", "N/A (waiting for poll)");
  }

  // Vehicle Odometer / Kilometers (0xD49C + CAN 0x552)
  H4_STR("BMS Odometer (0xD49C)", pid_odometer_valid ? format_odometer_km(pid_odometer_raw) : String("N/A"));
  {
    char odo552Buf[64];
    snprintf(odo552Buf, sizeof(odo552Buf), "%lu km (0x%06lX)%s",
             static_cast<unsigned long>(odometer_km_552),
             static_cast<unsigned long>(odometer_km_552),
             odometer_km_overridden ? " [manual]" : (pid_odometer_valid ? " [synced from BMS]" : " [default]"));
    H4_STR("Emulated CAN 0x552 Distance", String(odo552Buf));
  }

  // Live CAN Power & Current limits (0x362 & fixed 0x127)
  if (!MysteryVan) {
    if (has_362_power_limits) {
      content << "<h4>CAN Max Charge Power 30s (0x362): " << String(battery_MaxChargePower30s_W / 1000.0f, 1) << " kW</h4>";
      content << "<h4>CAN Max Charge Power 10s (0x362): " << String(battery_MaxChargePower10s_W / 1000.0f, 1) << " kW</h4>";
      content << "<h4>CAN Max Discharge Power 30s (0x362): " << String(battery_MaxDischargePower30s_W / 1000.0f, 1) << " kW</h4>";
      content << "<h4>CAN Max Discharge Power 10s (0x362): " << String(battery_MaxDischargePower10s_W / 1000.0f, 1) << " kW</h4>";
    }
    content << "<h4>CAN Max Charge Current 10s (0x127): " << String(battery_AllowedMaxChargeCurrent) << " A</h4>";
    content << "<h4>CAN Max Discharge Current 10s (0x127): " << String(battery_AllowedMaxDischargeCurrent) << " A</h4>";
  }

  // Insulation Diag
  H4_COND("Insulation Resistance", battery_insulationResistanceKOhm, 255, " kOhm");
  content << "<h4>Insulation Diag: ";
  switch (battery_insulation_failure_diag) {
    case 0: content << "No failure"; break;
    case 1: content << "Symmetric failure"; break;
    case 4: content << "Invalid value"; break;
    default: content << "N/A (" << String(battery_insulation_failure_diag) << ")";
  }
  content << "</h4>";

  // Contactor weld check & switch states
  content << "<h4>Contactor Weld Check: ";
  switch (pid_welding_detection) {
    case 0:   content << "OK (Not Welded)"; break;
    case 255: content << "N/A"; break;
    default:  content << "WELDED! (code " << String(pid_welding_detection) << ")";
  }
  content << "</h4>";

  H4_ENUM("Contactor Opening Reason", pid_reason_open, decode_contactor_open_reason);
  content << "<h4>Power Switch Status (0xD813): ";
  switch (pid_contactor_status) {
    case 0:   content << "Open (0)"; break;
    case 1:   content << "Precharge (1)"; break;
    case 2:   content << "Closed (2)"; break;
    case 255: content << "N/A"; break;
    default:  content << "Unknown (" << String(pid_contactor_status) << ")";
  }
  content << "</h4>";
  H4_ENUM("Negative Contactor Control", pid_negative_contactor_control, decode_relay_state);
  H4_ENUM("Negative Contactor Status", pid_negative_contactor_status, decode_relay_state);
  H4_ENUM("Positive Contactor Control", pid_positive_contactor_control, decode_relay_state);
  H4_ENUM("Positive Contactor Status", pid_positive_contactor_status, decode_relay_state);
  H4_ENUM("Contactor Negative Feedback", pid_contactor_negative, decode_relay_state);
  H4_ENUM("Contactor Positive Feedback", pid_contactor_positive, decode_relay_state);
  H4_ENUM("Precharge Relay Control", pid_precharge_relay_control, decode_relay_state);
  H4_ENUM("Precharge Relay Status", pid_precharge_relay_status, decode_relay_state);
  H4_ENUM("Fast-Charge Positive Contactor (0xD454)", pid_fc_pos_cont_status, decode_relay_state);
  H4_ENUM("Fast-Charge Negative Contactor (0xD455)", pid_fc_neg_cont_status, decode_relay_state);
  H4_COND("Contactor / Pack Life Status (0xD407)", pid_contactor_life_status, 255, "");
  H4_ENUM("Recharge Status", pid_recharge_status, decode_recharge_status);

  // Temperature readings
  H4_COND("Delta Temperature", pid_delta_temperature, 127, " &deg;C");
  H4_COND("Lowest Temperature", pid_lowest_temperature, 127, " &deg;C");
  H4_COND("Average Temperature", pid_average_temperature, 127, " &deg;C");
  H4_COND("Highest Temperature", pid_highest_temperature, 127, " &deg;C");
  H4_COND("Coldest Module", pid_coldest_module, 255, "");
  H4_COND("Hottest Module", pid_hottest_module, 255, "");

  // Voltage and current
  H4_COND("Average Cell Voltage", pid_avg_cell_voltage, 255, " mV");
  {
    uint16_t cell_delta_mv =
        (datalayer_battery->status.cell_max_voltage_mV >= datalayer_battery->status.cell_min_voltage_mV)
            ? (datalayer_battery->status.cell_max_voltage_mV - datalayer_battery->status.cell_min_voltage_mV)
            : 0;
    content << "<h4>Cell Voltage Delta: " << String(cell_delta_mv) << " mV</h4>";
  }
  if (pid_current != NOT_SAMPLED_YET) {
    char curBuf[48];
    int32_t abs_ma = pid_current < 0 ? -pid_current : pid_current;
    snprintf(curBuf, sizeof(curBuf), "%s%ld.%02ld A (%ld mA)",
             pid_current < 0 ? "-" : "",
             static_cast<long>(abs_ma / 1000L),
             static_cast<long>((abs_ma % 1000L) / 10L),
             static_cast<long>(pid_current));
    H4_STR("High Precision Current", String(curBuf));
  } else {
    H4_STR("High Precision Current", "N/A");
  }

  // Insulation resistance
  H4_COND("Insulation Resistance Neg-GND", pid_insulation_res_neg, 255, " kOhm");
  H4_COND("Insulation Resistance Pos-GND", pid_insulation_res_pos, 255, " kOhm");
  H4_COND("Battery Insulation Resistance", pid_insulation_res, 255, " kOhm");

  // Power & current limits (UDS — exact firmware scaling from FF0.hex: 1/64 A +76800, 1/128 kW +64000)
  if (!MysteryVan) {
    content << "<h4>UDS Max Current 10s (0xD876): ";
    if (pid_max_current_10s == NOT_SAMPLED_YET) { content << "N/A"; }
    else { content << String((static_cast<int32_t>(pid_max_current_10s) - 76800) / 64.0f, 1) << " A"; }
    content << "</h4>";

    content << "<h4>UDS Max Discharge Power 10s (0xD873): ";
    if (pid_max_discharge_10s == NOT_SAMPLED_YET) { content << "N/A"; }
    else { content << String((static_cast<int32_t>(pid_max_discharge_10s) - 64000) / 128.0f, 1) << " kW"; }
    content << "</h4>";

    content << "<h4>UDS Max Discharge Power 30s (0xD874): ";
    if (pid_max_discharge_30s == NOT_SAMPLED_YET) { content << "N/A"; }
    else { content << String((static_cast<int32_t>(pid_max_discharge_30s) - 64000) / 128.0f, 1) << " kW"; }
    content << "</h4>";

    content << "<h4>UDS Max Charge Power 10s (0xD871): ";
    if (pid_max_charge_10s == NOT_SAMPLED_YET) { content << "N/A"; }
    else { content << String((64000 - static_cast<int32_t>(pid_max_charge_10s)) / 128.0f, 1) << " kW"; }
    content << "</h4>";

    content << "<h4>UDS Max Charge Power 30s (0xD872): ";
    if (pid_max_charge_30s == NOT_SAMPLED_YET) { content << "N/A"; }
    else { content << String((64000 - static_cast<int32_t>(pid_max_charge_30s)) / 128.0f, 1) << " kW"; }
    content << "</h4>";
  } else {
    H4_COND("Max Current (10s)", pid_max_current_10s, 255, "");
    H4_COND("Max Discharge Power (10s)", pid_max_discharge_10s, 255, " W");
    H4_COND("Max Discharge Power (30s)", pid_max_discharge_30s, 255, " W");
    H4_COND("Max Charge Power (10s)", pid_max_charge_10s, 255, " W");
    H4_COND("Max Charge Power (30s)", pid_max_charge_30s, 255, " W");
  }

  // Energy, pack voltage & cell statistics
  H4_STR("Battery Energy (0xD865)", pid_battery_energy_valid ? (String(pid_battery_energy) + " raw") : String("N/A"));
  H4_COND("Cell Min Capacity (0xD413)", pid_cell_min_capacity, 255, " raw");
  H4_COND("Highest Cell Number", pid_highest_cell_voltage_num, 255, "");
  H4_COND("Lowest Cell Number", pid_lowest_cell_voltage_num, 255, "");
  if (pid_sum_of_cells != NOT_SAMPLED_YET) {
    char vBuf[40];
    snprintf(vBuf, sizeof(vBuf), "%u.%u V (%u dV)", pid_sum_of_cells / 10U, pid_sum_of_cells % 10U, pid_sum_of_cells);
    H4_STR("Sum of All Cell Voltages (0xD438)", String(vBuf));
  } else {
    H4_STR("Sum of All Cell Voltages (0xD438)", "N/A");
  }
  if (!MysteryVan) {
    content << "<h4>Pack Voltage (0xD815): ";
    if (pid_pack_voltage == NOT_SAMPLED_YET) { content << "N/A"; }
    else { content << String(pid_pack_voltage / 16.0f, 2) << " V"; }
    content << "</h4>";
  } else {
    H4_COND("Pack Voltage (0xD815)", pid_pack_voltage, 255, " dV");
  }
  H4_COND("Highest Cell Voltage", pid_high_cell_voltage, 255, " mV");
  H4_COND("Lowest Cell Voltage", pid_low_cell_voltage, 255, " mV");
  H4_COND("Cell Voltage Measurement Status", pid_cell_voltage_measurement_status, 255, "");
  if (pid_cellbalance_status_len > 0) {
    uint16_t active_bits = 0;
    String hexStr;
    hexStr.reserve(pid_cellbalance_status_len * 3 + 16);
    for (uint8_t i = 0; i < pid_cellbalance_status_len; i++) {
      uint8_t b = pid_cellbalance_status[i];
      for (uint8_t bit = 0; bit < 8; bit++) {
        if (b & (1U << bit)) {
          active_bits++;
        }
      }
      char hb[4];
      snprintf(hb, sizeof(hb), "%02X", b);
      if (i > 0) {
        hexStr += " ";
      }
      hexStr += hb;
    }
    H4_STR("Cell Balancing Status (0xD46F)",
           String(active_bits) + " bit(s) set [" + hexStr + "]");
  }

  // Crash & fault counters
  H4_COND("Collision Counter (Total)", pid_crash_counter, 255, " events");
  H4_COND("Collision Signal (Hardwire)", pid_wire_crash, 255, "");
  H4_COND("Collision Signal (CAN 0xD48D)", pid_CAN_crash, 255, "");
  H4_COND("Low SOC Counter", pid_lowsoc_counter, 255, " events");
  H4_COND("Last CAN Failure Detail", pid_last_can_failure_detail, 255, "");

  // Version, serial & manufacture date
  H4_STR("HW Version Number", pid_hw_version_valid ? String((const char*)pid_hw_version_num) : String("N/A"));
  H4_STR("SW Version Number", pid_sw_version_valid ? String((const char*)pid_sw_version_num) : String("N/A"));
  H4_ENUM("Factory Mode (0xD900)", pid_factory_mode_control, decode_factory_mode);

  if (pid_battery_serial_valid) {
    char readableSerialNumber[15];
    memcpy(readableSerialNumber, pid_battery_serial, sizeof(pid_battery_serial));
    readableSerialNumber[14] = '\0';
    H4_STR("Battery Serial", String(readableSerialNumber));
  } else {
    H4_STR("Battery Serial", "N/A");
  }

  if (pid_date_of_manufacture != NOT_SAMPLED_YET) {
    auto decode_bcd = [](uint8_t b) -> uint8_t {
      return (((b >> 4) <= 9) && ((b & 0x0F) <= 9)) ? static_cast<uint8_t>(((b >> 4) * 10U) + (b & 0x0FU)) : b;
    };
    uint8_t day = decode_bcd((pid_date_of_manufacture >> 16) & 0xFF);
    uint8_t month = decode_bcd((pid_date_of_manufacture >> 8) & 0xFF);
    uint8_t year = decode_bcd(pid_date_of_manufacture & 0xFF);
    char dateBuf[32];
    snprintf(dateBuf, sizeof(dateBuf), "%02u/%02u/20%02u", day, month, year);
    H4_STR("Date of Manufacture", String(dateBuf));
  } else {
    H4_STR("Date of Manufacture", "N/A");
  }

  // Fuses and safety states
  H4_ENUM("Aux Fuse State", pid_aux_fuse_state, decode_fuse_state);
  H4_ENUM("Main Fuse State", pid_mainfuse_state, decode_fuse_state);
  H4_ENUM("Service Plug State", pid_eservice_plug_state, decode_service_plug_state);
  H4_ENUM("Battery State (0xD811)", pid_battery_state, decode_battery_state);
  H4_ENUM("BMS State (0xD45A)", pid_bms_state, decode_bms_state);
  H4_COND("Precharge Short Circuit", pid_precharge_short_circuit, 255, "");
  content << "<h4>Most Critical Fault (0xD481): ";
  if (pid_most_critical_fault == NOT_SAMPLED_YET) {
    content << "N/A";
  } else {
    char faultBuf[24];
    snprintf(faultBuf, sizeof(faultBuf), "0x%04X (%u)", pid_most_critical_fault, pid_most_critical_fault);
    content << faultBuf;
  }
  content << "</h4>";

  // Timing
  H4_STR("BMS Current Clock Raw (0xD47F)", pid_current_time_valid ? format_bms_timestamp(pid_current_time_bytes) : String("N/A"));
  H4_STR("Time Sent By Car (0xD4CA)", pid_time_sent_by_car != NOT_SAMPLED_YET ? format_duration_from_tenths(pid_time_sent_by_car) : String("N/A"));

  // 12V supply voltage
  {
    char v12Buf[40];
    snprintf(v12Buf, sizeof(v12Buf), "%u.%02u V (%u mV)", pid_12v / 1000U, (pid_12v % 1000U) / 10U, pid_12v);
    H4_STR("12V Supply Voltage", String(v12Buf));
  }
  content << "<h4>12V Supply Abnormal: ";
  if (pid_12v_abnormal == 255) { content << "N/A"; }
  else if (pid_12v_abnormal == 0) { content << "No (Normal)"; }
  else { content << "YES - Abnormal (" << String(pid_12v_abnormal) << ")"; }
  content << "</h4>";

  // HVIL voltages & state
  H4_COND("HVIL Input Voltage", pid_hvil_in_voltage, 255, " mV");
  H4_COND("HVIL Output Voltage", pid_hvil_out_voltage, 255, " mV");
  content << "<h4>HVIL State: ";
  if (pid_hvil_state == 255) { content << "N/A"; }
  else if (pid_hvil_state == 0) { content << "OK (Closed Loop)"; }
  else { content << "FAULT / Open (code " << String(pid_hvil_state) << ")"; }
  content << "</h4>";

  // Vehicle & lifetime counters
  H4_COND("Vehicle Speed", pid_vehicle_speed, 255, " km/h");
  H4_STR("Time Spent Over 55&deg;C", pid_time_spent_over_55c != NOT_SAMPLED_YET ? format_minutes_human(pid_time_spent_over_55c) : String("N/A"));

  // Full 10-Contactor Cycle Counter Bank (5 dual-core pairs, ROM max 200,000 HV / 100,000 Precharge)
  content << "<h3>Contactor Cycle Counters (10 Paired Counters, Resettable via UDS 0x2E)</h3>";
  H4_STR("Main Contactor A - Core 0 (0xD416)", pid_contactor_closing_counter_valid ? format_contactor_counter(pid_contactor_closing_counter, 200000UL) : String("N/A"));
  H4_STR("Main Contactor A - Core 1 (0xD418)", pid_lifetime_counter_d418_valid ? format_contactor_counter(pid_lifetime_counter_d418, 200000UL) : String("N/A"));
  H4_STR("Main Contactor B - Core 0 (0xD417)", pid_lifetime_counter_d417_valid ? format_contactor_counter(pid_lifetime_counter_d417, 200000UL) : String("N/A"));
  H4_STR("Main Contactor B - Core 1 (0xD419)", pid_contactor_main_b_counter_2_valid ? format_contactor_counter(pid_contactor_main_b_counter_2, 200000UL) : String("N/A"));
  H4_STR("Fast-Charge Contactor A - Core 0 (0xD422)", pid_contactor_fc_a_counter_1_valid ? format_contactor_counter(pid_contactor_fc_a_counter_1, 200000UL) : String("N/A"));
  H4_STR("Fast-Charge Contactor A - Core 1 (0xD423)", pid_contactor_fc_a_counter_2_valid ? format_contactor_counter(pid_contactor_fc_a_counter_2, 200000UL) : String("N/A"));
  H4_STR("Fast-Charge Contactor B - Core 0 (0xD420)", pid_contactor_fc_b_counter_1_valid ? format_contactor_counter(pid_contactor_fc_b_counter_1, 200000UL) : String("N/A"));
  H4_STR("Fast-Charge Contactor B - Core 1 (0xD421)", pid_contactor_fc_b_counter_2_valid ? format_contactor_counter(pid_contactor_fc_b_counter_2, 200000UL) : String("N/A"));
  H4_STR("Precharge Relay - Core 0 (0xD41E)", pid_contactor_precharge_counter_1_valid ? format_contactor_counter(pid_contactor_precharge_counter_1, 100000UL) : String("N/A"));
  H4_STR("Precharge Relay - Core 1 (0xD41F)", pid_contactor_precharge_counter_2_valid ? format_contactor_counter(pid_contactor_precharge_counter_2, 100000UL) : String("N/A"));

  // HV Bus & Auxiliary Voltages (Q12.4 = 1/16 V verified from FF0.hex)
  content << "<h3>HV Bus Tap &amp; Aux Voltages (Firmware DIDs)</h3>";
  H4_STR("HV Bus Voltage A (0xD433)", pid_hv_bus_voltage_d433_valid ? (String(pid_hv_bus_voltage_d433 / 16.0f, 2) + " V") : String("N/A"));
  H4_STR("HV Bus Voltage B (0xD434)", pid_hv_bus_voltage_d434_valid ? (String(pid_hv_bus_voltage_d434 / 16.0f, 2) + " V") : String("N/A"));
  H4_STR("HV Bus Voltage C (0xD435)", pid_hv_bus_voltage_d435_valid ? (String(pid_hv_bus_voltage_d435 / 16.0f, 2) + " V") : String("N/A"));
  H4_STR("HV Bus Voltage D (0xD436)", pid_hv_bus_voltage_d436_valid ? (String(pid_hv_bus_voltage_d436 / 16.0f, 2) + " V") : String("N/A"));
  H4_STR("HV Bus Voltage E (0xD437)", pid_hv_bus_voltage_d437_valid ? (String(pid_hv_bus_voltage_d437 / 16.0f, 2) + " V") : String("N/A"));
  if (pid_aux_voltage_d472_valid) {
    char auxBuf[40];
    snprintf(auxBuf, sizeof(auxBuf), "%u.%02u V (%u mV)", pid_aux_voltage_d472 / 1000U, (pid_aux_voltage_d472 % 1000U) / 10U, pid_aux_voltage_d472);
    H4_STR("Aux Supply Voltage (0xD472)", String(auxBuf));
  } else {
    H4_STR("Aux Supply Voltage (0xD472)", "N/A");
  }

  // Extended Firmware Telemetry (CATL-BMU_CTE1 EMC00 DIDs)
  content << "<h3>Extended BMS Telemetry (Firmware DIDs)</h3>";
  H4_STR("Pack SOH Candidate (0xD4B0)", pid_pack_soh_d4b0_valid ? format_soh_percent(pid_pack_soh_d4b0) : String("N/A"));
  H4_STR("Pack SOH Candidate (0xD4B1)", pid_pack_soh_d4b1_valid ? format_soh_percent(pid_pack_soh_d4b1) : String("N/A"));
  H4_COND("SOH Status Flag (0xD4B2)", pid_soh_status_d4b2, 255, "");
  H4_COND("SOH Status Flag (0xD4B3)", pid_soh_status_d4b3, 255, "");
  H4_STR("Extended SOH Metric (0xD4B8)", pid_soh_extended_d4b8_valid ? String(pid_soh_extended_d4b8) : String("N/A"));
  if (pid_cell_soh_flags_d4b6_valid) {
    uint16_t flagged = 0;
    for (uint16_t i = 0; i < 27; i++) {
      uint8_t b = pid_cell_soh_flags_d4b6[i];
      if ((b & 0x03) != 0) flagged++;
      if ((b & 0x0C) != 0) flagged++;
      if ((b & 0x30) != 0) flagged++;
      if ((b & 0xC0) != 0) flagged++;
    }
    char flgBuf[96];
    snprintf(flgBuf, sizeof(flgBuf), "%u / 108 cells flagged [%s]",
             flagged, format_ascii_or_hex(pid_cell_soh_flags_d4b6, 8).c_str());
    H4_STR("Cell Health Flags (0xD4B6)", String(flgBuf));
  } else {
    H4_STR("Cell Health Flags (0xD4B6)", "N/A");
  }
  if (pid_cell_health_d4b7_valid) {
    uint16_t nonzero = 0;
    for (uint16_t i = 0; i < 54; i++) {
      if (pid_cell_health_d4b7[i] != 0) nonzero++;
    }
    char hltBuf[96];
    snprintf(hltBuf, sizeof(hltBuf), "%u / 54 bytes non-zero [%s]",
             nonzero, format_ascii_or_hex(pid_cell_health_d4b7, 8).c_str());
    H4_STR("Cell/Module Health Array (0xD4B7)", String(hltBuf));
  } else {
    H4_STR("Cell/Module Health Array (0xD4B7)", "N/A");
  }
  H4_STR("Car Distance / Counter (0xD4CC)", pid_car_distance_d4cc_valid ? format_odometer_km(pid_car_distance_d4cc) : String("N/A"));
  H4_STR("Car Counter (0xD4CD)", !pid_car_counter_d4cd_valid ? String("N/A") : (pid_car_counter_d4cd == 0xAAAAAAAAUL ? String("N/A (0xAAAAAAAA)") : String(pid_car_counter_d4cd)));
  H4_STR("Car Counter (0xD4CF)", !pid_car_counter_d4cf_valid ? String("N/A") : (pid_car_counter_d4cf == 0xAAAAAAAAUL ? String("N/A (0xAAAAAAAA)") : String(pid_car_counter_d4cf)));
  H4_STR("Capacity Config Word (0xD410)", pid_capacity_cfg_d410_valid ? String(pid_capacity_cfg_d410) : String("N/A"));
  H4_STR("Energy Metric (0xD861)", pid_energy_ext_d861_valid ? String(pid_energy_ext_d861) : String("N/A"));
  H4_STR("Energy Config (0xD862)", pid_energy_cfg_d862_valid ? String(pid_energy_cfg_d862) : String("N/A"));
  H4_STR("Energy Config (0xD863)", pid_energy_cfg_d863_valid ? String(pid_energy_cfg_d863) : String("N/A"));
  H4_COND("BMS Status Flag (0xD866)", pid_bms_flag_d866, 255, "");
  H4_COND("BMS Status Flag (0xD867)", pid_bms_flag_d867, 255, "");
  H4_COND("BMS Status Flag (0xD868)", pid_bms_flag_d868, 255, "");
  H4_STR("History Counter #1 (0xD449)", pid_history_counter_d449_valid ? String(pid_history_counter_d449) : String("N/A"));
  H4_STR("History Counter #2 (0xD44A)", pid_history_counter_d44a_valid ? String(pid_history_counter_d44a) : String("N/A"));
  H4_STR("History Counter #3 (0xD45F)", pid_history_counter_d45f_valid ? String(pid_history_counter_d45f) : String("N/A"));
  H4_STR("History Counter #4 (0xD462)", pid_history_counter_d462_valid ? String(pid_history_counter_d462) : String("N/A"));
  H4_STR("History Counter #6 (0xD464)", pid_history_counter_d464_valid ? String(pid_history_counter_d464) : String("N/A"));
  H4_STR("History Counter #7 (0xD463)", pid_history_counter_d463_valid ? String(pid_history_counter_d463) : String("N/A"));

  // Standard ECU Identification DIDs
  content << "<h3>ECU Identification (Standard UDS DIDs)</h3>";
  H4_ENUM("Active Diagnostic Session (0xF186)", pid_active_diag_session, decode_diag_session);
  H4_STR("ECU Reference (0xF080)", format_ascii_or_hex(pid_ecu_ref_f080, pid_ecu_ref_f080_len));
  H4_STR("ECU Calibration Ref (0xF08F)", format_ascii_or_hex(pid_ecu_cal_ref_f08f, pid_ecu_cal_ref_f08f_len));
  H4_STR("ECU Trace / Build ID (0xF0FE)", format_ascii_or_hex(pid_ecu_trace_f0fe, pid_ecu_trace_f0fe_len));
  H4_STR("Boot Software ID (0xF180)", format_ascii_or_hex(pid_boot_sw_id_f180, pid_boot_sw_id_f180_len));
  H4_STR("ECU Serial Number (0xF18C)", format_ascii_or_hex(pid_ecu_serial_f18c, pid_ecu_serial_f18c_len));

  // MysteryVan platform section
  if (MysteryVan) {
    content << "<h3>MysteryVan platform detected!</h3>";
    content << "<h4>Contactor State: ";
    switch (CONTACTORS_STATE) {
      case 0: content << "Open"; break;
      case 1: content << "Precharge"; break;
      case 2: content << "Closed"; break;
      default: content << "Unknown";
    }
    content << "</h4>";
    H4_BOOL("Crash Memorized", HV_BATT_CRASH_MEMORIZED);
    content << "<h4>Contactor Opening Reason: ";
    switch (CONTACTOR_OPENING_REASON) {
      case 0: content << "No error"; break;
      case 1: content << "Crash!"; break;
      case 2: content << "12V supply source undervoltage"; break;
      case 3: content << "12V supply source overvoltage"; break;
      case 4: content << "Battery temperature"; break;
      case 5: content << "Interlock line open"; break;
      case 6: content << "e-Service plug disconnected"; break;
      default: content << "Unknown";
    }
    content << "</h4>";
    content << "<h4>Battery fault type: ";
    switch (TBMU_FAULT_TYPE) {
      case 0: content << "No fault"; break;
      case 1: content << "FirstLevelFault: Warning Lamp"; break;
      case 2: content << "SecondLevelFault: Stop Lamp"; break;
      case 3: content << "ThirdLevelFault: Stop Lamp + contactor opening (EPS shutdown)"; break;
      case 4: content << "FourthLevelFault: Stop Lamp + Active Discharge"; break;
      case 5: content << "Inhibition of powertrain activation"; break;
      case 6: content << "Reserved"; break;
      default: content << "Unknown";
    }
    content << "</h4>";
    H4_COND("FC insulation minus resistance", HV_BATT_FC_INSU_MINUS_RES, 0, " kOhm");
    H4_COND("FC insulation plus resistance", HV_BATT_FC_INSU_PLUS_RES, 0, " kOhm");
    H4_COND("FC vehicle insulation plus resistance", HV_BATT_FC_VHL_INSU_PLUS_RES, 0, " kOhm");
    H4_COND("FC vehicle insulation minus resistance", HV_BATT_ONLY_INSU_MINUS_RES, 0, " kOhm");
  }

  // Alert flags section
  H4_BOOL("Alert Battery", ALERT_BATT);
  H4_BOOL("Alert Low SOC", ALERT_LOW_SOC);
  H4_BOOL("Alert High SOC", ALERT_HIGH_SOC);
  H4_BOOL("Alert SOC Jump", ALERT_SOC_JUMP);
  H4_BOOL("Alert Overcharge", ALERT_OVERCHARGE);
  H4_BOOL("Alert Temp Diff", ALERT_TEMP_DIFF);
  H4_BOOL("Alert Temp High", ALERT_HIGH_TEMP);
  H4_BOOL("Alert Overvoltage", ALERT_OVERVOLTAGE);
  H4_BOOL("Alert Cell Overvoltage", ALERT_CELL_OVERVOLTAGE);
  H4_BOOL("Alert Cell Undervoltage", ALERT_CELL_UNDERVOLTAGE);
  H4_BOOL("Alert Cell Poor Consistency", ALERT_CELL_POOR_CONSIST);

  content << "<h4>Remember to press Open Contactors from main menu before running the diagnostic commands below:</h4>";

#undef H4_COND
#undef H4_STR
#undef H4_BOOL
#undef H4_ENUM

  return content;
}
void EcmpBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
#ifdef AUTO_DISABLE_ISOLATION_ECMP
  // Mark that the BMS is actually awake on CAN (CAN_battery_still_alive starts non-zero before first RX)
  if (rx_frame.ID == 0x125 || rx_frame.ID == 0x127 || rx_frame.ID == 0x129 || rx_frame.ID == 0x31B ||
      rx_frame.ID == 0x358 || rx_frame.ID == 0x362 || rx_frame.ID == 0x694) {
    bms_can_rx_seen = true;
  }
#endif

  // UDS frames (0x6B4-694 PID/DTC replies) are handled by the superclass.
  // Only exception is if userRequested functionality is requested, then we need to handle the UDS frame ourselves and not let the superclass handle it.
  if (UserRequestContactorReset || UserRequestCollisionReset || UserRequestIsolationReset ||
      UserRequestDisableIsolation || UserRequestFactoryMode || UserRequestCustomRoutine || UserRequestWriteDid) {
    // Active UDS routine state machine owns 0x694 replies in case 0x694 below
  } else {
    if (handle_incoming_uds_can_frame(rx_frame)) {
      return;
    }
  }

  switch (rx_frame.ID) {
    case 0x2D4:  //MysteryVan 50/75kWh platform (TBMU 100ms periodic)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      MysteryVan = true;
      SOE_MAX_CURRENT_TEMP = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];                       // (Wh, 0-200000)
      FRONT_MACHINE_POWER_LIMIT = (rx_frame.data.u8[4] << 6) | ((rx_frame.data.u8[5] & 0xFC) >> 2);  // (W 0-1000000)
      REAR_MACHINE_POWER_LIMIT = ((rx_frame.data.u8[5] & 0x03) << 12) | (rx_frame.data.u8[6] << 4) |
                                 ((rx_frame.data.u8[7] & 0xF0) >> 4);  // (W 0-1000000)
      break;
    case 0x3B4:  //MysteryVan 50/75kWh platform (TBMU 100ms periodic)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      EVSE_INSTANT_DC_HV_CURRENT =
          ((rx_frame.data.u8[2] & 0x03) << 12) | (rx_frame.data.u8[3] << 2) | ((rx_frame.data.u8[4] & 0xC0) >> 6);
      EVSE_STATE = ((rx_frame.data.u8[4] & 0x38) >> 3); /*Enumeration below
      000: NOT CONNECTED 
      001: CONNECTED 
      010: INITIALISATION 
      011: READY 
      100: PRECHARGE IN PROGRESS 
      101: TRANSFER IN PROGRESS 
      110: NOT READY
      111: Reserved */
      HV_BATT_SOE_HD = ((rx_frame.data.u8[4] & 0x03) << 12) | (rx_frame.data.u8[5] << 4) |
                       ((rx_frame.data.u8[6] & 0xF0) >> 4);                         // (Wh, 0-200000)
      HV_BATT_SOE_MAX = ((rx_frame.data.u8[6] & 0x03) << 8) | rx_frame.data.u8[7];  // (Wh, 0-200000)
      CHECKSUM_FRAME_3B4 = (rx_frame.data.u8[0] & 0xF0) >> 4;
      //COUNTER_3B4 = (rx_frame.data.u8[0] & 0x0F);
      break;
    case 0x2F4:  //MysteryVan 50/75kWh platform (Event triggered when charging)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x3F4:  //MysteryVan 50/75kWh platform (Temperature sensors)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      switch (((rx_frame.data.u8[0] & 0xE0) >> 5))  //Mux resides in top 3 bits of frame0
      {
        case 0:
          BMS_PROBETEMP[0] = (rx_frame.data.u8[1] - 40);
          BMS_PROBETEMP[1] = (rx_frame.data.u8[2] - 40);
          BMS_PROBETEMP[2] = (rx_frame.data.u8[3] - 40);
          BMS_PROBETEMP[3] = (rx_frame.data.u8[4] - 40);
          BMS_PROBETEMP[4] = (rx_frame.data.u8[5] - 40);
          BMS_PROBETEMP[5] = (rx_frame.data.u8[6] - 40);
          BMS_PROBETEMP[6] = (rx_frame.data.u8[7] - 40);
          break;
        default:
          break;
      }
      break;
    case 0x554:  //MysteryVan 50/75kWh platform (Discharge/Charge limits)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_PEAK_DISCH_POWER_HD = (rx_frame.data.u8[1] << 6) | (rx_frame.data.u8[2] >> 2);  //0-1000000 W
      HV_BATT_PEAK_CH_POWER_HD = ((rx_frame.data.u8[2] & 0x03) << 12) | (rx_frame.data.u8[3] << 4) |
                                 ((rx_frame.data.u8[4] & 0xF0) >> 4);  // -1000000 - 0 W
      HV_BATT_NOM_CH_POWER_HD = ((rx_frame.data.u8[4] & 0x0F) << 12) | (rx_frame.data.u8[5] << 6) |
                                ((rx_frame.data.u8[6] & 0xC0) >> 6);  // -1000000 - 0 W
      MAX_ALLOW_CHRG_CURRENT = ((rx_frame.data.u8[6] & 0x3F) << 8) | rx_frame.data.u8[7];
      CHECKSUM_FRAME_554 = (rx_frame.data.u8[0] & 0xF0) >> 4;  //Frame checksum 0xE
      break;
    case 0x373:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      REQ_CLEAR_DTC_TBMU = ((rx_frame.data.u8[3] & 0x40) >> 7);
      TBCU_48V_WAKEUP = (rx_frame.data.u8[3] >> 7);
      HV_BATT_MAX_REAL_CURR = (rx_frame.data.u8[5] << 7) | (rx_frame.data.u8[6] >> 1);  //A -2000 - 2000 0.1 scaling
      TBMU_FAULT_TYPE = (rx_frame.data.u8[7] & 0xE0) >> 5;
      HV_BATT_REAL_VOLT_HD = ((rx_frame.data.u8[3] & 0x3F) << 8) | (rx_frame.data.u8[4]);  //V 0-1000 * 0.1 scaling
      HV_BATT_REAL_CURR_HD = (rx_frame.data.u8[1] << 8) | (rx_frame.data.u8[2]);           //A -2000 - 2000 0.1 scaling
      CHECKSUM_FRAME_373 = (rx_frame.data.u8[0] & 0xF0) >> 4;                              //Frame checksum 0xD
      break;
    case 0x4F4:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_CRASH_MEMORIZED = ((rx_frame.data.u8[2] & 0x08) >> 3);
      HV_BATT_COLD_CRANK_ACK = ((rx_frame.data.u8[2] & 0x04) >> 2);
      HV_BATT_CHARGE_NEEDED_STATE = ((rx_frame.data.u8[2] & 0x02) >> 1);
      HV_BATT_NOM_CH_VOLTAGE = ((rx_frame.data.u8[2] & 0x01) << 8) | (rx_frame.data.u8[3]);   //V 0 - 500
      HV_BATT_NOM_CH_CURRENT = rx_frame.data.u8[4];                                           // -120 - 0 0.5 scaling
      HV_BATT_GENERATED_HEAT_RATE = (rx_frame.data.u8[5] << 1) | (rx_frame.data.u8[6] >> 7);  //W 0-50000
      REQ_MIL_LAMP_CONTINOUS = (rx_frame.data.u8[7] & 0x04) >> 2;
      REQ_BLINK_STOP_AND_SERVICE_LAMP = (rx_frame.data.u8[7] & 0x02) >> 1;
      CMD_RESET_MIL = (rx_frame.data.u8[7] & 0x01);
      HV_BATT_SOC = (rx_frame.data.u8[1] << 2) | (rx_frame.data.u8[2] >> 6);
      CONTACTORS_STATE = (rx_frame.data.u8[2] & 0x30) >> 4;
      HV_BATT_DISCONT_WARNING_OPEN = (rx_frame.data.u8[7] & 0x08) >> 3;
      CHECKSUM_FRAME_4F4 = (rx_frame.data.u8[0] & 0xF0) >> 4;
      break;
    case 0x414:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_REAL_POWER_HD = (rx_frame.data.u8[1] << 7) | (rx_frame.data.u8[2] >> 1);
      MAX_ALLOW_CHRG_POWER =
          ((rx_frame.data.u8[2] & 0x01) << 13) | (rx_frame.data.u8[3] << 5) | ((rx_frame.data.u8[4] & 0xF8) >> 3);
      MAX_ALLOW_DISCHRG_POWER =
          ((rx_frame.data.u8[5] & 0x07) << 11) | (rx_frame.data.u8[6] << 3) | ((rx_frame.data.u8[7] & 0xE0) >> 5);
      CHECKSUM_FRAME_414 = (rx_frame.data.u8[0] & 0xF0) >> 4;  //Frame checksum 0x9
      break;
    case 0x353:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_COP_VOLTAGE = (rx_frame.data.u8[1] << 5) | (rx_frame.data.u8[2] >> 3);
      HV_BATT_COP_CURRENT = (rx_frame.data.u8[3] << 5) | (rx_frame.data.u8[4] >> 3);
      CHECKSUM_FRAME_353 = (rx_frame.data.u8[0] & 0xF0) >> 4;
      break;
    case 0x474:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      BMS_DC_RELAY_MES_EVSE_VOLTAGE = (rx_frame.data.u8[1] << 6) | (rx_frame.data.u8[2] >> 2);
      FAST_CHARGE_CONTACTOR_STATE = (rx_frame.data.u8[2] & 0x03);
      BMS_FASTCHARGE_STATUS = (rx_frame.data.u8[4] & 0x03);
      CHECKSUM_FRAME_474 = (rx_frame.data.u8[0] & 0xF0) >> 4;
      break;
    case 0x574:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_FC_INSU_MINUS_RES = (rx_frame.data.u8[0] << 5) | (rx_frame.data.u8[1] >> 3);
      HV_BATT_FC_VHL_INSU_PLUS_RES =
          ((rx_frame.data.u8[1] & 0x07) << 10) | (rx_frame.data.u8[2] << 2) | ((rx_frame.data.u8[3] & 0xC0) >> 6);
      HV_BATT_FC_INSU_PLUS_RES = (rx_frame.data.u8[5] << 4) | (rx_frame.data.u8[6] >> 4);
      HV_BATT_ONLY_INSU_MINUS_RES = ((rx_frame.data.u8[3] & 0x3F) << 7) | (rx_frame.data.u8[4] >> 1);
      break;
    case 0x583:  //MysteryVan 50/75kWh platform (CAN-FD also?)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      ALERT_OVERCHARGE = (rx_frame.data.u8[4] & 0x20) >> 5;
      NUMBER_PROBE_TEMP_MAX = rx_frame.data.u8[0];
      NUMBER_PROBE_TEMP_MIN = rx_frame.data.u8[1];
      TEMPERATURE_MINIMUM_C = rx_frame.data.u8[2] - 40;
      ALERT_BATT = (rx_frame.data.u8[3] & 0x80) >> 7;
      ALERT_TEMP_DIFF = (rx_frame.data.u8[3] & 0x40) >> 6;
      ALERT_HIGH_TEMP = (rx_frame.data.u8[3] & 0x20) >> 5;
      ALERT_OVERVOLTAGE = (rx_frame.data.u8[3] & 0x10) >> 4;
      ALERT_LOW_SOC = (rx_frame.data.u8[3] & 0x08) >> 3;
      ALERT_HIGH_SOC = (rx_frame.data.u8[3] & 0x04) >> 2;
      ALERT_CELL_OVERVOLTAGE = (rx_frame.data.u8[3] & 0x02) >> 1;
      ALERT_CELL_UNDERVOLTAGE = (rx_frame.data.u8[3] & 0x01);
      ALERT_SOC_JUMP = (rx_frame.data.u8[4] & 0x80) >> 7;
      ALERT_CELL_POOR_CONSIST = (rx_frame.data.u8[4] & 0x40) >> 6;
      CONTACTOR_OPENING_REASON = (rx_frame.data.u8[4] & 0x1C) >> 2;
      NUMBER_OF_TEMPERATURE_SENSORS_IN_BATTERY = rx_frame.data.u8[5];
      NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY = rx_frame.data.u8[6];
      break;
    case 0x314:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      MIN_ALLOW_DISCHRG_VOLTAGE = (rx_frame.data.u8[1] << 3) | (rx_frame.data.u8[2] >> 5);
      CHECKSUM_FRAME_314 = (rx_frame.data.u8[0] & 0xF0) >> 4;
      break;
    case 0x254:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_NOMINAL_DISCH_CURR_HD = (rx_frame.data.u8[0] << 7) | (rx_frame.data.u8[1] >> 1);
      HV_BATT_PEAK_DISCH_CURR_HD = (rx_frame.data.u8[2] << 7) | (rx_frame.data.u8[3] >> 1);
      HV_BATT_STABLE_DISCH_CURR_HD = (rx_frame.data.u8[4] << 7) | (rx_frame.data.u8[5] >> 1);
      break;
    case 0x2B4:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_NOMINAL_CHARGE_CURR_HD = (rx_frame.data.u8[0] << 7) | (rx_frame.data.u8[1] >> 1);
      HV_BATT_PEAK_CHARGE_CURR_HD = (rx_frame.data.u8[2] << 7) | (rx_frame.data.u8[3] >> 1);
      HV_BATT_STABLE_CHARGE_CURR_HD = (rx_frame.data.u8[4] << 7) | (rx_frame.data.u8[5] >> 1);
      break;
    case 0x4D4:  //MysteryVan 50/75kWh platform
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      HV_BATT_STABLE_CHARGE_POWER_HD = (rx_frame.data.u8[0] << 6) | (rx_frame.data.u8[1] >> 2);
      HV_BATT_STABLE_DISCH_POWER_HD =
          ((rx_frame.data.u8[2] & 0x03) << 12) | (rx_frame.data.u8[3] << 4) | ((rx_frame.data.u8[4] & 0xF0) >> 4);
      HV_BATT_NOMINAL_DISCH_POWER_HD =
          ((rx_frame.data.u8[4] & 0x0F) << 10) | (rx_frame.data.u8[5] << 2) | ((rx_frame.data.u8[6] & 0xC0) >> 6);
      MAX_ALLOW_DISCHRG_CURRENT = ((rx_frame.data.u8[6] & 0x3F) << 5) | (rx_frame.data.u8[7] >> 3);
      RC01_PERM_SYNTH_TBMU = (rx_frame.data.u8[7] & 0x04) >> 2;
      CHECKSUM_FRAME_4D4 = (rx_frame.data.u8[0] & 0xF0) >> 4;
      break;
    case 0x114:  // Confirmed BMS TX frame in CATL-BMU_CTE1 EMC00 CanIf table (DLC 8)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x125:  //Common eCMP
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      battery_soc = (rx_frame.data.u8[0] << 2) | (rx_frame.data.u8[1] >> 6);
      battery_MainConnectorState = ((rx_frame.data.u8[2] & 0x18) >> 3);
      battery_voltage = (rx_frame.data.u8[3] << 1) | (rx_frame.data.u8[4] >> 7);
      battery_current = (((rx_frame.data.u8[4] & 0x0F) << 8) | rx_frame.data.u8[5]) - 600;
      break;
    case 0x127:  //DFM specific (10s peak current limits, 1 A/bit, 0x3FF if invalid)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      {
        uint16_t max_chg_a = (rx_frame.data.u8[0] << 2) | ((rx_frame.data.u8[1] & 0xC0) >> 6);
        uint16_t max_dis_a = ((rx_frame.data.u8[1] & 0x3F) << 4) | ((rx_frame.data.u8[2] & 0xF0) >> 4);
        if (max_chg_a != 0x3FF) {
          battery_AllowedMaxChargeCurrent = max_chg_a;
        }
        if (max_dis_a != 0x3FF) {
          battery_AllowedMaxDischargeCurrent = max_dis_a;
        }
      }
      break;
    case 0x129:  //PSA specific
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x31B:  //BMS fault level, lockout flags, insulation flag & HVIL interlock
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      battery_FaultFlags_B0 = rx_frame.data.u8[0];
      battery_FaultFlags_B1 = rx_frame.data.u8[1];
      battery_FaultLevel = (rx_frame.data.u8[0] & 0xE0) >> 5;
      battery_InsulationFaultFlag = ((rx_frame.data.u8[1] & 0x20) >> 5) != 0;
      battery_InterlockOpen = ((rx_frame.data.u8[1] & 0x10) >> 4) != 0;
      battery_FaultActiveFlag = ((rx_frame.data.u8[1] & 0x02) >> 1) != 0;
      break;
    case 0x358:  //Common
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      battery_OperatingMode = rx_frame.data.u8[1];
      battery_highestTemperature = rx_frame.data.u8[6] - 40;
      battery_lowestTemperature = rx_frame.data.u8[7] - 40;
      break;
    case 0x359:
      break;
    case 0x361:  //BMS6_361, removed on batteries newer than 5/7/2022 (B0-1: Req V 0.1V, B6[3:0]-B7: Req I 0.1A, B6[7:4]: 0x0=AC 0x4=DC)
      break;
    case 0x362:  //Power limits (4x 10-bit Motorola, 500 W/bit, 0x3FF if invalid)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      {
        uint16_t chg_30s = (rx_frame.data.u8[0] << 2) | ((rx_frame.data.u8[1] & 0xC0) >> 6);
        uint16_t chg_10s = ((rx_frame.data.u8[1] & 0x3F) << 4) | ((rx_frame.data.u8[2] & 0xF0) >> 4);
        uint16_t dis_30s = ((rx_frame.data.u8[2] & 0x0F) << 6) | ((rx_frame.data.u8[3] & 0xFC) >> 2);
        uint16_t dis_10s = ((rx_frame.data.u8[3] & 0x03) << 8) | rx_frame.data.u8[4];

        if (chg_30s != 0x3FF) {
          battery_MaxChargePower30s_W = static_cast<uint32_t>(chg_30s) * 500;
        }
        if (chg_10s != 0x3FF) {
          battery_MaxChargePower10s_W = static_cast<uint32_t>(chg_10s) * 500;
        }
        if (dis_30s != 0x3FF) {
          battery_MaxDischargePower30s_W = static_cast<uint32_t>(dis_30s) * 500;
        }
        if (dis_10s != 0x3FF) {
          battery_MaxDischargePower10s_W = static_cast<uint32_t>(dis_10s) * 500;
        }
        if (chg_30s != 0x3FF && dis_30s != 0x3FF) {
          has_362_power_limits = true;
        }
      }
      break;
    case 0x454:
      break;
    case 0x494:
      break;
    case 0x594:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      battery_insulation_failure_diag = ((rx_frame.data.u8[6] & 0xE0) >> 5);
      break;
    case 0x6D0:  //Common
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      battery_insulationResistanceKOhm = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      datalayer_battery->status.insulation_resistance_kOhm = battery_insulationResistanceKOhm;
      datalayer_battery->status.insulation_resistance_available = true;
      break;
    case 0x6D1:
    case 0x6D2:
      break;
    case 0x6D3:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      cellvoltages[0] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[1] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[2] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[3] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6D4:
      cellvoltages[4] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[5] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[6] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[7] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6E0:
      break;
    case 0x6E1:
      cellvoltages[8] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[9] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[10] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[11] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6E2:
      cellvoltages[12] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[13] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[14] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[15] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6E3:
    case 0x6E4:
    case 0x6E5:
    case 0x6E6:
      break;
    case 0x6E7:
      cellvoltages[16] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[17] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[18] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[19] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6E8:
      cellvoltages[20] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[21] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[22] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[23] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6E9:
      cellvoltages[24] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[25] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[26] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[27] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6EB:
      cellvoltages[28] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[29] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[30] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[31] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    case 0x6EC:
      break;
    case 0x6ED:
    case 0x6EE:
    case 0x6EF:
    case 0x6F0:
    case 0x6F1:
    case 0x6F2:
    case 0x6F3:
    case 0x6F4:
    case 0x6F5:
    case 0x6F6:
    case 0x6F7:
    case 0x6F8:
    case 0x6F9:
    case 0x6FA:
    case 0x6FB:
    case 0x6FC:
    case 0x6FD:
    case 0x6FE: {  //Cellvoltages between 32 - 103
      int start_index = 32 + (rx_frame.ID - 0x6ED) * 4;
      cellvoltages[start_index + 0] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[start_index + 1] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[start_index + 2] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[start_index + 3] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      break;
    }
    case 0x6FF:
      cellvoltages[104] = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      cellvoltages[105] = (rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3];
      cellvoltages[106] = (rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5];
      cellvoltages[107] = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      memcpy(datalayer_battery->status.cell_voltages_mV, cellvoltages, 108 * sizeof(uint16_t));
      break;
    case 0x694:  // Poll reply
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;

      // Capture ISO-TP Single-Frame UDS Negative Response (0x7F) only (prevents multi-frame false positives)
      if ((rx_frame.data.u8[0] & 0xF0) == 0x00 && rx_frame.data.u8[0] >= 0x03 && rx_frame.data.u8[1] == 0x7F) {
        uint8_t failed_sid = rx_frame.data.u8[2];
        uint8_t nrc = rx_frame.data.u8[3];
        if (nrc != 0x78) {  // Ignore 0x78 Response Pending
          last_uds_nrc_service = failed_sid;
          last_uds_nrc = nrc;
          if (UserRequestDisableIsolation && (failed_sid == 0x31 || failed_sid == 0x10)) {
            last_routine_id = 0xDFE1;
            UserRequestDisableIsolation = false;
            DisableIsolationStatemachine = COMPLETED_STATE;
            timeSpentDisableIsolation = COMPLETED_STATE;
            if (nrc == 0x22) {
              last_routine_outcome = "Rejected NRC 0x22 (Needs Standby / 0xD866=0)";
            } else {
              last_routine_outcome = IsolationTargetDisable ? "Disable Rejected (see NRC)"
                                                            : "Re-Enable Rejected (see NRC)";
            }
#ifdef AUTO_DISABLE_ISOLATION_ECMP
            if (IsolationTargetDisable && !auto_isolation_disabled_done) {
              // Stop retrying immediately on permanent UDS rejections (e.g. Security/Unsupported/OutOfRange)
              bool permanent_nrc = (nrc == 0x11 || nrc == 0x12 || nrc == 0x13 || nrc == 0x31 || nrc == 0x33 ||
                                    nrc == 0x7E || nrc == 0x7F);
              if (permanent_nrc) {
                auto_isolation_aborted_permanent_nrc = true;
                auto_isolation_retry_count = AUTO_ISOLATION_MAX_RETRIES;
              } else {
                if (auto_isolation_retry_count < AUTO_ISOLATION_MAX_RETRIES) {
                  auto_isolation_retry_count++;
                }
                auto_isolation_retry_cooldown = 4;  // Retry after 1s (4 x 250ms) inside 10s boot hold
              }
            }
#endif
          } else if (UserRequestFactoryMode && (failed_sid == 0x2E || failed_sid == 0x10)) {
            last_routine_id = 0xD900;
            last_routine_outcome = "Factory Mode Write Rejected (see NRC)";
            UserRequestFactoryMode = false;
            FactoryModeStatemachine = COMPLETED_STATE;
            timeSpentFactoryMode = COMPLETED_STATE;
          } else if (UserRequestCustomRoutine && (failed_sid == 0x31 || failed_sid == 0x10)) {
            last_routine_id = CustomRoutineId;
            if (CustomRoutineId == 0xDFE2) {
              if (nrc == 0x22) {
                last_routine_outcome = "0xDFE2 Rejected NRC 0x22 (Needs Standby / Contactors Open)";
              } else if (nrc == 0x88) {
                last_routine_outcome = "0xDFE2 Rejected NRC 0x88 (Vehicle Speed != 0)";
              } else if (nrc == 0x24) {
                last_routine_outcome = "0xDFE2 Rejected NRC 0x24 (Not Started Yet)";
              } else if (nrc == 0x31) {
                last_routine_outcome = "0xDFE2 Rejected NRC 0x31 (Module/Cell/Duration Out of Range)";
              } else {
                last_routine_outcome = "0xDFE2 Rejected (see NRC)";
              }
            } else {
              last_routine_outcome = "Routine Rejected (see NRC)";
            }
            UserRequestCustomRoutine = false;
            CustomRoutineStatemachine = COMPLETED_STATE;
            timeSpentCustomRoutine = COMPLETED_STATE;
          } else if (UserRequestWriteDid && (failed_sid == 0x2E || failed_sid == 0x10)) {
            last_routine_id = (WriteDidQueueIndex < WriteDidQueueCount) ? WriteDidQueue[WriteDidQueueIndex] : 0;
            last_routine_outcome = "DID Write Rejected (see NRC)";
            UserRequestWriteDid = false;
            WriteDidStatemachine = COMPLETED_STATE;
            timeSpentWriteDid = COMPLETED_STATE;
          }
        }
      }

      // Handle ISO-TP Flow Control for 2-frame custom routine requests (0x30 = CTS, 0x31 = WAIT, 0x32 = OVFLW)
      if (UserRequestCustomRoutine && CustomRoutineStatemachine == 6) {
        if (rx_frame.data.u8[0] == 0x30) {
          transmit_can_frame(&ECMP_CUSTOM_ROUTINE_CF);
          CustomRoutineStatemachine = 3;
          break;
        } else if (rx_frame.data.u8[0] == 0x32) {
          last_routine_id = CustomRoutineId;
          last_routine_outcome = "Routine ISO-TP Overflow";
          UserRequestCustomRoutine = false;
          CustomRoutineStatemachine = COMPLETED_STATE;
          timeSpentCustomRoutine = COMPLETED_STATE;
          break;
        }
      }

      // Only parse single-frame positive UDS replies for active routine state machines
      if ((rx_frame.data.u8[0] & 0xF0) != 0x00) {
        break;
      }

      if (UserRequestContactorReset) {
        if ((rx_frame.data.u8[0] == 0x06) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x03)) {
          ContactorResetStatemachine = 2;
        }
        if ((rx_frame.data.u8[0] == 0x05) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x01)) {
          last_routine_id = 0xDD35;
          last_routine_status_byte = rx_frame.data.u8[5];
          last_routine_outcome = "Contactor Reset In Progress";
          ContactorResetStatemachine = 4;
        }
        if ((rx_frame.data.u8[0] == 0x05) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x03)) {
          last_routine_id = 0xDD35;
          last_routine_status_byte = rx_frame.data.u8[5];
          last_routine_outcome = "Contactor Reset Completed";
          last_uds_nrc = 0;
          ContactorResetStatemachine = COMPLETED_STATE;
          UserRequestContactorReset = false;
          timeSpentContactorReset = COMPLETED_STATE;
        }

      } else if (UserRequestCollisionReset) {
        if ((rx_frame.data.u8[0] == 0x06) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x03)) {
          CollisionResetStatemachine = 2;
        }
        if ((rx_frame.data.u8[0] == 0x05) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x01)) {
          last_routine_id = 0xDF60;
          last_routine_status_byte = rx_frame.data.u8[5];
          last_routine_outcome = "Collision Reset In Progress";
          CollisionResetStatemachine = 4;
        }
        if ((rx_frame.data.u8[0] == 0x05) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x03)) {
          last_routine_id = 0xDF60;
          last_routine_status_byte = rx_frame.data.u8[5];
          if (rx_frame.data.u8[5] == 0x01) {
            CollisionResetStatemachine = 4;
          }
          if (rx_frame.data.u8[5] == 0x02) {
            last_routine_outcome = "Collision Reset Completed";
            last_uds_nrc = 0;
            CollisionResetStatemachine = COMPLETED_STATE;
            UserRequestCollisionReset = false;
            timeSpentCollisionReset = COMPLETED_STATE;
          }
        }

      } else if (UserRequestIsolationReset) {
        if ((rx_frame.data.u8[0] == 0x06) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x03)) {
          IsolationResetStatemachine = 2;
        }
        if ((rx_frame.data.u8[0] == 0x05) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x01)) {
          last_routine_id = 0xDF46;
          last_routine_status_byte = rx_frame.data.u8[5];
          last_routine_outcome = "Isolation Reset In Progress";
          IsolationResetStatemachine = 4;
        }
        if ((rx_frame.data.u8[0] == 0x05) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x03)) {
          last_routine_id = 0xDF46;
          last_routine_status_byte = rx_frame.data.u8[5];
          if (rx_frame.data.u8[5] == 0x01) {
            IsolationResetStatemachine = 4;
          }
          if (rx_frame.data.u8[5] == 0x02) {
            last_routine_outcome = "Isolation Reset Completed";
            last_uds_nrc = 0;
            IsolationResetStatemachine = COMPLETED_STATE;
            UserRequestIsolationReset = false;
            timeSpentIsolationReset = COMPLETED_STATE;
          }
        }

      } else if (UserRequestDisableIsolation) {
        if (IsolationTargetDisable) {
          // Disable IMD sequence (verified in FF0.hex @ 0x8019FDC2 / 0x8019FE98 / 0x80162812 / 0x8019DAB2):
          //   1) 0x10 0x03 (Extended Session) -> 0x50 0x03
          //   2) 0x31 0x01 0xDFE1 (Start: writes 0x5000C040=1, 0x5000A998=0x55555555, advances seq token)
          //   3) 0x31 0x02 0xDFE1 (Stop: writes 0x5000C040=0 while KEEPING 0x5000A998=0x55555555 -> 0x60019635=0)
          //   4) Hold Extended Session with 2.0s functional TesterPresent on 0x7FF (prevents 5s S3Server callback)
          if ((rx_frame.data.u8[0] >= 0x02) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x03)) {
            pid_active_diag_session = 0x03;
            DisableIsolationStatemachine = 2;
          }
          if ((rx_frame.data.u8[0] >= 0x04) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x01) &&
              (rx_frame.data.u8[3] == 0xDF) && (rx_frame.data.u8[4] == 0xE1)) {
            last_routine_id = 0xDFE1;
            last_routine_status_byte = (rx_frame.data.u8[0] >= 0x05) ? rx_frame.data.u8[5] : 0;
            last_routine_outcome = "0xDFE1 Started - Locking IMD OFF (0x02)...";
            DisableIsolationStatemachine = 4;
          }
          if ((rx_frame.data.u8[0] >= 0x04) && (rx_frame.data.u8[1] == 0x71) && (rx_frame.data.u8[2] == 0x02) &&
              (rx_frame.data.u8[3] == 0xDF) && (rx_frame.data.u8[4] == 0xE1)) {
            uint8_t status = (rx_frame.data.u8[0] >= 0x05) ? rx_frame.data.u8[5] : 0x04;
            last_routine_id = 0xDFE1;
            last_routine_status_byte = status;
            last_dfe1_result_status = status;
            imd_override_active = true;
            imd_session_lost = false;
            tester_present_ticks = 0;
            pid_insulation_monitor_state = NOT_SAMPLED_YET;
            transmit_can_frame(&ECMP_TESTER_PRESENT_FUNC);
            last_routine_outcome = "Isolation Monitoring Disabled (0xDFE1 Start+Stop OK)";
            last_uds_nrc = 0;
            DisableIsolationStatemachine = COMPLETED_STATE;
            UserRequestDisableIsolation = false;
            timeSpentDisableIsolation = COMPLETED_STATE;
#ifdef AUTO_DISABLE_ISOLATION_ECMP
            auto_isolation_disabled_done = true;
            auto_isolation_aborted_permanent_nrc = false;
            auto_isolation_retry_count = 0;
            auto_isolation_retry_cooldown = 0;
#endif
          }
        } else {
          // Re-Enable IMD via Default Session (0x10 0x01) -> triggers DCM callback 0x8019DAB2 (0x5000A998=0xAAAAAAAA)
          if ((rx_frame.data.u8[0] >= 0x02) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x01)) {
            pid_active_diag_session = 0x01;
            imd_override_active = false;
            imd_session_lost = false;
            tester_present_ticks = 0;
            pid_insulation_monitor_state = NOT_SAMPLED_YET;
            last_routine_id = 0xDFE1;
            last_routine_status_byte = 0x01;
            last_dfe1_result_status = 0x04;
            last_routine_outcome = "Isolation Monitoring Re-Enabled (Default Session 0x10 0x01)";
            last_uds_nrc = 0;
            DisableIsolationStatemachine = COMPLETED_STATE;
            UserRequestDisableIsolation = false;
            timeSpentDisableIsolation = COMPLETED_STATE;
#ifdef AUTO_DISABLE_ISOLATION_ECMP
            // Pause auto-disable until user clicks Disable Isolation or BMS sleeps/reconnects
            auto_isolation_disabled_done = false;
            auto_isolation_aborted_permanent_nrc = true;
            auto_isolation_retry_cooldown = 0;
#endif
          }
        }

      } else if (UserRequestFactoryMode) {
        if ((rx_frame.data.u8[0] == 0x06) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x03)) {
          FactoryModeStatemachine = 2;
        }
        if ((rx_frame.data.u8[0] >= 0x03) && (rx_frame.data.u8[1] == 0x6E) &&
            (rx_frame.data.u8[2] == 0xD9) && (rx_frame.data.u8[3] == 0x00)) {
          last_routine_id = 0xD900;
          last_routine_status_byte = FactoryModeTargetEnable ? 0x01 : 0x00;
          last_routine_outcome = FactoryModeTargetEnable ? "Factory Mode Activated" : "Factory Mode Deactivated";
          last_uds_nrc = 0;
          FactoryModeStatemachine = COMPLETED_STATE;
          UserRequestFactoryMode = false;
          timeSpentFactoryMode = COMPLETED_STATE;
        }

      } else if (UserRequestCustomRoutine) {
        uint8_t hi = (CustomRoutineId >> 8) & 0xFF;
        uint8_t lo = CustomRoutineId & 0xFF;
        if ((rx_frame.data.u8[0] == 0x06) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x03)) {
          CustomRoutineStatemachine = 2;
        }
        if ((rx_frame.data.u8[0] >= 0x04) && (rx_frame.data.u8[1] == 0x71) &&
            (rx_frame.data.u8[3] == hi) && (rx_frame.data.u8[4] == lo)) {
          last_routine_id = CustomRoutineId;
          last_routine_status_byte = (rx_frame.data.u8[0] >= 0x05) ? rx_frame.data.u8[5] : 0x00;
          if (CustomRoutineId == 0xDFE2) {
            last_dfe2_result_status = last_routine_status_byte;
          }
          if (rx_frame.data.u8[2] == CustomRoutineSubfunction && CustomRoutineSubfunction != 0x03 &&
              CustomRoutinePollResult) {
            last_routine_outcome =
                (CustomRoutineId == 0xDFE2) ? "Manual Balancing Requested (Checking Status...)" : "Custom Routine Started";
            CustomRoutineStatemachine = 4;
          } else {
            if (CustomRoutineId == 0xDFE2) {
              if (CustomRoutineSubfunction == 0x01 && CustomRoutineArgLen == 4 && CustomRoutineArgs[0] == 0xFF &&
                  CustomRoutineArgs[1] == 0xFF) {
                last_routine_outcome = "All Cell Balancing Stopped (0xDFE2 OK)";
              } else if (last_routine_status_byte == 0x01) {
                last_routine_outcome = "Manual Cell Balancing Active (0xDFE2 OK)";
              } else if (last_routine_status_byte == 0x02) {
                last_routine_outcome = "Manual Cell Balancing Completed / Idle (0xDFE2)";
              } else if (last_routine_status_byte == 0x03) {
                last_routine_outcome = "Manual Cell Balancing Requested / Inhibited (0xDFE2)";
              } else if (last_routine_status_byte == 0x04) {
                last_routine_outcome = "Manual Cell Balancing Stopped (0xDFE2)";
              } else {
                last_routine_outcome = "Manual Cell Balancing Completed (0xDFE2)";
              }
            } else {
              last_routine_outcome = "Custom Routine Completed";
            }
            last_uds_nrc = 0;
            CustomRoutineStatemachine = COMPLETED_STATE;
            UserRequestCustomRoutine = false;
            timeSpentCustomRoutine = COMPLETED_STATE;
          }
        }

      } else if (UserRequestWriteDid) {
        if ((rx_frame.data.u8[0] == 0x06) && (rx_frame.data.u8[1] == 0x50) && (rx_frame.data.u8[2] == 0x03)) {
          WriteDidStatemachine = 2;
        }
        if ((rx_frame.data.u8[0] >= 0x03) && (rx_frame.data.u8[1] == 0x6E) &&
            (WriteDidQueueIndex < WriteDidQueueCount)) {
          uint16_t active_did = WriteDidQueue[WriteDidQueueIndex];
          uint8_t hi = (active_did >> 8) & 0xFF;
          uint8_t lo = active_did & 0xFF;
          if (rx_frame.data.u8[2] == hi && rx_frame.data.u8[3] == lo) {
            last_routine_id = active_did;
            last_routine_status_byte = 0x00;
            WriteDidQueueIndex++;
            if (WriteDidQueueIndex < WriteDidQueueCount) {
              last_routine_outcome = "Writing Next Contactor Counter...";
              timeSpentWriteDid = 0;
              WriteDidStatemachine = 2;
            } else {
              last_routine_outcome =
                  (WriteDidValue == 0) ? "Contactor Counter(s) Reset Completed" : "DID Write Completed";
              last_uds_nrc = 0;
              WriteDidStatemachine = COMPLETED_STATE;
              UserRequestWriteDid = false;
              timeSpentWriteDid = COMPLETED_STATE;
            }
          }
        }
      }
  }
}

uint16_t EcmpBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  switch (pid) {
    case PID_WELD_CHECK:
      pid_welding_detection = value;
      break;
    case PID_CONT_REASON_OPEN:
      pid_reason_open = value;
      break;
    case PID_CONTACTOR_STATUS:
      pid_contactor_status = value;
      break;
    case PID_NEG_CONT_CONTROL:
      pid_negative_contactor_control = value;
      break;
    case PID_NEG_CONT_STATUS:
      pid_negative_contactor_status = value;
      break;
    case PID_POS_CONT_CONTROL:
      pid_positive_contactor_control = value;
      break;
    case PID_POS_CONT_STATUS:
      pid_positive_contactor_status = value;
      break;
    case PID_CONTACTOR_NEGATIVE:
      pid_contactor_negative = value;
      break;
    case PID_CONTACTOR_POSITIVE:
      pid_contactor_positive = value;
      break;
    case PID_PRECHARGE_RELAY_CONTROL:
      pid_precharge_relay_control = value;
      break;
    case PID_PRECHARGE_RELAY_STATUS:
      pid_precharge_relay_status = value;
      break;
    case PID_RECHARGE_STATUS:
      pid_recharge_status = value;
      break;
    case PID_DELTA_TEMPERATURE:
      pid_delta_temperature = value;
      break;
    case PID_COLDEST_MODULE:
      pid_coldest_module = value;
      break;
    case PID_LOWEST_TEMPERATURE:
      pid_lowest_temperature = value - 40;
      break;
    case PID_AVERAGE_TEMPERATURE:
      pid_average_temperature = value - 40;
      break;
    case PID_HIGHEST_TEMPERATURE:
      pid_highest_temperature = value - 40;
      break;
    case PID_HOTTEST_MODULE:
      pid_hottest_module = value;
      break;
    case PID_AVG_CELL_VOLTAGE:
      pid_avg_cell_voltage = value;
      break;
    case PID_CURRENT:
      // Exact firmware scaling verified in FF0.hex @ 0x8019EC12: 1/64 A/bit = 15.625 mA/bit (125 / 8), offset +76800
      pid_current = -(((static_cast<int32_t>(value) - 76800) * 125) / 8);
      break;
    case PID_INSULATION_NEG:
      pid_insulation_res_neg = value;
      break;
    case PID_INSULATION_POS:
      pid_insulation_res_pos = value;
      break;
    case PID_MAX_CURRENT_10S:
      pid_max_current_10s = value;
      break;
    case PID_MAX_DISCHARGE_10S:
      pid_max_discharge_10s = value;
      break;
    case PID_MAX_DISCHARGE_30S:
      pid_max_discharge_30s = value;
      break;
    case PID_MAX_CHARGE_10S:
      pid_max_charge_10s = value;
      break;
    case PID_MAX_CHARGE_30S:
      pid_max_charge_30s = value;
      break;
    case PID_ENERGY_CAPACITY:
      pid_energy_capacity = value;
      break;
    case PID_HIGH_CELL_NUM:
      pid_highest_cell_voltage_num = value;
      break;
    case PID_LOW_CELL_NUM:
      pid_lowest_cell_voltage_num = value;
      break;
    case PID_SUM_OF_CELLS:
      pid_sum_of_cells = static_cast<uint16_t>((value * 5U + 4U) / 8U);
      break;
    case PID_CELL_MIN_CAPACITY:
      pid_cell_min_capacity = value;
      break;
    case PID_CELL_VOLTAGE_MEAS_STATUS:
      pid_cell_voltage_measurement_status = value;
      break;
    case PID_INSULATION_RES:
      pid_insulation_res = value;
      break;
    case PID_PACK_VOLTAGE:
      pid_pack_voltage = value;
      break;
    case PID_HIGH_CELL_VOLTAGE:
      pid_high_cell_voltage = value;
      break;
    case PID_ALL_CELL_VOLTAGES:
      break;
    case PID_LOW_CELL_VOLTAGE:
      pid_low_cell_voltage = value;
      break;
    case PID_BATTERY_ENERGY:
      pid_battery_energy = static_cast<uint16_t>(value);
      pid_battery_energy_valid = true;
      break;
    case PID_CELLBALANCE_STATUS:
      if (data && length > 0) {
        pid_cellbalance_status_len =
            (length > sizeof(pid_cellbalance_status)) ? static_cast<uint8_t>(sizeof(pid_cellbalance_status))
                                                      : static_cast<uint8_t>(length);
        memcpy(pid_cellbalance_status, data, pid_cellbalance_status_len);
      }
      break;
    case PID_CELLBALANCE_HWERR_MASK:
      break;
    case PID_CRASH_COUNTER:
      pid_crash_counter = value;
      break;
    case PID_WIRE_CRASH:
      pid_wire_crash = value;
      break;
    case PID_CAN_CRASH:
      pid_CAN_crash = value;
      break;
    case PID_HISTORY_DATA:
      break;
    case PID_LOWSOC_COUNTER:
      pid_lowsoc_counter = value;
      break;
    case PID_LAST_CAN_FAILURE_DETAIL:
      pid_last_can_failure_detail = value;
      break;
    case PID_HW_VERSION_NUM:
      if (length >= 17) {
        memcpy(pid_hw_version_num, data, 17);
        pid_hw_version_num[17] = '\0';
        pid_hw_version_valid = true;
      }
      break;
    case PID_SW_VERSION_NUM:
      if (length >= 17) {
        memcpy(pid_sw_version_num, data, 17);
        pid_sw_version_num[17] = '\0';
        pid_sw_version_valid = true;
      }
      break;
    case PID_FACTORY_MODE_CONTROL:
      pid_factory_mode_control = value;
      break;
    case PID_BATTERY_SERIAL:
      if (length >= 14) {
        memcpy(pid_battery_serial, data, 14);
        pid_battery_serial_valid = true;
      }
      break;
    case PID_ALL_CELL_SOH: {
      uint16_t num_cells = length / 2;
      if (num_cells > 108) {
        num_cells = 108;
      }
      if (num_cells == 0) {
        break;
      }
      uint16_t min_val = 0xFFFF;
      uint16_t max_val = 0;
      uint32_t sum = 0;
      for (uint16_t i = 0; i < num_cells; i++) {
        uint16_t v = (static_cast<uint16_t>(data[2 * i]) << 8) | data[2 * i + 1];
        cell_soh[i] = v;
        if (v < min_val) min_val = v;
        if (v > max_val) max_val = v;
        sum += v;
      }
      min_cell_soh = min_val;
      max_cell_soh = max_val;
      avg_cell_soh = static_cast<uint16_t>(sum / num_cells);
      cell_soh_valid = true;
      break;
    }
    case PID_AUX_FUSE_STATE:
      pid_aux_fuse_state = value;
      break;
    case PID_BATTERY_STATE:
      pid_battery_state = value;
      break;
    case PID_PRECHARGE_SHORT_CIRCUIT:
      pid_precharge_short_circuit = value;
      break;
    case PID_ESERVICE_PLUG_STATE:
      pid_eservice_plug_state = value;
      break;
    case PID_MAINFUSE_STATE:
      pid_mainfuse_state = value;
      break;
    case PID_MOST_CRITICAL_FAULT:
      pid_most_critical_fault = value;
      break;
    case PID_CURRENT_TIME:
      if (length >= 6) {
        memcpy(pid_current_time_bytes, data, 6);
        pid_current_time = (static_cast<uint64_t>(data[0]) << 40) | (static_cast<uint64_t>(data[1]) << 32) |
                           (static_cast<uint64_t>(data[2]) << 24) | (static_cast<uint64_t>(data[3]) << 16) |
                           (static_cast<uint64_t>(data[4]) << 8) | static_cast<uint64_t>(data[5]);
        pid_current_time_valid = true;
      }
      break;
    case PID_TIME_SENT_BY_CAR:
      pid_time_sent_by_car = value;
      break;
    case PID_12V:
      pid_12v = value;
      break;
    case PID_12V_ABNORMAL:
      pid_12v_abnormal = value;
      break;
    case PID_HVIL_IN_VOLTAGE:
      pid_hvil_in_voltage = value;
      break;
    case PID_HVIL_OUT_VOLTAGE:
      pid_hvil_out_voltage = value;
      break;
    case PID_HVIL_STATE:
      pid_hvil_state = value;
      break;
    case PID_BMS_STATE:
      pid_bms_state = value;
      break;
    case PID_VEHICLE_SPEED:
      pid_vehicle_speed = value;
      break;
    case PID_TIME_SPENT_OVER_55C:
      pid_time_spent_over_55c = value;
      break;
    case PID_CONTACTOR_CLOSING_COUNTER:
      pid_contactor_closing_counter = value;
      pid_contactor_closing_counter_valid = true;
      break;
    case PID_DATE_OF_MANUFACTURE:
      pid_date_of_manufacture = value;
      break;
    case PID_ODOMETER:
      pid_odometer_raw = value;
      pid_odometer_valid = true;
      if (!odometer_km_overridden) {
        odometer_km_552 = (value / 1024UL) & 0x00FFFFFFUL;
      }
      break;
    case PID_PACK_SOH_D4B0:
      pid_pack_soh_d4b0 = static_cast<uint16_t>(value);
      pid_pack_soh_d4b0_valid = true;
      break;
    case PID_PACK_SOH_D4B1:
      pid_pack_soh_d4b1 = static_cast<uint16_t>(value);
      pid_pack_soh_d4b1_valid = true;
      break;
    case PID_SOH_STATUS_D4B2:
      pid_soh_status_d4b2 = static_cast<uint8_t>(value);
      break;
    case PID_SOH_STATUS_D4B3:
      pid_soh_status_d4b3 = static_cast<uint8_t>(value);
      break;
    case PID_SOH_EXTENDED_D4B8:
      pid_soh_extended_d4b8 = value;
      pid_soh_extended_d4b8_valid = true;
      break;
    case PID_CAR_DISTANCE_D4CC:
      pid_car_distance_d4cc = value;
      pid_car_distance_d4cc_valid = true;
      break;
    case PID_CAR_COUNTER_D4CD:
      pid_car_counter_d4cd = value;
      pid_car_counter_d4cd_valid = true;
      break;
    case PID_CAR_COUNTER_D4CF:
      pid_car_counter_d4cf = value;
      pid_car_counter_d4cf_valid = true;
      break;
    case PID_LIFETIME_COUNTER_D417:
      pid_lifetime_counter_d417 = value;
      pid_lifetime_counter_d417_valid = true;
      break;
    case PID_LIFETIME_COUNTER_D418:
      pid_lifetime_counter_d418 = value;
      pid_lifetime_counter_d418_valid = true;
      break;
    case PID_ENERGY_EXT_D861:
      pid_energy_ext_d861 = static_cast<uint16_t>(value);
      pid_energy_ext_d861_valid = true;
      break;
    case PID_ENERGY_CFG_D862:
      pid_energy_cfg_d862 = static_cast<uint16_t>(value);
      pid_energy_cfg_d862_valid = true;
      break;
    case PID_ENERGY_CFG_D863:
      pid_energy_cfg_d863 = static_cast<uint16_t>(value);
      pid_energy_cfg_d863_valid = true;
      break;
    case PID_BMS_FLAG_D866:
      pid_bms_flag_d866 = static_cast<uint8_t>(value);
      break;
    case PID_BMS_FLAG_D867:
      pid_bms_flag_d867 = static_cast<uint8_t>(value);
      break;
    case PID_BMS_FLAG_D868:
      pid_bms_flag_d868 = static_cast<uint8_t>(value);
      break;
    case PID_CONTACTOR_MAIN_B_COUNTER_2:
      pid_contactor_main_b_counter_2 = value;
      pid_contactor_main_b_counter_2_valid = true;
      break;
    case PID_CONTACTOR_PRECHARGE_COUNTER_1:
      pid_contactor_precharge_counter_1 = value;
      pid_contactor_precharge_counter_1_valid = true;
      break;
    case PID_CONTACTOR_PRECHARGE_COUNTER_2:
      pid_contactor_precharge_counter_2 = value;
      pid_contactor_precharge_counter_2_valid = true;
      break;
    case PID_CONTACTOR_FC_B_COUNTER_1:
      pid_contactor_fc_b_counter_1 = value;
      pid_contactor_fc_b_counter_1_valid = true;
      break;
    case PID_CONTACTOR_FC_B_COUNTER_2:
      pid_contactor_fc_b_counter_2 = value;
      pid_contactor_fc_b_counter_2_valid = true;
      break;
    case PID_CONTACTOR_FC_A_COUNTER_1:
      pid_contactor_fc_a_counter_1 = value;
      pid_contactor_fc_a_counter_1_valid = true;
      break;
    case PID_CONTACTOR_FC_A_COUNTER_2:
      pid_contactor_fc_a_counter_2 = value;
      pid_contactor_fc_a_counter_2_valid = true;
      break;
    case PID_CONTACTOR_LIFE_STATUS:
      pid_contactor_life_status = static_cast<uint8_t>(value);
      break;
    case PID_CAPACITY_CFG_D410:
      pid_capacity_cfg_d410 = static_cast<uint16_t>(value);
      pid_capacity_cfg_d410_valid = true;
      break;
    case PID_HV_BUS_VOLTAGE_D433:
      pid_hv_bus_voltage_d433 = static_cast<uint16_t>(value);
      pid_hv_bus_voltage_d433_valid = true;
      break;
    case PID_HV_BUS_VOLTAGE_D434:
      pid_hv_bus_voltage_d434 = static_cast<uint16_t>(value);
      pid_hv_bus_voltage_d434_valid = true;
      break;
    case PID_HV_BUS_VOLTAGE_D435:
      pid_hv_bus_voltage_d435 = static_cast<uint16_t>(value);
      pid_hv_bus_voltage_d435_valid = true;
      break;
    case PID_HV_BUS_VOLTAGE_D436:
      pid_hv_bus_voltage_d436 = static_cast<uint16_t>(value);
      pid_hv_bus_voltage_d436_valid = true;
      break;
    case PID_HV_BUS_VOLTAGE_D437:
      pid_hv_bus_voltage_d437 = static_cast<uint16_t>(value);
      pid_hv_bus_voltage_d437_valid = true;
      break;
    case PID_HISTORY_COUNTER_D449:
      pid_history_counter_d449 = value;
      pid_history_counter_d449_valid = true;
      break;
    case PID_HISTORY_COUNTER_D44A:
      pid_history_counter_d44a = value;
      pid_history_counter_d44a_valid = true;
      break;
    case PID_FC_POS_CONT_STATUS:
      pid_fc_pos_cont_status = static_cast<uint8_t>(value);
      break;
    case PID_FC_NEG_CONT_STATUS:
      pid_fc_neg_cont_status = static_cast<uint8_t>(value);
      break;
    case PID_HISTORY_COUNTER_D45F:
      pid_history_counter_d45f = value;
      pid_history_counter_d45f_valid = true;
      break;
    case PID_HISTORY_COUNTER_D462:
      pid_history_counter_d462 = value;
      pid_history_counter_d462_valid = true;
      break;
    case PID_HISTORY_COUNTER_D463:
      pid_history_counter_d463 = value;
      pid_history_counter_d463_valid = true;
      break;
    case PID_HISTORY_COUNTER_D464:
      pid_history_counter_d464 = value;
      pid_history_counter_d464_valid = true;
      break;
    case PID_AUX_VOLTAGE_D472:
      pid_aux_voltage_d472 = static_cast<uint16_t>(value);
      pid_aux_voltage_d472_valid = true;
      break;
    case PID_INSULATION_MONITOR_STATE:
      pid_insulation_monitor_state = static_cast<uint8_t>(value);
      break;
    case PID_CELL_SOH_FLAGS_D4B6:
      if (data && length >= 27) {
        memcpy(pid_cell_soh_flags_d4b6, data, 27);
        pid_cell_soh_flags_d4b6_valid = true;
      }
      break;
    case PID_CELL_HEALTH_D4B7:
      if (data && length >= 54) {
        memcpy(pid_cell_health_d4b7, data, 54);
        pid_cell_health_d4b7_valid = true;
      }
      break;
    case PID_ECU_REF_F080:
      if (data && length > 0) {
        uint16_t n = length > sizeof(pid_ecu_ref_f080) ? static_cast<uint16_t>(sizeof(pid_ecu_ref_f080)) : length;
        memcpy(pid_ecu_ref_f080, data, n);
        pid_ecu_ref_f080_len = static_cast<uint8_t>(n);
      }
      break;
    case PID_ECU_CAL_REF_F08F:
      if (data && length > 0) {
        uint16_t n =
            length > sizeof(pid_ecu_cal_ref_f08f) ? static_cast<uint16_t>(sizeof(pid_ecu_cal_ref_f08f)) : length;
        memcpy(pid_ecu_cal_ref_f08f, data, n);
        pid_ecu_cal_ref_f08f_len = static_cast<uint8_t>(n);
      }
      break;
    case PID_ECU_TRACE_F0FE:
      if (data && length > 0) {
        uint16_t n = length > sizeof(pid_ecu_trace_f0fe) ? static_cast<uint16_t>(sizeof(pid_ecu_trace_f0fe)) : length;
        memcpy(pid_ecu_trace_f0fe, data, n);
        pid_ecu_trace_f0fe_len = static_cast<uint8_t>(n);
      }
      break;
    case PID_BOOT_SW_ID_F180:
      if (data && length > 0) {
        uint16_t n =
            length > sizeof(pid_boot_sw_id_f180) ? static_cast<uint16_t>(sizeof(pid_boot_sw_id_f180)) : length;
        memcpy(pid_boot_sw_id_f180, data, n);
        pid_boot_sw_id_f180_len = static_cast<uint8_t>(n);
      }
      break;
    case PID_ACTIVE_DIAG_SESSION:
      pid_active_diag_session = static_cast<uint8_t>(value);
      if (imd_override_active && pid_active_diag_session == 0x01) {
        // DCM S3Server timeout or external session reset dropped us to Default Session -> 0x8019DAB2 re-enabled IMD!
        imd_override_active = false;
        imd_session_lost = true;
        tester_present_ticks = 0;
        pid_insulation_monitor_state = NOT_SAMPLED_YET;
        last_routine_id = 0xDFE1;
        last_routine_outcome = "WARNING: Diag Session Dropped (0x01) - IMD Re-Enabled!";
#ifdef AUTO_DISABLE_ISOLATION_ECMP
        auto_isolation_disabled_done = false;
        auto_isolation_retry_count = 0;
        auto_isolation_retry_cooldown = 0;
        if (battery_MainConnectorState != 0) {
          // Do not open closed contactors under load; auto-disable will re-arm once in Standby.
          auto_isolation_boot_hold_ticks = AUTO_ISOLATION_BOOT_HOLD_MAX_TICKS;
        }
#endif
      }
      break;
    case PID_ECU_SERIAL_F18C:
      if (data && length > 0) {
        uint16_t n =
            length > sizeof(pid_ecu_serial_f18c) ? static_cast<uint16_t>(sizeof(pid_ecu_serial_f18c)) : length;
        memcpy(pid_ecu_serial_f18c, data, n);
        pid_ecu_serial_f18c_len = static_cast<uint8_t>(n);
      }
      break;
    default:
      break;
  }

  // Detour to PID_CURRENT every other scan
  if (pid != PID_CURRENT) {
    return PID_CURRENT;
  }

  return 0;  // Continue scanning
}

uint8_t checksum_calc(uint8_t counter, CAN_frame rx_frame) {
  int sum = ((rx_frame.ID >> 8) & 0xF) + ((rx_frame.ID >> 4) & 0xF) + (rx_frame.ID & 0xF);
  sum += (rx_frame.data.u8[0] >> 4) + (rx_frame.data.u8[0] & 0xF);
  sum += (rx_frame.data.u8[1] >> 4) + (rx_frame.data.u8[1] & 0xF);
  sum += (rx_frame.data.u8[2] >> 4) + (rx_frame.data.u8[2] & 0xF);
  sum += (rx_frame.data.u8[3] >> 4) + (rx_frame.data.u8[3] & 0xF);
  sum += (rx_frame.data.u8[4] >> 4) + (rx_frame.data.u8[4] & 0xF);
  sum += (rx_frame.data.u8[5] >> 4) + (rx_frame.data.u8[5] & 0xF);
  sum += (rx_frame.data.u8[6] >> 4) + (rx_frame.data.u8[6] & 0xF);
  sum += (counter);
  return (0xF - sum) & 0xF;
}

void EcmpBattery::transmit_can(unsigned long currentMillis) {

  if (UserRequestContactorReset || UserRequestCollisionReset || UserRequestIsolationReset ||
      UserRequestDisableIsolation || UserRequestFactoryMode || UserRequestCustomRoutine || UserRequestWriteDid) {
    // Active UDS routine state machine owns 0x6B4/0x694
  } else {
    transmit_uds_can(currentMillis);
  }

  // Send 250ms diagnostic CAN Messages
  if (currentMillis - previousMillis250 >= INTERVAL_250_MS) {
    previousMillis250 = currentMillis;

    if (datalayer_battery->status.CAN_battery_still_alive == 0) {
      imd_override_active = false;
      imd_session_lost = false;
      tester_present_ticks = 0;
      pid_insulation_monitor_state = NOT_SAMPLED_YET;
      pid_active_diag_session = NOT_SAMPLED_YET;
      last_dfe1_result_status = NOT_SAMPLED_YET;
    }

    // Keep Extended Diagnostic Session alive while 0xDFE1 Start+Stop IMD override is latched.
    // DCM S3Server timeout is 5.00s (0x801BE070 = 500 x 10ms); sending functional 0x3E 0x80 on 0x7FF
    // every 2.0s resets S3Server with zero 0x694 response and zero interference with 0x6B4 ISO-TP traffic.
    if (!MysteryVan && imd_override_active && datalayer_battery->status.CAN_battery_still_alive > 0) {
      tester_present_ticks++;
      if (tester_present_ticks >= 8) {
        tester_present_ticks = 0;
        transmit_can_frame(&ECMP_TESTER_PRESENT_FUNC);
      }
    } else {
      tester_present_ticks = 0;
    }

#ifdef AUTO_DISABLE_ISOLATION_ECMP
    // Hold BMS briefly in Standby (contactors open, 0xD866=0) on boot/reconnect, lock IMD OFF via
    // 0x10 0x03 -> 0x31 0x01 0xDFE1 -> 0x31 0x02 0xDFE1 + 0x7FF keep-alive, then release into Drive mode.
    if (datalayer_battery->status.CAN_battery_still_alive == 0) {
      bms_can_rx_seen = false;
      auto_isolation_disabled_done = false;
      auto_isolation_aborted_permanent_nrc = false;
      auto_isolation_retry_cooldown = 0;
      auto_isolation_retry_count = 0;
      auto_isolation_boot_hold_ticks = 0;
    } else if (!MysteryVan && bms_can_rx_seen) {
      if (!auto_isolation_disabled_done && !auto_isolation_aborted_permanent_nrc &&
          auto_isolation_boot_hold_ticks < AUTO_ISOLATION_BOOT_HOLD_MAX_TICKS) {
        auto_isolation_boot_hold_ticks++;
      }
      // Give Standby CAN frames (0x0F0/0x27A/0x3D0) ~1.0s to settle (or up to 4.0s during boot hold if still opening).
      // After boot hold expires, only re-arm automatically when contactors are already open (Standby) so we never
      // spam NRC 0x22 in Drive mode or slam closed contactors open under load.
      bool ready_for_dfe1 =
          (battery_MainConnectorState == 0 && (auto_isolation_boot_hold_ticks >= 4 || UserRequestStandbyHold)) ||
          (is_auto_isolation_boot_hold_active() && auto_isolation_boot_hold_ticks >= 16);
      if (ready_for_dfe1 && !auto_isolation_disabled_done && !auto_isolation_aborted_permanent_nrc &&
          !UserRequestContactorReset && !UserRequestCollisionReset && !UserRequestIsolationReset &&
          !UserRequestDisableIsolation && !UserRequestFactoryMode && !UserRequestCustomRoutine &&
          !UserRequestWriteDid) {
        if (auto_isolation_retry_cooldown > 0) {
          auto_isolation_retry_cooldown--;
        } else if (auto_isolation_retry_count < AUTO_ISOLATION_MAX_RETRIES) {
          last_routine_id = 0xDFE1;
          last_routine_outcome = "Auto-Disabling Isolation (0xDFE1)...";
          disable_isolation_monitoring();
        }
      }
    }
#endif

    if (UserRequestContactorReset) {
      if (ContactorResetStatemachine == 0) {
        on_diag_session_reset_sent();
        transmit_can_frame(&ECMP_DIAG_START);
        ContactorResetStatemachine = 1;
      }
      if (ContactorResetStatemachine == 2) {
        transmit_can_frame(&ECMP_CONTACTOR_RESET_START);
        ContactorResetStatemachine = 3;
      }
      if (ContactorResetStatemachine == 4) {
        transmit_can_frame(&ECMP_CONTACTOR_RESET_PROGRESS);
        ContactorResetStatemachine = 5;
      }

      timeSpentContactorReset++;
      if (timeSpentContactorReset > 40) {
        last_routine_id = 0xDD35;
        last_routine_outcome = "Contactor Reset Timed Out";
        UserRequestContactorReset = false;
        ContactorResetStatemachine = COMPLETED_STATE;
        timeSpentContactorReset = COMPLETED_STATE;
      }

    } else if (UserRequestCollisionReset) {
      if (CollisionResetStatemachine == 0) {
        on_diag_session_reset_sent();
        transmit_can_frame(&ECMP_DIAG_START);
        CollisionResetStatemachine = 1;
      }
      if (CollisionResetStatemachine == 2) {
        transmit_can_frame(&ECMP_COLLISION_RESET_START);
        CollisionResetStatemachine = 3;
      }
      if (CollisionResetStatemachine == 4) {
        transmit_can_frame(&ECMP_COLLISION_RESET_PROGRESS);
        CollisionResetStatemachine = 5;
      }

      timeSpentCollisionReset++;
      if (timeSpentCollisionReset > 40) {
        last_routine_id = 0xDF60;
        last_routine_outcome = "Collision Reset Timed Out";
        UserRequestCollisionReset = false;
        CollisionResetStatemachine = COMPLETED_STATE;
        timeSpentCollisionReset = COMPLETED_STATE;
      }

    } else if (UserRequestIsolationReset) {
      if (IsolationResetStatemachine == 0) {
        on_diag_session_reset_sent();
        transmit_can_frame(&ECMP_DIAG_START);
        IsolationResetStatemachine = 1;
      }
      if (IsolationResetStatemachine == 2) {
        transmit_can_frame(&ECMP_ISOLATION_RESET_START);
        IsolationResetStatemachine = 3;
      }
      if (IsolationResetStatemachine == 4) {
        transmit_can_frame(&ECMP_ISOLATION_RESET_PROGRESS);
        IsolationResetStatemachine = 5;
      }

      timeSpentIsolationReset++;
      if (timeSpentIsolationReset > 40) {
        if (countIsolationReset < 4) {
          countIsolationReset++;
          IsolationResetStatemachine = 0;
        } else {
          last_routine_id = 0xDF46;
          last_routine_outcome = "Isolation Reset Timed Out";
          UserRequestIsolationReset = false;
          IsolationResetStatemachine = COMPLETED_STATE;
          timeSpentIsolationReset = COMPLETED_STATE;
          countIsolationReset = 0;
        }
      }

    } else if (UserRequestDisableIsolation) {
      if (DisableIsolationStatemachine == 0) {
        if (IsolationTargetDisable) {
          imd_override_active = false;
          tester_present_ticks = 0;
          transmit_can_frame(&ECMP_DIAG_START);
        } else {
          transmit_can_frame(&ECMP_DIAG_DEFAULT);
        }
        DisableIsolationStatemachine = 1;
      }
      if (DisableIsolationStatemachine == 2) {
        transmit_can_frame(&ECMP_DISABLE_ISOLATION_START);
        DisableIsolationStatemachine = 3;
      }
      if (DisableIsolationStatemachine == 4) {
        transmit_can_frame(&ECMP_DISABLE_ISOLATION_STOP);
        DisableIsolationStatemachine = 5;
      }

      timeSpentDisableIsolation++;
      if (timeSpentDisableIsolation > 40) {
        last_routine_id = 0xDFE1;
        last_routine_outcome = IsolationTargetDisable ? "Disable Isolation Timed Out" : "Re-Enable Isolation Timed Out";
        UserRequestDisableIsolation = false;
        DisableIsolationStatemachine = COMPLETED_STATE;
        timeSpentDisableIsolation = COMPLETED_STATE;
#ifdef AUTO_DISABLE_ISOLATION_ECMP
        if (IsolationTargetDisable && !auto_isolation_disabled_done) {
          if (auto_isolation_retry_count < AUTO_ISOLATION_MAX_RETRIES) {
            auto_isolation_retry_count++;
          }
          auto_isolation_retry_cooldown = 4;  // Retry after 1s (4 x 250ms)
        }
#endif
      }

    } else if (UserRequestFactoryMode) {
      if (FactoryModeStatemachine == 0) {
        on_diag_session_reset_sent();
        transmit_can_frame(&ECMP_DIAG_START);
        FactoryModeStatemachine = 1;
      }
      if (FactoryModeStatemachine == 2) {
        if (FactoryModeTargetEnable) {
          transmit_can_frame(&ECMP_FACTORY_MODE_ACTIVATION);
        } else {
          transmit_can_frame(&ECMP_FACTORY_MODE_DEACTIVATION);
        }
        FactoryModeStatemachine = 3;
      }

      timeSpentFactoryMode++;
      if (timeSpentFactoryMode > 40) {
        last_routine_id = 0xD900;
        last_routine_outcome = "Factory Mode Write Timed Out";
        UserRequestFactoryMode = false;
        FactoryModeStatemachine = COMPLETED_STATE;
        timeSpentFactoryMode = COMPLETED_STATE;
      }

    } else if (UserRequestCustomRoutine) {
      if (CustomRoutineStatemachine == 0) {
        on_diag_session_reset_sent();
        transmit_can_frame(&ECMP_DIAG_START);
        CustomRoutineStatemachine = 1;
      }
      if (CustomRoutineStatemachine == 2) {
        uint8_t hi = (CustomRoutineId >> 8) & 0xFF;
        uint8_t lo = CustomRoutineId & 0xFF;
        if (CustomRoutineArgLen <= 3) {
          ECMP_CUSTOM_ROUTINE_REQ.DLC = static_cast<uint8_t>(5 + CustomRoutineArgLen);
          ECMP_CUSTOM_ROUTINE_REQ.data.u8[0] = static_cast<uint8_t>(0x04 + CustomRoutineArgLen);
          ECMP_CUSTOM_ROUTINE_REQ.data.u8[1] = 0x31;
          ECMP_CUSTOM_ROUTINE_REQ.data.u8[2] = CustomRoutineSubfunction;
          ECMP_CUSTOM_ROUTINE_REQ.data.u8[3] = hi;
          ECMP_CUSTOM_ROUTINE_REQ.data.u8[4] = lo;
          for (uint8_t i = 0; i < 3; i++) {
            ECMP_CUSTOM_ROUTINE_REQ.data.u8[5 + i] = (i < CustomRoutineArgLen) ? CustomRoutineArgs[i] : 0x00;
          }
          transmit_can_frame(&ECMP_CUSTOM_ROUTINE_REQ);
          CustomRoutineStatemachine = 3;
        } else {
          // 4-byte payload (8-byte UDS PDU, e.g. 0xDFE2 Start) requires 2-frame ISO-TP FF + CF
          ECMP_CUSTOM_ROUTINE_REQ.DLC = 8;
          ECMP_CUSTOM_ROUTINE_REQ.data = {0x10, 0x08, 0x31, CustomRoutineSubfunction, hi, lo, CustomRoutineArgs[0],
                                          CustomRoutineArgs[1]};
          ECMP_CUSTOM_ROUTINE_CF.DLC = 8;
          ECMP_CUSTOM_ROUTINE_CF.data = {0x21, CustomRoutineArgs[2], CustomRoutineArgs[3], 0x00, 0x00, 0x00, 0x00,
                                         0x00};
          transmit_can_frame(&ECMP_CUSTOM_ROUTINE_REQ);
          CustomRoutineStatemachine = 6;  // Wait for ISO-TP Flow Control (0x30) from BMS
        }
      }
      if (CustomRoutineStatemachine == 4) {
        ECMP_CUSTOM_ROUTINE_REQ.DLC = 5;
        ECMP_CUSTOM_ROUTINE_REQ.data.u8[0] = 0x04;
        ECMP_CUSTOM_ROUTINE_REQ.data.u8[1] = 0x31;
        ECMP_CUSTOM_ROUTINE_REQ.data.u8[2] = 0x03;
        ECMP_CUSTOM_ROUTINE_REQ.data.u8[3] = (CustomRoutineId >> 8) & 0xFF;
        ECMP_CUSTOM_ROUTINE_REQ.data.u8[4] = CustomRoutineId & 0xFF;
        transmit_can_frame(&ECMP_CUSTOM_ROUTINE_REQ);
        CustomRoutineStatemachine = 5;
      }

      timeSpentCustomRoutine++;
      if (timeSpentCustomRoutine > 40) {
        last_routine_id = CustomRoutineId;
        last_routine_outcome = "Custom Routine Timed Out";
        UserRequestCustomRoutine = false;
        CustomRoutineStatemachine = COMPLETED_STATE;
        timeSpentCustomRoutine = COMPLETED_STATE;
      }

    } else if (UserRequestWriteDid) {
      if (WriteDidStatemachine == 0) {
        on_diag_session_reset_sent();
        transmit_can_frame(&ECMP_DIAG_START);
        WriteDidStatemachine = 1;
      }
      if (WriteDidStatemachine == 2 && WriteDidQueueIndex < WriteDidQueueCount) {
        uint16_t active_did = WriteDidQueue[WriteDidQueueIndex];
        ECMP_WRITE_DID_U32_REQ.DLC = 8;
        ECMP_WRITE_DID_U32_REQ.data = {0x07,
                                       0x2E,
                                       static_cast<uint8_t>((active_did >> 8) & 0xFF),
                                       static_cast<uint8_t>(active_did & 0xFF),
                                       static_cast<uint8_t>((WriteDidValue >> 24) & 0xFF),
                                       static_cast<uint8_t>((WriteDidValue >> 16) & 0xFF),
                                       static_cast<uint8_t>((WriteDidValue >> 8) & 0xFF),
                                       static_cast<uint8_t>(WriteDidValue & 0xFF)};
        transmit_can_frame(&ECMP_WRITE_DID_U32_REQ);
        WriteDidStatemachine = 3;
      }

      timeSpentWriteDid++;
      if (timeSpentWriteDid > 40) {
        last_routine_id = (WriteDidQueueIndex < WriteDidQueueCount) ? WriteDidQueue[WriteDidQueueIndex] : 0;
        last_routine_outcome = "DID Write Timed Out";
        UserRequestWriteDid = false;
        WriteDidStatemachine = COMPLETED_STATE;
        timeSpentWriteDid = COMPLETED_STATE;
      }
    }
  }

  // Hold contactors open (Standby) on system FAULT, manual Standby Mode button, or brief boot hold while disabling IMD
  const bool hold_open_contactors = (datalayer.system.status.system_status == FAULT) || is_standby_hold_active();

  // Send 10ms periodic CAN Message simulating the car still being attached
  if (currentMillis - previousMillis10 >= INTERVAL_10_MS) {
    previousMillis10 = currentMillis;

    counter_10ms = (counter_10ms + 1) % 16;

    if (hold_open_contactors) {
      ECMP_0F2.data = {0x7D, 0x00, 0x4E, 0x20, 0x00, 0x00, 0x60, 0x0D};
      ECMP_17B.data = {0x00, 0x00, 0x00, 0x7E, 0x78, 0x00, 0x00, 0x0F};
      ECMP_110.data.u8[6] = 0x87;
      ECMP_110.data.u8[7] = 0x05;
    } else {
      ECMP_0F2.data = {0x7D, 0x00, 0x4E, 0x20, 0x00, 0x00, 0x90, 0x0D};
      ECMP_110.data.u8[6] = 0x4E;
      ECMP_110.data.u8[7] = 0x20;
      ECMP_17B.data = {0x00, 0x00, 0x00, 0x7F, 0x98, 0x00, 0x00, 0x0F};
    }

    ECMP_0F2.data.u8[7] = counter_10ms << 4 | checksum_calc(counter_10ms, ECMP_0F2);
    ECMP_17B.data.u8[7] = counter_10ms << 4 | checksum_calc(counter_10ms, ECMP_17B);
    ECMP_112.data.u8[7] = counter_10ms << 4 | checksum_calc(counter_10ms, ECMP_112);

    transmit_can_frame(&ECMP_112);  //MCU1_112
    transmit_can_frame(&ECMP_0C5);  //DC2_0C5
    transmit_can_frame(&ECMP_17B);  //VCU_PCANInfo_17B
    transmit_can_frame(&ECMP_0F2);  //CtrlMCU1_0F2
#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
    transmit_can_frame(&ECMP_111);
    transmit_can_frame(&ECMP_110);
    // 0x114 is a BMS TX frame in CATL-BMU_CTE1 EMC00 CanIf table — disabled to prevent bus contention.
    // transmit_can_frame(&ECMP_114);
#endif
  }

  // Send 20ms periodic CAN Message
  if (currentMillis - previousMillis20 >= INTERVAL_20_MS) {
    previousMillis20 = currentMillis;

    if (hold_open_contactors) {
      ECMP_0F0.data.u8[1] = 0x00;
    } else {
      ECMP_0F0.data.u8[1] = 0x20;
    }

    counter_20ms = (counter_20ms + 1) % 16;
    ECMP_0F0.data.u8[7] = counter_20ms << 4 | checksum_calc(counter_20ms, ECMP_0F0);
    transmit_can_frame(&ECMP_0F0);  //VCU2_0F0
  }

  // Send 50ms periodic CAN Message
  if (currentMillis - previousMillis50 >= INTERVAL_50_MS) {
    previousMillis50 = currentMillis;

    if (hold_open_contactors) {
      ECMP_27A.data = {0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    } else {
      ECMP_27A.data = {0x4F, 0x58, 0x00, 0x02, 0x24, 0x00, 0x00, 0x00};
    }
    transmit_can_frame(&ECMP_230);  //OBC3_230
    transmit_can_frame(&ECMP_27A);  //VCU_BSI_Wakeup_27A
  }

  // Send 100ms periodic CAN Message
  if (currentMillis - previousMillis100 >= INTERVAL_100_MS) {
    previousMillis100 = currentMillis;

    counter_100ms = (counter_100ms + 1) % 16;
    counter_010 = (counter_010 + 1) % 8;

    if (hold_open_contactors) {
#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
      ECMP_31E.data.u8[0] = 0x48;
      ECMP_351.data = {0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x0E};
      ECMP_372.data = {0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      ECMP_383.data.u8[0] = 0x00;
#endif
      ECMP_345.data = {0x45, 0x57, 0x00, 0x04, 0x00, 0x00, 0x06, 0x31};
      ECMP_3A2.data = {0x03, 0xE8, 0x00, 0x00, 0x81, 0x00, 0x08, 0x02};
      ECMP_3A3.data = {0x4A, 0x4A, 0x40, 0x00, 0x00, 0x08, 0x00, 0x0F};
      data_345_content[0] = 0x04;
      data_345_content[1] = 0xF5;
      data_345_content[2] = 0xE6;
      data_345_content[3] = 0xD7;
      data_345_content[4] = 0xC8;
      data_345_content[5] = 0xB9;
      data_345_content[6] = 0xAA;
      data_345_content[7] = 0x9B;
      data_345_content[8] = 0x8C;
      data_345_content[9] = 0x7D;
      data_345_content[10] = 0x6E;
      data_345_content[11] = 0x5F;
      data_345_content[12] = 0x40;
      data_345_content[13] = 0x31;
      data_345_content[14] = 0x22;
      data_345_content[15] = 0x13;
      data_3A2_CRC[0] = 0x0C;
      data_3A2_CRC[1] = 0x1B;
      data_3A2_CRC[2] = 0x2A;
      data_3A2_CRC[3] = 0x39;
      data_3A2_CRC[4] = 0x48;
      data_3A2_CRC[5] = 0x57;
      data_3A2_CRC[6] = 0x66;
      data_3A2_CRC[7] = 0x75;
      data_3A2_CRC[8] = 0x84;
      data_3A2_CRC[9] = 0x93;
      data_3A2_CRC[10] = 0xA2;
      data_3A2_CRC[11] = 0xB1;
      data_3A2_CRC[12] = 0xC0;
      data_3A2_CRC[13] = 0xDF;
      data_3A2_CRC[14] = 0xEE;
      data_3A2_CRC[15] = 0xFD;
    } else {
#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
      ECMP_31E.data.u8[0] = 0x50;
      ECMP_351.data = {0x00, 0x00, 0x00, 0x00, 0x0E, 0xA0, 0x00, 0xE0};
      ECMP_372.data = {0x9A, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      ECMP_383.data.u8[0] = 0x40;
#endif
      ECMP_345.data = {0x45, 0x52, 0x00, 0x04, 0xDD, 0x00, 0x02, 0x30};
      ECMP_3A2.data = {0x01, 0x68, 0x00, 0x00, 0x81, 0x00, 0x08, 0x02};
      ECMP_3A3.data = {0x49, 0x49, 0x40, 0x00, 0xDD, 0x08, 0x00, 0x0F};
      data_345_content[0] = 0x00;
      data_345_content[1] = 0xF1;
      data_345_content[2] = 0xE2;
      data_345_content[3] = 0xD3;
      data_345_content[4] = 0xC4;
      data_345_content[5] = 0xB5;
      data_345_content[6] = 0xA6;
      data_345_content[7] = 0x97;
      data_345_content[8] = 0x88;
      data_345_content[9] = 0x79;
      data_345_content[10] = 0x6A;
      data_345_content[11] = 0x5B;
      data_345_content[12] = 0x4C;
      data_345_content[13] = 0x3D;
      data_345_content[14] = 0x2E;
      data_345_content[15] = 0x1F;
      data_3A2_CRC[0] = 0x06;
      data_3A2_CRC[1] = 0x15;
      data_3A2_CRC[2] = 0x24;
      data_3A2_CRC[3] = 0x33;
      data_3A2_CRC[4] = 0x42;
      data_3A2_CRC[5] = 0x51;
      data_3A2_CRC[6] = 0x60;
      data_3A2_CRC[7] = 0x7F;
      data_3A2_CRC[8] = 0x8E;
      data_3A2_CRC[9] = 0x9D;
      data_3A2_CRC[10] = 0xAC;
      data_3A2_CRC[11] = 0xBB;
      data_3A2_CRC[12] = 0xCA;
      data_3A2_CRC[13] = 0xD9;
      data_3A2_CRC[14] = 0xE8;
      data_3A2_CRC[15] = 0xF7;
    }

    ECMP_3A2.data.u8[6] = data_3A2_CRC[counter_100ms];
    ECMP_3A3.data.u8[7] = counter_100ms << 4 | checksum_calc(counter_100ms, ECMP_3A3);
    ECMP_010.data.u8[0] = data_010_CRC[counter_010];
    ECMP_345.data.u8[3] = (uint8_t)((data_345_content[counter_100ms] & 0xF0) | 0x4);
    ECMP_345.data.u8[7] = (uint8_t)(0x3 << 4 | (data_345_content[counter_100ms] & 0x0F));
    ECMP_3D0.data.u8[7] = counter_100ms << 4 | checksum_calc(counter_100ms, ECMP_3D0);

    if (hold_open_contactors) {
      transmit_can_frame(&ECMP_3D0);
    }
    transmit_can_frame(&ECMP_382);
    transmit_can_frame(&ECMP_345);
    transmit_can_frame(&ECMP_3A2);
    transmit_can_frame(&ECMP_3A3);
    transmit_can_frame(&ECMP_010);
#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
    ECMP_31E.data.u8[7] = counter_100ms << 4 | checksum_calc(counter_100ms, ECMP_31E);
    ECMP_351.data.u8[7] = counter_100ms << 4 | checksum_calc(counter_100ms, ECMP_351);
    ECMP_31D.data.u8[7] = counter_100ms << 4 | checksum_calc(counter_100ms, ECMP_31D);
    transmit_can_frame(&ECMP_31E);
    transmit_can_frame(&ECMP_383);
    transmit_can_frame(&ECMP_0A6);
    transmit_can_frame(&ECMP_37F);
    transmit_can_frame(&ECMP_372);
    transmit_can_frame(&ECMP_351);
    transmit_can_frame(&ECMP_31D);
#endif
  }

  // Send 500ms periodic CAN Message
  if (currentMillis - previousMillis500 >= INTERVAL_500_MS) {
    previousMillis500 = currentMillis;
#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
    transmit_can_frame(&ECMP_0AE);
#endif
  }

  // Send 1s CAN Message
  if (currentMillis - previousMillis1000 >= INTERVAL_1_S) {
    previousMillis1000 = currentMillis;

    // 0x552 tracks master time (bytes 0-3, 0.1 s/tick), odometer distance in km (bytes 4-6), temporal reset counter (byte 7)
    ticks_552 = (ticks_552 + 10);
    ECMP_552.data.u8[0] = ((ticks_552 & 0xFF000000) >> 24);
    ECMP_552.data.u8[1] = ((ticks_552 & 0x00FF0000) >> 16);
    ECMP_552.data.u8[2] = ((ticks_552 & 0x0000FF00) >> 8);
    ECMP_552.data.u8[3] = (ticks_552 & 0x000000FF);
    ECMP_552.data.u8[4] = ((odometer_km_552 & 0x00FF0000) >> 16);
    ECMP_552.data.u8[5] = ((odometer_km_552 & 0x0000FF00) >> 8);
    ECMP_552.data.u8[6] = (odometer_km_552 & 0x000000FF);

    transmit_can_frame(&ECMP_439);
    transmit_can_frame(&ECMP_552);
#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
    if (datalayer.battery.status.bms_status == FAULT) {
      ECMP_486.data.u8[0] = 0x80;
      ECMP_794.data.u8[0] = 0xB8;
    } else {
      ECMP_486.data.u8[0] = 0x00;
      ECMP_794.data.u8[0] = 0x38;
    }
    transmit_can_frame(&ECMP_486);
    transmit_can_frame(&ECMP_041);
    transmit_can_frame(&ECMP_786);
    transmit_can_frame(&ECMP_591);
    // 0x794 is a BMS TX frame in CATL-BMU_CTE1 EMC00 CanIf table — disabled to prevent bus contention.
    // transmit_can_frame(&ECMP_794);
#endif
  }

  // Send 5s periodic CAN Message
  if (currentMillis - previousMillis5000 >= INTERVAL_5_S) {
    previousMillis5000 = currentMillis;
#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
    transmit_can_frame(&ECMP_55F);
#endif
  }
}

void EcmpBattery::setup(void) {
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';
  datalayer_battery->info.number_of_cells = 108;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_DV;
  datalayer.system.status.battery_allows_contactor_closing = true;

  // UDS: send requests to 0x6B4, accept replies from the BMS on 0x694
  setup_uds(0x6B4, 0x694);
  static const uint16_t pid_scan_list[] = {
      //PID_CURRENT is sampled every other time, so we can get a fast update rate on it
      PID_INSULATION_MONITOR_STATE,
      PID_ACTIVE_DIAG_SESSION,
      PID_WELD_CHECK,
      PID_CONT_REASON_OPEN,
      PID_CONTACTOR_STATUS,
      PID_NEG_CONT_CONTROL,
      PID_NEG_CONT_STATUS,
      PID_POS_CONT_CONTROL,
      PID_POS_CONT_STATUS,
      PID_CONTACTOR_NEGATIVE,
      PID_CONTACTOR_POSITIVE,
      PID_PRECHARGE_RELAY_CONTROL,
      PID_PRECHARGE_RELAY_STATUS,
      PID_RECHARGE_STATUS,
      PID_DELTA_TEMPERATURE,
      PID_COLDEST_MODULE,
      PID_LOWEST_TEMPERATURE,
      PID_AVERAGE_TEMPERATURE,
      PID_HIGHEST_TEMPERATURE,
      PID_HOTTEST_MODULE,
      PID_AVG_CELL_VOLTAGE,
      PID_INSULATION_NEG,
      PID_INSULATION_POS,
      PID_MAX_CURRENT_10S,
      PID_MAX_DISCHARGE_10S,
      PID_MAX_DISCHARGE_30S,
      PID_MAX_CHARGE_10S,
      PID_MAX_CHARGE_30S,
      PID_ENERGY_CAPACITY,
      PID_HIGH_CELL_NUM,
      PID_LOW_CELL_NUM,
      PID_SUM_OF_CELLS,
      PID_CELL_MIN_CAPACITY,
      PID_CELL_VOLTAGE_MEAS_STATUS,
      PID_INSULATION_RES,
      PID_PACK_VOLTAGE,
      PID_HIGH_CELL_VOLTAGE,
      PID_LOW_CELL_VOLTAGE,
      PID_BATTERY_ENERGY,
      PID_CELLBALANCE_STATUS,
      PID_CELLBALANCE_HWERR_MASK,
      PID_CRASH_COUNTER,
      PID_WIRE_CRASH,
      PID_CAN_CRASH,
      PID_LOWSOC_COUNTER,
      PID_LAST_CAN_FAILURE_DETAIL,
      PID_HW_VERSION_NUM,
      PID_SW_VERSION_NUM,
      PID_FACTORY_MODE_CONTROL,
      PID_BATTERY_SERIAL,
      PID_ALL_CELL_SOH,
      PID_AUX_FUSE_STATE,
      PID_BATTERY_STATE,
      PID_PRECHARGE_SHORT_CIRCUIT,
      PID_ESERVICE_PLUG_STATE,
      PID_MAINFUSE_STATE,
      PID_MOST_CRITICAL_FAULT,
      PID_CURRENT_TIME,
      PID_TIME_SENT_BY_CAR,
      PID_12V,
      PID_12V_ABNORMAL,
      PID_HVIL_IN_VOLTAGE,
      PID_HVIL_OUT_VOLTAGE,
      PID_HVIL_STATE,
      PID_BMS_STATE,
      PID_VEHICLE_SPEED,
      PID_TIME_SPENT_OVER_55C,
      PID_CONTACTOR_CLOSING_COUNTER,
      PID_DATE_OF_MANUFACTURE,
      // CATL-BMU_CTE1 EMC00 firmware DIDs (Odometer, SOH cluster, lifetime counters)
      PID_ODOMETER,
      PID_PACK_SOH_D4B0,
      PID_PACK_SOH_D4B1,
      PID_SOH_STATUS_D4B2,
      PID_SOH_STATUS_D4B3,
      PID_SOH_EXTENDED_D4B8,
      PID_CAR_DISTANCE_D4CC,
      PID_CAR_COUNTER_D4CD,
      PID_CAR_COUNTER_D4CF,
      PID_LIFETIME_COUNTER_D417,
      PID_LIFETIME_COUNTER_D418,
      PID_ENERGY_EXT_D861,
      PID_ENERGY_CFG_D862,
      PID_ENERGY_CFG_D863,
      PID_BMS_FLAG_D866,
      PID_BMS_FLAG_D867,
      PID_BMS_FLAG_D868,
      // Full 10-contactor cycle counter bank (remaining 7 of 10 paired counters)
      PID_CONTACTOR_MAIN_B_COUNTER_2,
      PID_CONTACTOR_PRECHARGE_COUNTER_1,
      PID_CONTACTOR_PRECHARGE_COUNTER_2,
      PID_CONTACTOR_FC_B_COUNTER_1,
      PID_CONTACTOR_FC_B_COUNTER_2,
      PID_CONTACTOR_FC_A_COUNTER_1,
      PID_CONTACTOR_FC_A_COUNTER_2,
      // Additional contactor, HV bus, capacity, lifetime history & ECU identification DIDs
      PID_CONTACTOR_LIFE_STATUS,
      PID_CAPACITY_CFG_D410,
      PID_HV_BUS_VOLTAGE_D433,
      PID_HV_BUS_VOLTAGE_D434,
      PID_HV_BUS_VOLTAGE_D435,
      PID_HV_BUS_VOLTAGE_D436,
      PID_HV_BUS_VOLTAGE_D437,
      PID_HISTORY_COUNTER_D449,
      PID_HISTORY_COUNTER_D44A,
      PID_FC_POS_CONT_STATUS,
      PID_FC_NEG_CONT_STATUS,
      PID_HISTORY_COUNTER_D45F,
      PID_HISTORY_COUNTER_D462,
      PID_HISTORY_COUNTER_D463,
      PID_HISTORY_COUNTER_D464,
      PID_AUX_VOLTAGE_D472,
      PID_CELL_SOH_FLAGS_D4B6,
      PID_CELL_HEALTH_D4B7,
      PID_ECU_REF_F080,
      PID_ECU_CAL_REF_F08F,
      PID_ECU_TRACE_F0FE,
      PID_BOOT_SW_ID_F180,
      PID_ECU_SERIAL_F18C,
  };
  set_pid_scan_list(pid_scan_list, sizeof(pid_scan_list) / sizeof(pid_scan_list[0]));
}
// === END OF FILE: ECMP-BATTERY.cpp ===