#include "RENAULT-KANGOO-BATTERY.h"
#include <Arduino.h>
#include "../battery/BATTERIES.h"
#include "../datalayer/datalayer.h"
#include "../devboard/utils/events.h"
#include "../devboard/utils/logging.h"

/*
Renault Kangoo Z.E. LBC (Master 0x79B/0x7BB) & LBC2 (0x445) CAN implementation:
- Active state machine requires continuous (<2000ms) transmission of:
  - 0x423 (B0[1:0]=3 enable, B0[5:4]=0 no inhibit, B1[7]=0 awake)
  - 0x426 (B1[7:5]=3 Drive / 1 AC Charge, B2[1:0]=1 active power state)
  - 0x19F (0 RPM) & 0x196 (0 Nm) to avoid RX timeout DTCs and charge-inhibit flags
- Without continuous 0x423 + 0x426, the LBC stays in Transitory mode (states 11/12/41),
  which disables SOC/energy integration (0x01DD3E) and aborts CVC cell balancing.
*/

uint16_t estimate_SOC_from_voltage(uint16_t voltage) {
  // Voltage ranges between 4000dV when full, and 3000dV when empty
  if (voltage <= 3000) {
    return 0;
  }
  if (voltage >= 4000) {
    return 10000;
  }
  return (voltage - 3000) * 10;
}

void RenaultKangooBattery::handle_isotp_response(const uint8_t* payload, uint16_t length) {
  if (length < 2 || payload[0] != 0x61) {
    return;
  }

  const uint8_t lid = payload[1];

  if (lid == 0x01 && length >= 30) {
    // 0x21 0x01 live pack status (HB85D/HB90C):
    // payload[24..25]: Max Charge Power in 10 W/bit (sentinel 0xFFFF)
    // payload[26..27]: Max Discharge Power in 10 W/bit (sentinel 0xFFFF)
    // payload[28..29]: Pack Voltage in 0.01 V/bit (sentinel 0xFFFF)
    uint16_t charge_limit_10W = word(payload[24], payload[25]);
    if (charge_limit_10W != 0xFFFF) {
      LB_Charge_Power_Limit_W = static_cast<uint32_t>(charge_limit_10W) * 10;
    }

    uint16_t discharge_limit_10W = word(payload[26], payload[27]);
    if (discharge_limit_10W != 0xFFFF) {
      LB_Discharge_Power_Limit_W = static_cast<uint32_t>(discharge_limit_10W) * 10;
    }

    uint16_t pack_voltage_cV = word(payload[28], payload[29]);
    if (pack_voltage_cV != 0xFFFF && pack_voltage_cV > 0) {
      LB_Battery_Voltage_dV = pack_voltage_cV / 10;
      LB_Battery_Voltage_valid = true;
    }
  } else if (lid == 0x41 && length >= 126) {
    // 0x21 0x41: Cells 0..61 (62 cells x 2 bytes BE in mV)
    for (uint8_t i = 0; i < 62; i++) {
      uint16_t cell_mV = word(payload[2 + i * 2], payload[3 + i * 2]);
      if (cell_mV != 0xFFFF && cell_mV >= 1000 && cell_mV <= 5000) {
        datalayer.battery.status.cell_voltages_mV[i] = cell_mV;
      }
    }
  } else if (lid == 0x42 && length >= 70) {
    // 0x21 0x42: Cells 62..95 (34 cells x 2 bytes BE in mV) + optional 2-byte Pack Voltage (0.01 V/bit)
    for (uint8_t i = 0; i < 34; i++) {
      uint16_t cell_mV = word(payload[2 + i * 2], payload[3 + i * 2]);
      if (cell_mV != 0xFFFF && cell_mV >= 1000 && cell_mV <= 5000) {
        datalayer.battery.status.cell_voltages_mV[62 + i] = cell_mV;
      }
    }

    if (length >= 72) {
      uint16_t pack_voltage_cV = word(payload[70], payload[71]);
      if (pack_voltage_cV != 0xFFFF && pack_voltage_cV > 0) {
        LB_Battery_Voltage_dV = pack_voltage_cV / 10;
        LB_Battery_Voltage_valid = true;
      }
    }

    // Recompute exact 1 mV min/max cell voltages once all 96 cells have been populated
    uint16_t min_mV = 0xFFFF;
    uint16_t max_mV = 0;
    bool all_valid = true;
    for (uint8_t i = 0; i < 96; i++) {
      uint16_t v = datalayer.battery.status.cell_voltages_mV[i];
      if (v < 1000 || v > 5000) {
        all_valid = false;
        break;
      }
      if (v < min_mV) {
        min_mV = v;
      }
      if (v > max_mV) {
        max_mV = v;
      }
    }
    if (all_valid) {
      LB_Cell_Min_Voltage = min_mV;
      LB_Cell_Max_Voltage = max_mV;
      LB_Cell_Voltages_Polled = true;
    }
  }
}

void RenaultKangooBattery::
    update_values() {  // This function maps all the values fetched via CAN to the correct parameters

  if (LB_Battery_Voltage_valid) {
    datalayer.battery.status.voltage_dV = LB_Battery_Voltage_dV;
  } else {
    // Fallback before first valid pack voltage frame arrives: estimate from cell voltages
    uint32_t avg_cellvoltage = (static_cast<uint32_t>(LB_Cell_Min_Voltage) + LB_Cell_Max_Voltage) / 2;
    datalayer.battery.status.voltage_dV = (avg_cellvoltage * 96) / 100;
  }

  if (user_selected_use_estimated_SOC) {
    datalayer.battery.status.real_soc = estimate_SOC_from_voltage(datalayer.battery.status.voltage_dV);
  } else {
    datalayer.battery.status.real_soc = LB_SOC_pptt;  // 0..10000 (0.00%..100.00%)
  }

  datalayer.battery.status.soh_pptt = (LB_SOH * 100);  // Increase range from 99% -> 99.00%
  if (datalayer.battery.status.soh_pptt > 10000) {     // Cap value if glitched out
    datalayer.battery.status.soh_pptt = 10000;
  }

  datalayer.battery.status.current_dA = LB_Current_dA;

  if (LB_Remaining_Wh_valid && !user_selected_use_estimated_SOC) {
    datalayer.battery.status.remaining_capacity_Wh = LB_Remaining_Wh;
  } else {
    datalayer.battery.status.remaining_capacity_Wh = static_cast<uint32_t>(
        (static_cast<double>(datalayer.battery.status.real_soc) / 10000.0) * datalayer.battery.info.total_capacity_Wh);
  }

  if (user_selected_use_estimated_charge_limits) {  // Optional override if pack reports restricted limits
    datalayer.battery.status.max_charge_power_W = datalayer.battery.status.override_charge_power_W;
    datalayer.battery.status.max_discharge_power_W = datalayer.battery.status.override_discharge_power_W;
  } else {  // Use limits sent by battery (0x424 / 0x21 0x01, already in Watts)
    datalayer.battery.status.max_discharge_power_W = LB_Discharge_Power_Limit_W;
    datalayer.battery.status.max_charge_power_W = LB_Charge_Power_Limit_W;
  }

  datalayer.battery.status.temperature_min_dC = (LB_MIN_TEMPERATURE * 10);
  datalayer.battery.status.temperature_max_dC = (LB_MAX_TEMPERATURE * 10);

  datalayer.battery.status.cell_min_voltage_mV = LB_Cell_Min_Voltage;
  datalayer.battery.status.cell_max_voltage_mV = LB_Cell_Max_Voltage;
}

void RenaultKangooBattery::handle_incoming_can_frame(CAN_frame rx_frame) {

  switch (rx_frame.ID) {
    case 0x155:  // BMS1 (10ms)
    {
      datalayer.battery.status.CAN_battery_still_alive =
          CAN_STILL_ALIVE;  // Indicate that we are still getting CAN messages from the BMS

      // B0: Max Charge Power Allowed during charge states 31/32 (0.3 kW/bit, sentinel 0xFF)
      if (rx_frame.data.u8[0] != 0xFF) {
        LB_MaxChargeAllowed_W = static_cast<uint32_t>(rx_frame.data.u8[0]) * 300;
      }

      // B1[3:0]:B2[7:0]: 12-bit Pack Current, 0.25 A/bit, offset -500.0 A (raw 2000 = 0 A, + = charge, sentinel 0xFFF)
      uint16_t current_raw = ((static_cast<uint16_t>(rx_frame.data.u8[1] & 0x0F)) << 8) | rx_frame.data.u8[2];
      if (current_raw != 0x0FFF) {
        LB_Current_dA = ((static_cast<int32_t>(current_raw) - 2000) * 25) / 10;
      }

      // B4[7:0]:B5[7:3]: 13-bit SOC, 0.02%/bit (0..5000 = 0.00%..100.00%, sentinel 0x1FFF)
      uint16_t soc_raw = word(rx_frame.data.u8[4], rx_frame.data.u8[5]) >> 3;
      if (soc_raw != 0x1FFF) {
        uint16_t soc_pptt = soc_raw * 2;
        LB_SOC_pptt = (soc_pptt > 10000) ? 10000 : soc_pptt;
      }

      // B6[1:0]:B7[7:0]: 10-bit Pack Voltage, 0.5 V/bit (0..1000 = 0..500.0 V, sentinel 0x3FF)
      uint16_t voltage_raw = ((static_cast<uint16_t>(rx_frame.data.u8[6] & 0x03)) << 8) | rx_frame.data.u8[7];
      if (voltage_raw != 0x03FF && voltage_raw > 0) {
        LB_Battery_Voltage_dV = static_cast<uint32_t>(voltage_raw) * 5;
        LB_Battery_Voltage_valid = true;
      }
      break;
    }
    case 0x424:  // BMS2 (100ms)
    {
      datalayer.battery.status.CAN_battery_still_alive =
          CAN_STILL_ALIVE;  // Indicate that we are still getting CAN messages from the BMS
      LB_EOCR = (rx_frame.data.u8[0] & 0x03);
      LB_HVBUV = (rx_frame.data.u8[0] & 0x0C) >> 2;
      LB_HVBIR = (rx_frame.data.u8[0] & 0x30) >> 4;
      LB_CUV = (rx_frame.data.u8[0] & 0xC0) >> 6;
      LB_COV = (rx_frame.data.u8[1] & 0x03);
      LB_HVBOV = (rx_frame.data.u8[1] & 0x0C) >> 2;
      LB_HVBOT = (rx_frame.data.u8[1] & 0x30) >> 4;
      LB_HVBOC = (rx_frame.data.u8[1] & 0xC0) >> 6;

      // B2: Max Charge Power (0.5 kW/bit = 500 W/bit, max 112 = 56.0 kW, sentinel 0xFF)
      if (rx_frame.data.u8[2] != 0xFF) {
        LB_Charge_Power_Limit_W = static_cast<uint32_t>(rx_frame.data.u8[2]) * 500;
      }

      // B3: Max Discharge Power (0.5 kW/bit = 500 W/bit, max 175 = 87.5 kW, sentinel 0xFF)
      if (rx_frame.data.u8[3] != 0xFF) {
        LB_Discharge_Power_Limit_W = static_cast<uint32_t>(rx_frame.data.u8[3]) * 500;
      }

      // B4[6:0]: Min Pack Temperature (1 C/bit, offset -40 C, sentinel 127)
      uint8_t min_temp_raw = rx_frame.data.u8[4] & 0x7F;
      if (min_temp_raw != 0x7F) {
        LB_MIN_TEMPERATURE = static_cast<int16_t>(min_temp_raw) - 40;
      }

      // B5[6:0]: SOH (1%/bit, sentinel 127)
      uint8_t soh_raw = rx_frame.data.u8[5] & 0x7F;
      if (soh_raw != 0x7F) {
        LB_SOH = soh_raw;
      }

      // B7[6:0]: Max Pack Temperature (1 C/bit, offset -40 C, sentinel 127)
      uint8_t max_temp_raw = rx_frame.data.u8[7] & 0x7F;
      if (max_temp_raw != 0x7F) {
        LB_MAX_TEMPERATURE = static_cast<int16_t>(max_temp_raw) - 40;
      }
      break;
    }
    case 0x425:  // BMS3 (100ms)
    {
      datalayer.battery.status.CAN_battery_still_alive =
          CAN_STILL_ALIVE;  // Indicate that we are still getting CAN messages from the BMS

      LB_BMS_State = (rx_frame.data.u8[0] >> 3) & 0x07;
      LB_Active_Status = (rx_frame.data.u8[0] >> 1) & 0x03;
      LB_Charge_Auth = (rx_frame.data.u8[2] >> 6) & 0x03;

      // B0[0]:B1[7:0]: 9-bit Remaining Energy (0.1 kWh/bit = 100 Wh/bit, sentinel 0x1FF)
      uint16_t rem_energy_raw = ((static_cast<uint16_t>(rx_frame.data.u8[0] & 0x01)) << 8) | rx_frame.data.u8[1];
      if (rem_energy_raw != 0x01FF) {
        LB_Remaining_Wh = static_cast<uint32_t>(rem_energy_raw) * 100;
        LB_Remaining_Wh_valid = true;
      }

      // B3[7:0]:B4[7:2]: 14-bit HV Isolation Resistance (1 kOhm/bit, sentinel 0x3FFF)
      uint16_t iso_raw = (static_cast<uint16_t>(rx_frame.data.u8[3]) << 6) | (rx_frame.data.u8[4] >> 2);
      if (iso_raw != 0x3FFF) {
        LB_Isolation_kOhm = iso_raw;
      }

      // Master LBC 10 mV cell min/max voltages (used until 1 mV ISO-TP 96-cell scan completes)
      if (!LB_Cell_Voltages_Polled) {
        uint16_t cell_max_raw =
            ((static_cast<uint16_t>(rx_frame.data.u8[4] & 0x03)) << 7) | (rx_frame.data.u8[5] >> 1);
        uint16_t cell_min_raw = ((static_cast<uint16_t>(rx_frame.data.u8[6] & 0x01)) << 8) | rx_frame.data.u8[7];
        if (cell_max_raw != 0x01FF && cell_min_raw != 0x01FF) {
          LB_Cell_Max_Voltage = 1000 + cell_max_raw * 10;
          LB_Cell_Min_Voltage = 1000 + cell_min_raw * 10;
        }
      }
      break;
    }
    case 0x445:  // LBC2 Secondary Telemetry (100ms, present when LBC2 is on bus)
    {
      datalayer.battery.status.CAN_battery_still_alive =
          CAN_STILL_ALIVE;  // Indicate that we are still getting CAN messages from the BMS
      if (!LB_Cell_Voltages_Polled) {
        uint16_t cell_max_raw = ((static_cast<uint16_t>(rx_frame.data.u8[3] & 0x01)) << 8) | rx_frame.data.u8[4];
        uint16_t cell_min_raw = word(rx_frame.data.u8[5], rx_frame.data.u8[6]) >> 7;
        if (cell_max_raw != 0x01FF && cell_min_raw != 0x01FF) {
          LB_Cell_Max_Voltage = 1000 + cell_max_raw * 10;
          LB_Cell_Min_Voltage = 1000 + cell_min_raw * 10;
        }
      }
      break;
    }
    case 0x7BB:  // KWP2000 / ISO-TP Diagnostic Response from Master LBC
    {
      datalayer.battery.status.CAN_battery_still_alive =
          CAN_STILL_ALIVE;  // Indicate that we are still getting CAN messages from the BMS

      uint8_t pci_type = rx_frame.data.u8[0] & 0xF0;

      if (pci_type == 0x00) {
        // Single Frame
        uint8_t sf_len = rx_frame.data.u8[0] & 0x0F;
        if (sf_len > 0 && sf_len <= 7) {
          handle_isotp_response(&rx_frame.data.u8[1], sf_len);
        }
        isotp_active = false;
      } else if (pci_type == 0x10) {
        // First Frame
        uint16_t total_len = ((static_cast<uint16_t>(rx_frame.data.u8[0] & 0x0F)) << 8) | rx_frame.data.u8[1];
        if (total_len > 0 && total_len <= ISOTP_BUFFER_SIZE) {
          isotp_expected_len = total_len;
          isotp_received_len = 0;
          for (uint8_t i = 2; i < 8 && isotp_received_len < isotp_expected_len; i++) {
            isotp_buffer[isotp_received_len++] = rx_frame.data.u8[i];
          }
          isotp_next_sn = 1;
          isotp_active = true;
          transmit_can_frame(&KANGOO_79B_Continue);
        } else {
          isotp_active = false;
        }
      } else if (pci_type == 0x20 && isotp_active) {
        // Consecutive Frame
        uint8_t sn = rx_frame.data.u8[0] & 0x0F;
        if (sn == isotp_next_sn) {
          isotp_next_sn = (isotp_next_sn + 1) & 0x0F;
          for (uint8_t i = 1; i < 8 && isotp_received_len < isotp_expected_len; i++) {
            isotp_buffer[isotp_received_len++] = rx_frame.data.u8[i];
          }
          if (isotp_received_len >= isotp_expected_len) {
            isotp_active = false;
            handle_isotp_response(isotp_buffer, isotp_expected_len);
          }
        } else {
          // Out-of-sequence frame; abort current ISO-TP reassembly
          isotp_active = false;
        }
      }
      break;
    }
    default:
      break;
  }
}

void RenaultKangooBattery::transmit_can(unsigned long currentMillis) {
  // Send 100ms EVC keep-alive & operating-mode frames continuously (no pause; BMS timeout is 2000ms)
  if ((currentMillis - previousMillis100) >= INTERVAL_100_MS) {
    previousMillis100 = currentMillis;

    // Debounced switch between Active Drive (state 30) and AC Charge (state 31) so that:
    // - Sustained charging enters AC Charge (enabling EOC calibration, top-balancing, and 0x155 charge limits)
    // - Idle after charging stays in AC Charge to let top-balancing finish
    // - Sustained discharging enters Drive (enabling drive resistance/SOC estimation)
    // - Hysteresis avoids rapid toggling that would increment LBC EEPROM charge-cycle counters
    if (!charge_mode_active && LB_Current_dA >= CHARGE_MODE_THRESHOLD_DA) {
      if (mode_candidate_since == 0) {
        mode_candidate_since = currentMillis;
      } else if ((currentMillis - mode_candidate_since) >= MODE_SWITCH_DEBOUNCE_MS) {
        charge_mode_active = true;
        mode_candidate_since = 0;
      }
    } else if (charge_mode_active && LB_Current_dA <= DISCHARGE_MODE_THRESHOLD_DA) {
      if (mode_candidate_since == 0) {
        mode_candidate_since = currentMillis;
      } else if ((currentMillis - mode_candidate_since) >= MODE_SWITCH_DEBOUNCE_MS) {
        charge_mode_active = false;
        mode_candidate_since = 0;
      }
    } else {
      mode_candidate_since = 0;
    }

    if (charge_mode_active) {
      // OEM Charging 0x423 (B0[1:0]=3, B0[5:4]=0, B1[7]=0) + 0x426 AC Charge (B1[7:5]=1 -> state 31, B2[1:0]=1)
      KANGOO_423.data.u8[0] = 0x0B;
      KANGOO_423.data.u8[1] = 0x1D;
      KANGOO_423.data.u8[4] = 0xB2;
      KANGOO_423.data.u8[5] = 0x20;
      KANGOO_423.data.u8[6] = 0xB2;
      KANGOO_423.data.u8[7] = 0xD9;
      KANGOO_426.data.u8[1] = 0x20;
    } else {
      // OEM Driving 0x423 (B0[1:0]=3, B0[5:4]=0, B1[7]=0) + 0x426 Drive (B1[7:5]=3 -> state 30, B2[1:0]=1)
      KANGOO_423.data.u8[0] = 0x07;
      KANGOO_423.data.u8[1] = 0x1D;
      KANGOO_423.data.u8[4] = 0x5D;
      KANGOO_423.data.u8[5] = 0x80;
      KANGOO_423.data.u8[6] = 0x5D;
      KANGOO_423.data.u8[7] = 0xD8;
      KANGOO_426.data.u8[1] = 0x60;
    }
    KANGOO_426.data.u8[2] = 0x01;  // Active power state (required to stay out of Transitory mode)

    transmit_can_frame(&KANGOO_423);
    transmit_can_frame(&KANGOO_426);
    transmit_can_frame(&KANGOO_19F);
    transmit_can_frame(&KANGOO_196);
  }

  // 1000ms KWP2000 diagnostic polling (0x21 0x01, 0x21 0x41, 0x21 0x42)
  if ((currentMillis - previousMillis1000) >= INTERVAL_1_S) {
    previousMillis1000 = currentMillis;

    if (UserRequestDTCreset) {
      UserRequestDTCreset = false;
      isotp_active = false;
      transmit_can_frame(&KANGOO_CLEAR_DTC);
    } else {
      switch (pollgroup) {
        case 0:
          pollgroup = 1;
          KANGOO_79B_Poll.data.u8[2] = 0x01;
          break;
        case 1:
          pollgroup = 2;
          KANGOO_79B_Poll.data.u8[2] = 0x41;
          break;
        case 2:
          pollgroup = 0;
          KANGOO_79B_Poll.data.u8[2] = 0x42;
          break;
        default:
          pollgroup = 0;
          KANGOO_79B_Poll.data.u8[2] = 0x01;
          break;
      }
      isotp_active = false;
      transmit_can_frame(&KANGOO_79B_Poll);
    }
  }
}

void RenaultKangooBattery::setup(void) {  // Performs one time setup at startup
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';
  datalayer.system.status.battery_allows_contactor_closing = true;
  datalayer.battery.info.number_of_cells = 96;
  datalayer.battery.info.max_design_voltage_dV = MAX_PACK_VOLTAGE_DV;
  datalayer.battery.info.min_design_voltage_dV = MIN_PACK_VOLTAGE_DV;
  datalayer.battery.info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer.battery.info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer.battery.info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
}
