#ifndef RENAULT_KANGOO_BATTERY_H
#define RENAULT_KANGOO_BATTERY_H

#include "CanBattery.h"

extern bool user_selected_use_estimated_SOC;

class RenaultKangooBattery : public CanBattery {
 public:
  virtual void setup(void);
  virtual void handle_incoming_can_frame(CAN_frame rx_frame);
  virtual void update_values();
  virtual void transmit_can(unsigned long currentMillis);
  static constexpr const char* Name = "Renault Kangoo";

  bool supports_reset_DTC() { return true; }
  void reset_DTC() { UserRequestDTCreset = true; }

 private:
  void handle_isotp_response(const uint8_t* payload, uint16_t length);

  bool UserRequestDTCreset = false;
  static const int MAX_PACK_VOLTAGE_DV = 4150;  // 5000 = 500.0V
  static const int MIN_PACK_VOLTAGE_DV = 2500;
  static const int MAX_CELL_DEVIATION_MV = 150;
  static const int MAX_CELL_VOLTAGE_MV = 4250;  // Battery is put into emergency stop if one cell goes over this value
  static const int MIN_CELL_VOLTAGE_MV = 2700;  // Battery is put into emergency stop if one cell goes below this value

  // Mode switching hysteresis between Active Drive (BMS state 30) and AC Charge (BMS state 31)
  static const int32_t CHARGE_MODE_THRESHOLD_DA = 15;      // +1.5 A enters AC Charge mode
  static const int32_t DISCHARGE_MODE_THRESHOLD_DA = -15;  // -1.5 A enters Drive mode
  static const unsigned long MODE_SWITCH_DEBOUNCE_MS = 10000;

  uint32_t LB_Battery_Voltage_dV = 3700;
  bool LB_Battery_Voltage_valid = false;
  uint32_t LB_MaxChargeAllowed_W = 0;
  uint32_t LB_Discharge_Power_Limit_W = 0;
  uint32_t LB_Charge_Power_Limit_W = 0;
  uint32_t LB_Remaining_Wh = 0;
  bool LB_Remaining_Wh_valid = false;
  int32_t LB_Current_dA = 0;
  int16_t LB_MAX_TEMPERATURE = 0;
  int16_t LB_MIN_TEMPERATURE = 0;
  uint16_t LB_SOC_pptt = 0;  // 0..10000 (0.00%..100.00%)
  uint16_t LB_SOH = 100;     // 0..100 (%)
  uint16_t LB_Cell_Max_Voltage = 3700;
  uint16_t LB_Cell_Min_Voltage = 3700;
  uint16_t LB_Isolation_kOhm = 0;
  bool LB_Cell_Voltages_Polled = false;

  uint8_t LB_EOCR = 0;
  uint8_t LB_HVBUV = 0;
  uint8_t LB_HVBIR = 0;
  uint8_t LB_CUV = 0;
  uint8_t LB_COV = 0;
  uint8_t LB_HVBOV = 0;
  uint8_t LB_HVBOT = 0;
  uint8_t LB_HVBOC = 0;
  uint8_t LB_BMS_State = 0;      // 0x425 B0[5:3]: 1=AC Chg, 2=Fast Chg, 3=Standby, 4=Transitory, 5=Drive, 6=Shutdown
  uint8_t LB_Active_Status = 0;  // 0x425 B0[2:1]: 1=Active, 2=Transitory, 3=Invalid
  uint8_t LB_Charge_Auth = 0;    // 0x425 B2[7:6]: 1=Authorized, 2=Inhibit, 3=Invalid
  uint8_t pollgroup = 0;

  // ISO-TP reassembly state for 0x7BB diagnostic responses (max 0x21 0x41 = 2 + 62*2 = 126 bytes)
  static const uint16_t ISOTP_BUFFER_SIZE = 132;
  uint8_t isotp_buffer[ISOTP_BUFFER_SIZE] = {0};
  uint16_t isotp_expected_len = 0;
  uint16_t isotp_received_len = 0;
  uint8_t isotp_next_sn = 1;
  bool isotp_active = false;

  // Operating mode tracking (false = Drive / state 30, true = AC Charge / state 31)
  bool charge_mode_active = false;
  unsigned long mode_candidate_since = 0;

  // 0x423: EVC Command & Watchdog Seed (must be sent continuously < 2000ms; B0[1:0]=3, B0[5:4]=0, B1[7]=0)
  CAN_frame KANGOO_423 = {.FD = false,
                          .ext_ID = false,
                          .DLC = 8,
                          .ID = 0x423,
                          .data = {0x07, 0x1D, 0x00, 0x02, 0x5D, 0x80, 0x5D, 0xD8}};  // Active Drive

  // 0x426: Vehicle Operating Mode & Power State (must be sent continuously < 2000ms to exit Transitory mode!)
  // B1[7:5]: 3 (0x60) = Drive (state 30), 1 (0x20) = AC Charge (state 31), 2 (0x40) = Fast Charge (state 32)
  // B2[1:0]: 1 (0x01) = Active / Awake power state (required to enter states 30/31/32)
  // B3..B5:  24-bit Vehicle Odometer (non-sentinel)
  CAN_frame KANGOO_426 = {.FD = false,
                          .ext_ID = false,
                          .DLC = 7,
                          .ID = 0x426,
                          .data = {0x00, 0x60, 0x01, 0x00, 0x00, 0x00, 0x00}};

  // 0x19F: PEB Inverter Motor Speed (must be sent < 2000ms; B2..B3 = 0x7D 0x00 -> raw 2000 = 0 RPM)
  // Required to avoid RX timeout DTC and allow 0x425 B2[7:6] Charge Authorization = 1
  CAN_frame KANGOO_19F = {.FD = false,
                          .ext_ID = false,
                          .DLC = 8,
                          .ID = 0x19F,
                          .data = {0x00, 0x00, 0x7D, 0x00, 0x00, 0x00, 0x00, 0x00}};

  // 0x196: EVC Torque / Current Request (must be sent < 2000ms; B3..B4 = 0x7F 0x00 -> raw 254 = 0 Nm)
  // Required to avoid RX timeout DTC and allow 0x425 B2[7:6] Charge Authorization = 1
  CAN_frame KANGOO_196 = {.FD = false,
                          .ext_ID = false,
                          .DLC = 8,
                          .ID = 0x196,
                          .data = {0x00, 0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x00}};

  CAN_frame KANGOO_79B_Poll = {.FD = false,
                               .ext_ID = false,
                               .DLC = 8,
                               .ID = 0x79B,
                               .data = {0x02, 0x21, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}};
  // Flow Control: CTS (0x30), BlockSize = 0 (send all remaining consecutive frames), STmin = 10ms
  CAN_frame KANGOO_79B_Continue = {.FD = false,
                                   .ext_ID = false,
                                   .DLC = 8,
                                   .ID = 0x79B,
                                   .data = {0x30, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame KANGOO_CLEAR_DTC = {.FD = false,
                                .ext_ID = false,
                                .DLC = 8,
                                .ID = 0x79B,
                                .data = {0x04, 0x14, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00}};

  unsigned long previousMillis10 = 0;    // will store last time a 10ms CAN Message was sent
  unsigned long previousMillis100 = 0;   // will store last time a 100ms CAN Message was sent
  unsigned long previousMillis1000 = 0;  // will store last time a 1000ms CAN Message was sent
};

#endif
