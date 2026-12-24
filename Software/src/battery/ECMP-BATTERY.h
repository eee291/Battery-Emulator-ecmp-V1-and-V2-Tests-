#ifndef STELLANTIS_ECMP_BATTERY_H
#define STELLANTIS_ECMP_BATTERY_H
#include "UdsCanBattery.h"

//#define SIMULATE_ENTIRE_VEHICLE_ECMP
//Enable this to simulate the whole car (useful for when using external diagnostic tools)

#define AUTO_DISABLE_ISOLATION_ECMP
//Automatically holds the BMS briefly in Standby (contactors open, 0xD866=0) on boot/reconnect,
//locks BMS isolation monitoring OFF via UDS Extended Session (0x10 0x03) -> 0x31 0x01 0xDFE1 ->
//0x31 0x02 0xDFE1 (sets 0x5000C040=0 while latching 0x5000A998=0x55555555 -> 0x60019635=0 / DID 0xD478=0),
//keeps the Extended Session alive with 2.0s functional TesterPresent on 0x7FF (prevents 5s S3Server
//callback 0x8019DAB2 from releasing 0x5000A998), then releases into Drive mode.

class EcmpBattery : public UdsCanBattery {
 public:
  // Use this constructor for the second/third battery.
  EcmpBattery(DATALAYER_BATTERY_TYPE* datalayer_ptr, CAN_Interface targetCan) : UdsCanBattery(targetCan) {
    datalayer_battery = datalayer_ptr;
    dtc = &datalayer_battery->dtc;
  }

  // Use the default constructor to create the first or single battery.
  EcmpBattery() : UdsCanBattery() {
    datalayer_battery = &datalayer.battery;
    dtc = &datalayer_battery->dtc;
  }

  virtual void setup(void);
  virtual void handle_incoming_can_frame(CAN_frame rx_frame);
  virtual void update_values();
  virtual void transmit_can(unsigned long currentMillis);
  static constexpr const char* Name = "Stellantis ECMP battery";

  bool supports_clear_isolation() { return true; }
  bool supports_insulation_resistance() { return true; }
  void clear_isolation() {
    clear_active_uds_requests();
    last_routine_id = 0xDF46;
    last_routine_outcome = "Isolation Reset Requested...";
    IsolationResetStatemachine = 0;
    timeSpentIsolationReset = 0;
    countIsolationReset = 0;
    UserRequestIsolationReset = true;
  }

  bool supports_reset_crash() { return true; }
  void reset_crash() {
    clear_active_uds_requests();
    last_routine_id = 0xDF60;
    last_routine_outcome = "Collision Reset Requested...";
    CollisionResetStatemachine = 0;
    timeSpentCollisionReset = 0;
    UserRequestCollisionReset = true;
  }

  bool supports_contactor_reset() { return true; }
  void reset_contactor() {
    clear_active_uds_requests();
    last_routine_id = 0xDD35;
    last_routine_outcome = "Contactor Lockout Reset Requested...";
    ContactorResetStatemachine = 0;
    timeSpentContactorReset = 0;
    UserRequestContactorReset = true;
  }

  // Newly wired routines & controls verified from CATL-BMU_CTE1 EMC00 (FF0.hex)
  bool supports_disable_isolation() { return true; }
  void disable_isolation_monitoring() {
    clear_active_uds_requests();
    IsolationTargetDisable = true;
    DisableIsolationStatemachine = 0;
    timeSpentDisableIsolation = 0;
    UserRequestDisableIsolation = true;
  }

  void enable_isolation_monitoring() {
    clear_active_uds_requests();
    IsolationTargetDisable = false;
    DisableIsolationStatemachine = 0;
    timeSpentDisableIsolation = 0;
    UserRequestDisableIsolation = true;
  }

  void set_standby_hold(bool hold_standby) { UserRequestStandbyHold = hold_standby; }
  bool is_manual_standby_hold() const { return UserRequestStandbyHold; }

  void set_factory_mode() { set_factory_mode(true); }

  void set_factory_mode(bool enable) {
    clear_active_uds_requests();
    FactoryModeTargetEnable = enable;
    FactoryModeStatemachine = 0;
    timeSpentFactoryMode = 0;
    UserRequestFactoryMode = true;
  }

  // Trigger any runtime firmware UDS 0x31 routine (0..4 payload bytes; Programming 0xFF00/0xFF04 intentionally excluded)
  void run_diagnostic_routine(uint16_t routine_id, uint8_t subfunction = 0x01, const uint8_t* args = nullptr,
                              uint8_t arg_len = 0, bool poll_result = true) {
    clear_active_uds_requests();
    CustomRoutineId = routine_id;
    CustomRoutineSubfunction = subfunction;
    CustomRoutineArgLen = (arg_len > 4) ? 4 : arg_len;
    for (uint8_t i = 0; i < CustomRoutineArgLen; i++) {
      CustomRoutineArgs[i] = args ? args[i] : 0;
    }
    CustomRoutinePollResult = poll_result;
    CustomRoutineStatemachine = 0;
    timeSpentCustomRoutine = 0;
    UserRequestCustomRoutine = true;
  }

  // Bench-actuate one of the 5 contactor/relay test routines (0xDFE4..0xDFE8).
  // Requires Factory Mode (0x2E 0xD900 = 0x01). duration_tenths capped at 600 (0x0258 = 60.0s).
  void actuate_contactor_test(uint16_t routine_id, bool close_cmd, uint16_t duration_tenths = 50) {
    if (duration_tenths > 600) {
      duration_tenths = 600;
    }
    uint8_t args[3] = {static_cast<uint8_t>(close_cmd ? 0x01 : 0x00),
                       static_cast<uint8_t>((duration_tenths >> 8) & 0xFF),
                       static_cast<uint8_t>(duration_tenths & 0xFF)};
    run_diagnostic_routine(routine_id, 0x01, args, 3, false);
  }

  // Manual cell balancing control via UDS Routine 0xDFE2 (verified from FF0.hex @ 0x8019F4B6 / 0x8019F672 / 0x801205D0).
  // Requires Extended Session (0x10 0x03), Standby / Contactors Open (0x5000C04A != 0, else NRC 0x22), and speed == 0.
  // module_idx: 0..17 (Module 1..18), cell_in_mod: 0..5 (Cell 1..6), duration_s: 0..600s (10 min max).
  void start_manual_balancing(uint8_t module_idx, uint8_t cell_in_mod, uint16_t duration_s = 600) {
    if (module_idx > 17) {
      module_idx = 17;
    }
    if (cell_in_mod > 5) {
      cell_in_mod = 5;
    }
    if (duration_s > 600) {
      duration_s = 600;
    }
    last_dfe2_target_cell = static_cast<uint8_t>(module_idx * 6U + cell_in_mod);
    last_dfe2_duration_s = duration_s;
    uint8_t args[4] = {module_idx, cell_in_mod, static_cast<uint8_t>((duration_s >> 8) & 0xFF),
                       static_cast<uint8_t>(duration_s & 0xFF)};
    run_diagnostic_routine(0xDFE2, 0x01, args, 4, true);
  }

  void start_manual_balancing_cell(uint8_t cell_index_0_to_107, uint16_t duration_s = 600) {
    if (cell_index_0_to_107 >= 108) {
      cell_index_0_to_107 = 107;
    }
    start_manual_balancing(static_cast<uint8_t>(cell_index_0_to_107 / 6U),
                           static_cast<uint8_t>(cell_index_0_to_107 % 6U), duration_s);
  }

  // Picks the current highest-voltage cell (0..107) from live cell voltages (falling back to PID 0xD81B) and starts 0xDFE2.
  void start_manual_balancing_highest_cell(uint16_t duration_s = 600) {
    uint8_t best_idx = 0;
    uint16_t best_mv = 0;
    uint8_t count = datalayer_battery->info.number_of_cells;
    if (count == 0 || count > 108) {
      count = 108;
    }
    for (uint8_t i = 0; i < count; i++) {
      uint16_t mv = datalayer_battery->status.cell_voltages_mV[i];
      if (mv > best_mv) {
        best_mv = mv;
        best_idx = i;
      }
    }
    if (best_mv == 0 && pid_highest_cell_voltage_num >= 1 && pid_highest_cell_voltage_num <= 108) {
      best_idx = static_cast<uint8_t>(pid_highest_cell_voltage_num - 1U);
    }
    start_manual_balancing_cell(best_idx, duration_s);
  }

  // Stop ALL manual & automatic balancing timers across all 108 cells via 0xDFE2 Start sentinel (0xFF 0xFF 0x00 0x00).
  // Verified @ 0x8019F506 + 0x801206B2: zeroes both manual (0x5000F664) and auto (0x5000EFD4) timers without NRC 0x24.
  void stop_manual_balancing_all() {
    last_dfe2_target_cell = 0xFE;
    last_dfe2_duration_s = 0;
    const uint8_t args[4] = {0xFF, 0xFF, 0x00, 0x00};
    run_diagnostic_routine(0xDFE2, 0x01, args, 4, true);
  }

  // Stop manual balancing for one specific cell via 0xDFE2 Stop (0x31 0x02 0xDF 0xE2 mod cell 0x00).
  void stop_manual_balancing_cell(uint8_t module_idx, uint8_t cell_in_mod) {
    if (module_idx > 17) {
      module_idx = 17;
    }
    if (cell_in_mod > 5) {
      cell_in_mod = 5;
    }
    last_dfe2_target_cell = static_cast<uint8_t>(module_idx * 6U + cell_in_mod);
    last_dfe2_duration_s = 0;
    uint8_t args[3] = {module_idx, cell_in_mod, 0x00};
    run_diagnostic_routine(0xDFE2, 0x02, args, 3, false);
  }

  // Query current 0xDFE2 balancing state via 0x31 0x03 0xDF 0xE2 (returns 1=Active, 2=Idle, 3=Inhibited, 4=Stopped).
  void query_manual_balancing_status() { run_diagnostic_routine(0xDFE2, 0x03, nullptr, 0, false); }

  // Direct UDS 0x2E write of a 4-byte uint32 DID (e.g. contactor counters 0xD416..0xD419, 0xD41E..0xD423)
  void write_did_u32(uint16_t did, uint32_t value) {
    clear_active_uds_requests();
    WriteDidQueue[0] = did;
    WriteDidQueueCount = 1;
    WriteDidQueueIndex = 0;
    WriteDidValue = value;
    WriteDidStatemachine = 0;
    timeSpentWriteDid = 0;
    UserRequestWriteDid = true;
  }

  void reset_contactor_counter(uint16_t did) { write_did_u32(did, 0); }

  void reset_contactor_pair(uint16_t did1, uint16_t did2) {
    clear_active_uds_requests();
    WriteDidQueue[0] = did1;
    WriteDidQueue[1] = did2;
    WriteDidQueueCount = 2;
    WriteDidQueueIndex = 0;
    WriteDidValue = 0;
    WriteDidStatemachine = 0;
    timeSpentWriteDid = 0;
    UserRequestWriteDid = true;
  }

  // Sequentially zero all 10 contactor cycle counters (Main A/B, Fast-Charge A/B, Precharge) via UDS 0x2E
  void reset_all_contactor_counters() {
    clear_active_uds_requests();
    static const uint16_t all_dids[10] = {
        PID_CONTACTOR_CLOSING_COUNTER,     PID_LIFETIME_COUNTER_D418,
        PID_LIFETIME_COUNTER_D417,         PID_CONTACTOR_MAIN_B_COUNTER_2,
        PID_CONTACTOR_FC_A_COUNTER_1,      PID_CONTACTOR_FC_A_COUNTER_2,
        PID_CONTACTOR_FC_B_COUNTER_1,      PID_CONTACTOR_FC_B_COUNTER_2,
        PID_CONTACTOR_PRECHARGE_COUNTER_1, PID_CONTACTOR_PRECHARGE_COUNTER_2};
    for (uint8_t i = 0; i < 10; i++) {
      WriteDidQueue[i] = all_dids[i];
    }
    WriteDidQueueCount = 10;
    WriteDidQueueIndex = 0;
    WriteDidValue = 0;
    WriteDidStatemachine = 0;
    timeSpentWriteDid = 0;
    UserRequestWriteDid = true;
  }

  // Set emulated vehicle odometer (in whole km) broadcast in CAN 0x552 bytes 4-6
  void set_odometer_km(uint32_t km) {
    odometer_km_552 = km & 0x00FFFFFFUL;
    odometer_km_overridden = true;
  }

  String get_uds_info_html() override;
  bool has_uds_advanced_tab() const override { return true; }
  String get_uds_advanced_html() override;
  bool execute_web_command(const String& cmd, int p1, int p2, String& out_msg);
  const char* get_dtc_json_filename() override { return "stellantis_ecmp_dtc.json"; }

 protected:
  // Called by the UDS superclass for each successful PID query response.
  uint16_t handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) override;

 private:
  DATALAYER_BATTERY_TYPE* datalayer_battery;

  static const int MAX_PACK_VOLTAGE_DV = 4546;
  static const int MIN_PACK_VOLTAGE_DV = 3580;
  static const int MAX_CELL_DEVIATION_MV = 100;
  static const int MAX_CELL_VOLTAGE_MV = 4250;
  static const int MIN_CELL_VOLTAGE_MV = 3280;

  unsigned long previousMillis10 = 0;    //- will store last time a 10ms CAN Message was sent
  unsigned long previousMillis20 = 0;    // will store last time a 20ms CAN Message was sent
  unsigned long previousMillis50 = 0;    // will store last time a 50ms CAN Message was sent
  unsigned long previousMillis100 = 0;   // will store last time a 100ms CAN Message was sent
  unsigned long previousMillis250 = 0;   // will store last time a 250ms CAN Message was sent
  unsigned long previousMillis500 = 0;   // will store last time a 500ms CAN Message was sent
  unsigned long previousMillis1000 = 0;  // will store last time a 1000ms CAN Message was sent
  unsigned long previousMillis5000 = 0;  // will store last time a 5000ms CAN Message was sent
  CAN_frame ECMP_010 = {.FD = false, .ext_ID = false, .DLC = 1, .ID = 0x010, .data = {0xB4}};  //VCU_BCM_Crash 100ms
  CAN_frame ECMP_0F0 = {.FD = false,  //VCU2_0F0 (Common) 20ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x0F0,
                        .data = {0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF}};
  CAN_frame ECMP_0F2 = {.FD = false,      //CtrlMCU1_0F2 10ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x0F2,
                        .data = {0x7D, 0x00, 0x4E, 0x20, 0x00, 0x00, 0x60, 0x0D}};

  CAN_frame ECMP_110 = {.FD = false,      //??? 10ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x110,
                        .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x87, 0x05}};
  static constexpr CAN_frame ECMP_111 = {.FD = false,      //??? 10ms periodic (Perfectly emulated in Battery-Emulator)
                                         .ext_ID = false,  //Same content always, fully static
                                         .DLC = 8,
                                         .ID = 0x111,
                                         .data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_112 = {.FD = false,      //MCU1_112 10ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  //Same content always, only CRC changes at end
                        .DLC = 8,
                        .ID = 0x112,
                        .data = {0x4E, 0x20, 0x00, 0x0F, 0xA0, 0x7D, 0x00, 0x0A}};
  static constexpr CAN_frame ECMP_114 = {.FD = false,      //??? 10ms periodic (BMS TX frame in FF0.hex)
                                         .ext_ID = false,  //Same content always, fully static
                                         .DLC = 8,
                                         .ID = 0x114,
                                         .data = {0x00, 0x00, 0x00, 0x7D, 0x07, 0xD0, 0x7D, 0x00}};
  static constexpr CAN_frame ECMP_0C5 = {.FD = false,  //DC2_0C5 10ms periodic (Perfectly emulated in Battery-Emulator)
                                         .ext_ID = false,  //Same content always, fully static
                                         .DLC = 8,
                                         .ID = 0x0C5,
                                         .data = {0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_17B = {.FD = false,      //VCU_PCANInfo_17B 10ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x17B,
                        .data = {0x00, 0x00, 0x00, 0x7E, 0x78, 0x00, 0x00, 0x0F}};  // NOTE. Changes on BMS state
  static constexpr CAN_frame ECMP_230 = {.FD = false,  //OBC3_230 50ms periodic (Perfectly emulated in Battery-Emulator)
                                         .ext_ID = false,  //Same content always, fully static
                                         .DLC = 8,
                                         .ID = 0x230,
                                         .data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_27A = {
      .FD = false,      //VCU_BSI_Wakeup_27A message 50ms periodic (Perfectly emulated in Battery-Emulator)
      .ext_ID = false,  // NOTE. Changes on BMS state
      .DLC = 8,         //Contains SEV main state, position of the BSI shunt park, ACC status
      .ID = 0x27A,      // electric network state, powetrain status, Wakeups, diagmux, APC activation
      .data = {0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_3D0 = {.FD = false,      //Not in logs, but makes speed go to 0km/h in diag tool when we send this
                        .ext_ID = false,  //Only sent in idle state
                        .DLC = 8,
                        .ID = 0x3D0,
                        .data = {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_345 = {.FD = false,      //DC1_345 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x345,
                        .data = {0x45, 0x57, 0x00, 0x04, 0x00, 0x00, 0x06, 0x31}};
  static constexpr CAN_frame ECMP_382 = {
      //BSIInfo_382 (VCU) PSA specific 100ms periodic (Perfectly emulated in Battery-Emulator)
      .FD = false,  //Same content always, fully static
      .ext_ID = false,
      .DLC = 8,
      .ID = 0x382,  //Frame1 has rollerbenchmode request, frame2 has generic powertrain cycle sync status
      .data = {0x02, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_3A2 = {.FD = false,      //OBC2_3A2 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x3A2,
                        .data = {0x03, 0xE8, 0x00, 0x00, 0x81, 0x00, 0x08, 0x02}};
  CAN_frame ECMP_3A3 = {.FD = false,      //OBC1_3A3 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x3A3,
                        .data = {0x4A, 0x4A, 0x40, 0x00, 0x00, 0x08, 0x00, 0x0F}};
  static constexpr CAN_frame ECMP_439 = {.FD = false,      //OBC4 1s periodic (Perfectly emulated in Battery-Emulator)
                                         .ext_ID = false,  //Same content always, fully static
                                         .DLC = 8,
                                         .ID = 0x439,
                                         .data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};

  CAN_frame ECMP_552 = {.FD = false,  //VCU_552 1s periodic (Perfectly handled in Battery-Emulator)
                        .ext_ID = false,
                        .DLC = 8,     //552 seems to be tracking time in byte 0-3
                        .ID = 0x552,  // distance in km in byte 4-6, temporal reset counter in byte 7
                        .data = {0x00, 0x02, 0x95, 0x6D, 0x00, 0xD7, 0xB5, 0xFE}};

  CAN_frame ECMP_POLL = {.FD = false, .ext_ID = false, .DLC = 4, .ID = 0x6B4, .data = {0x03, 0x22, 0xD8, 0x66}};
  static constexpr CAN_frame ECMP_ACK = {.FD = false,  //Ack frame
                                         .ext_ID = false,
                                         .DLC = 3,
                                         .ID = 0x6B4,
                                         .data = {0x30, 0x00, 0x00}};
  static constexpr CAN_frame ECMP_DIAG_START = {.FD = false,
                                                .ext_ID = false,
                                                .DLC = 3,
                                                .ID = 0x6B4,
                                                .data = {0x02, 0x10, 0x03}};
  //Start diagnostic session (extended diagnostic session, mode 0x10 with sub-mode 0x03)
  static constexpr CAN_frame ECMP_DIAG_DEFAULT = {.FD = false,
                                                  .ext_ID = false,
                                                  .DLC = 3,
                                                  .ID = 0x6B4,
                                                  .data = {0x02, 0x10, 0x01}};
  //Return to Default Session (0x10 0x01) — triggers DCM session-change callback 0x8019DAB2,
  //releasing 0xDFE1 override (0x5000A998 = 0xAAAAAAAA) and re-enabling normal BMS IMD.
  static constexpr CAN_frame ECMP_TESTER_PRESENT_FUNC = {
      .FD = false,
      .ext_ID = false,
      .DLC = 8,
      .ID = 0x7FF,
      .data = {0x02, 0x3E, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00}};
  //Functional UDS TesterPresent with suppressPosRspMsg=1 (0x3E 0x80) on Stellantis functional ID 0x7FF
  //(CanIf table 2 PDU 1 -> CanTp_RxIndication). Resets DCM 5.00s S3Server timer with zero 0x694 reply.
  static constexpr CAN_frame ECMP_CONTACTOR_RESET_START = {.FD = false,
                                                           .ext_ID = false,
                                                           .DLC = 5,
                                                           .ID = 0x6B4,
                                                           .data = {0x04, 0x31, 0x01, 0xDD, 0x35}};
  static constexpr CAN_frame ECMP_CONTACTOR_RESET_PROGRESS = {.FD = false,
                                                              .ext_ID = false,
                                                              .DLC = 5,
                                                              .ID = 0x6B4,
                                                              .data = {0x04, 0x31, 0x03, 0xDD, 0x35}};
  static constexpr CAN_frame ECMP_COLLISION_RESET_START = {.FD = false,
                                                           .ext_ID = false,
                                                           .DLC = 5,
                                                           .ID = 0x6B4,
                                                           .data = {0x04, 0x31, 0x01, 0xDF, 0x60}};
  static constexpr CAN_frame ECMP_COLLISION_RESET_PROGRESS = {.FD = false,
                                                              .ext_ID = false,
                                                              .DLC = 5,
                                                              .ID = 0x6B4,
                                                              .data = {0x04, 0x31, 0x03, 0xDF, 0x60}};
  static constexpr CAN_frame ECMP_ISOLATION_RESET_START = {.FD = false,
                                                           .ext_ID = false,
                                                           .DLC = 5,
                                                           .ID = 0x6B4,
                                                           .data = {0x04, 0x31, 0x01, 0xDF, 0x46}};
  static constexpr CAN_frame ECMP_ISOLATION_RESET_PROGRESS = {.FD = false,
                                                              .ext_ID = false,
                                                              .DLC = 5,
                                                              .ID = 0x6B4,
                                                              .data = {0x04, 0x31, 0x03, 0xDF, 0x46}};
  static constexpr CAN_frame ECMP_RESET_DONE = {.FD = false,
                                                .ext_ID = false,
                                                .DLC = 3,
                                                .ID = 0x6B4,
                                                .data = {0x02, 0x3E, 0x00}};
  static constexpr CAN_frame ECMP_FACTORY_MODE_ACTIVATION = {.FD = false,
                                                             .ext_ID = false,
                                                             .DLC = 5,
                                                             .ID = 0x6B4,
                                                             .data = {0x04, 0x2E, 0xD9, 0x00, 0x01}};
  static constexpr CAN_frame ECMP_FACTORY_MODE_DEACTIVATION = {.FD = false,
                                                               .ext_ID = false,
                                                               .DLC = 5,
                                                               .ID = 0x6B4,
                                                               .data = {0x04, 0x2E, 0xD9, 0x00, 0x00}};
  // Firmware Routine 0xDFE1 (Verified in FF0.hex @ 0x8019FDC2 / 0x8019FE98 / 0x80162812 / 0x8019DAB2):
  // 0x01 Start writes 0x5000C040=1 & 0x5000A998=0x55555555 (forces IMD ON);
  // 0x02 Stop writes 0x5000C040=0 while KEEPING 0x5000A998=0x55555555 (locks IMD OFF: 0x60019635=0 / DID 0xD478=0);
  // 0x10 0x01 Default Session (or S3Server timeout) runs 0x8019DAB2, releasing 0x5000A998=0xAAAAAAAA (normal IMD).
  static constexpr CAN_frame ECMP_DISABLE_ISOLATION_START = {.FD = false,
                                                             .ext_ID = false,
                                                             .DLC = 5,
                                                             .ID = 0x6B4,
                                                             .data = {0x04, 0x31, 0x01, 0xDF, 0xE1}};
  static constexpr CAN_frame ECMP_DISABLE_ISOLATION_STOP = {.FD = false,
                                                            .ext_ID = false,
                                                            .DLC = 5,
                                                            .ID = 0x6B4,
                                                            .data = {0x04, 0x31, 0x02, 0xDF, 0xE1}};
  static constexpr CAN_frame ECMP_DISABLE_ISOLATION_PROGRESS = {.FD = false,
                                                                .ext_ID = false,
                                                                .DLC = 5,
                                                                .ID = 0x6B4,
                                                                .data = {0x04, 0x31, 0x03, 0xDF, 0xE1}};
  // Additional zero-arg extended-session routines verified in CATL-BMU_CTE1 EMC00
  static constexpr CAN_frame ECMP_ROUTINE_0400_START = {.FD = false,
                                                        .ext_ID = false,
                                                        .DLC = 5,
                                                        .ID = 0x6B4,
                                                        .data = {0x04, 0x31, 0x01, 0x04, 0x00}};
  static constexpr CAN_frame ECMP_ROUTINE_DD0B_START = {.FD = false,
                                                        .ext_ID = false,
                                                        .DLC = 5,
                                                        .ID = 0x6B4,
                                                        .data = {0x04, 0x31, 0x01, 0xDD, 0x0B}};
  static constexpr CAN_frame ECMP_ROUTINE_DFE3_START = {.FD = false,
                                                        .ext_ID = false,
                                                        .DLC = 5,
                                                        .ID = 0x6B4,
                                                        .data = {0x04, 0x31, 0x01, 0xDF, 0xE3}};
  CAN_frame ECMP_CUSTOM_ROUTINE_REQ = {.FD = false,
                                       .ext_ID = false,
                                       .DLC = 8,
                                       .ID = 0x6B4,
                                       .data = {0x04, 0x31, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_CUSTOM_ROUTINE_CF = {.FD = false,
                                      .ext_ID = false,
                                      .DLC = 8,
                                      .ID = 0x6B4,
                                      .data = {0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_WRITE_DID_U32_REQ = {.FD = false,
                                      .ext_ID = false,
                                      .DLC = 8,
                                      .ID = 0x6B4,
                                      .data = {0x07, 0x2E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  static constexpr CAN_frame ECMP_ACK_MESSAGE = {.FD = false,
                                                 .ext_ID = false,
                                                 .DLC = 3,
                                                 .ID = 0x6B4,
                                                 .data = {0x02, 0x3E, 0x00}};

#ifdef SIMULATE_ENTIRE_VEHICLE_ECMP
  static constexpr CAN_frame ECMP_0AE = {.FD = false,
                                         .ext_ID = false,
                                         .DLC = 5,
                                         .ID = 0x0AE,
                                         .data = {0x04, 0x77, 0x7A, 0x5E, 0xDF}};
  static constexpr CAN_frame ECMP_041 = {.FD = false, .ext_ID = false, .DLC = 1, .ID = 0x041, .data = {0x00}};
  CAN_frame ECMP_486 = {.FD = false,      //??? 1s periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x486,
                        .data = {0x80, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}};
  static constexpr CAN_frame ECMP_786 = {.FD = false,      //1s periodic
                                         .ext_ID = false,  //Always static in HV mode
                                         .DLC = 8,
                                         .ID = 0x786,
                                         .data = {0x38, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}};
  static constexpr CAN_frame ECMP_591 = {.FD = false,      //1s periodic
                                         .ext_ID = false,  //Always static in HV mode
                                         .DLC = 8,
                                         .ID = 0x591,
                                         .data = {0x38, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}};
  CAN_frame ECMP_794 = {.FD = false,  //BMS TX frame in FF0.hex CanIf table
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x794,
                        .data = {0xB8, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}};  // NOTE. Changes on BMS state
  static constexpr CAN_frame ECMP_55F = {.FD = false,      //5s periodic (Perfectly emulated in Battery-Emulator)
                                         .ext_ID = false,  //Same content always, fully static
                                         .DLC = 1,
                                         .ID = 0x55F,
                                         .data = {0x82}};
  CAN_frame ECMP_31D = {.FD = false,      //??? 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  //Same content always, fully static
                        .DLC = 8,
                        .ID = 0x31D,
                        .data = {0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x42}};
  CAN_frame ECMP_351 = {.FD = false,      //??? 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x351,
                        .data = {0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x0E}};
  CAN_frame ECMP_372 = {.FD = false,      //??? 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x372,
                        .data = {0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};  // NOTE. Changes on BMS state
  static constexpr CAN_frame ECMP_37F = {
      .FD = false,      //??? 100ms periodic (Perfectly emulated in Battery-Emulator)
      .ext_ID = false,  // Seems to be a bunch of temperature measurements? Static for now
      .DLC = 8,
      .ID = 0x37F,
      .data = {0x45, 0x49, 0x51, 0x45, 0x45, 0x00, 0x45, 0x45}};
  static constexpr CAN_frame ECMP_0A6 = {
      .FD = false,
      .ext_ID = false,
      .DLC = 2,
      .ID = 0x0A6,
      .data = {0x02, 0x00}};              //Content changes after 12minutes of runtime (not emulated)
  CAN_frame ECMP_383 = {.FD = false,      //??? 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x383,
                        .data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame ECMP_31E = {.FD = false,      //??? 100ms periodic (Perfectly emulated in Battery-Emulator)
                        .ext_ID = false,  // NOTE. Changes on BMS state
                        .DLC = 8,
                        .ID = 0x31E,
                        .data = {0x48, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08}};
#endif

  uint32_t ticks_552 = 0x0BC8CFC6;
  uint32_t odometer_km_552 = 0x00D7B5;  // 24-bit distance in km broadcast in CAN 0x552 bytes 4-6
  bool odometer_km_overridden = false;
  uint32_t battery_MaxChargePower30s_W = 0;
  uint32_t battery_MaxChargePower10s_W = 0;
  uint32_t battery_MaxDischargePower30s_W = 0;
  uint32_t battery_MaxDischargePower10s_W = 0;
  uint32_t pid_insulation_res_neg = NOT_SAMPLED_YET;
  uint32_t pid_insulation_res_pos = NOT_SAMPLED_YET;
  uint32_t pid_max_current_10s = NOT_SAMPLED_YET;
  uint32_t pid_max_discharge_10s = NOT_SAMPLED_YET;
  uint32_t pid_max_discharge_30s = NOT_SAMPLED_YET;
  uint32_t pid_max_charge_10s = NOT_SAMPLED_YET;
  uint32_t pid_max_charge_30s = NOT_SAMPLED_YET;
  uint32_t pid_energy_capacity = NOT_SAMPLED_YET;
  uint32_t pid_insulation_res = NOT_SAMPLED_YET;
  uint32_t pid_crash_counter = NOT_SAMPLED_YET;
  uint32_t pid_last_can_failure_detail = NOT_SAMPLED_YET;
  uint32_t pid_vehicle_speed = NOT_SAMPLED_YET;
  uint32_t pid_time_spent_over_55c = NOT_SAMPLED_YET;
  uint32_t pid_contactor_closing_counter = NOT_SAMPLED_YET;
  uint32_t pid_date_of_manufacture = NOT_SAMPLED_YET;
  uint64_t pid_current_time = NOT_SAMPLED_YET;
  uint8_t pid_current_time_bytes[6] = {0};
  bool pid_current_time_valid = false;
  uint32_t pid_time_sent_by_car = NOT_SAMPLED_YET;
  // Newly added firmware DID backing variables (Odometer, SOH cluster, lifetime counters)
  uint32_t pid_odometer_raw = 0;  // 0xD49C (4B, scaled raw / 1024.0 km)
  bool pid_odometer_valid = false;
  uint32_t pid_car_distance_d4cc = 0;  // 0xD4CC (4B, adjacent to 0xD4CA)
  bool pid_car_distance_d4cc_valid = false;
  uint32_t pid_car_counter_d4cd = 0;  // 0xD4CD (4B)
  bool pid_car_counter_d4cd_valid = false;
  uint32_t pid_car_counter_d4cf = 0;  // 0xD4CF (4B)
  bool pid_car_counter_d4cf_valid = false;
  uint32_t pid_lifetime_counter_d417 = 0;  // 0xD417 (4B R+W, adjacent to contactor counter)
  bool pid_lifetime_counter_d417_valid = false;
  uint32_t pid_lifetime_counter_d418 = 0;  // 0xD418 (4B R+W)
  bool pid_lifetime_counter_d418_valid = false;
  uint32_t pid_soh_extended_d4b8 = 0;  // 0xD4B8 (4B)
  bool pid_soh_extended_d4b8_valid = false;
  uint16_t pid_pack_soh_d4b0 = 0;  // 0xD4B0 (2B)
  bool pid_pack_soh_d4b0_valid = false;
  uint16_t pid_pack_soh_d4b1 = 0;  // 0xD4B1 (2B)
  bool pid_pack_soh_d4b1_valid = false;
  uint8_t pid_soh_status_d4b2 = NOT_SAMPLED_YET;  // 0xD4B2 (1B)
  uint8_t pid_soh_status_d4b3 = NOT_SAMPLED_YET;  // 0xD4B3 (1B)
  uint16_t pid_energy_ext_d861 = 0;  // 0xD861 (2B)
  bool pid_energy_ext_d861_valid = false;
  uint16_t pid_energy_cfg_d862 = 0;  // 0xD862 (2B R+W)
  bool pid_energy_cfg_d862_valid = false;
  uint16_t pid_energy_cfg_d863 = 0;  // 0xD863 (2B R+W)
  bool pid_energy_cfg_d863_valid = false;
  uint8_t pid_bms_flag_d866 = NOT_SAMPLED_YET;  // 0xD866 (1B — default in ECMP_POLL)
  uint8_t pid_bms_flag_d867 = NOT_SAMPLED_YET;  // 0xD867 (1B)
  uint8_t pid_bms_flag_d868 = NOT_SAMPLED_YET;  // 0xD868 (1B)
  // Full 10-contactor cycle counter bank (5 paired Core0/Core1 4B R+W counters; ROM max 200k HV / 100k Precharge)
  bool pid_contactor_closing_counter_valid = false;
  uint32_t pid_contactor_main_b_counter_2 = 0;  // 0xD419 (4B R+W, limit 200k)
  bool pid_contactor_main_b_counter_2_valid = false;
  uint32_t pid_contactor_precharge_counter_1 = 0;  // 0xD41E (4B R+W, limit 100k)
  bool pid_contactor_precharge_counter_1_valid = false;
  uint32_t pid_contactor_precharge_counter_2 = 0;  // 0xD41F (4B R+W, limit 100k)
  bool pid_contactor_precharge_counter_2_valid = false;
  uint32_t pid_contactor_fc_b_counter_1 = 0;  // 0xD420 (4B R+W, limit 200k)
  bool pid_contactor_fc_b_counter_1_valid = false;
  uint32_t pid_contactor_fc_b_counter_2 = 0;  // 0xD421 (4B R+W, limit 200k)
  bool pid_contactor_fc_b_counter_2_valid = false;
  uint32_t pid_contactor_fc_a_counter_1 = 0;  // 0xD422 (4B R+W, limit 200k)
  bool pid_contactor_fc_a_counter_1_valid = false;
  uint32_t pid_contactor_fc_a_counter_2 = 0;  // 0xD423 (4B R+W, limit 200k)
  bool pid_contactor_fc_a_counter_2_valid = false;
  // Additional contactor, HV bus, capacity, lifetime history & ECU identification DIDs
  uint8_t pid_contactor_life_status = NOT_SAMPLED_YET;  // 0xD407 (1B)
  uint8_t pid_fc_pos_cont_status = NOT_SAMPLED_YET;     // 0xD454 (1B)
  uint8_t pid_fc_neg_cont_status = NOT_SAMPLED_YET;     // 0xD455 (1B)
  uint16_t pid_hv_bus_voltage_d433 = 0;                 // 0xD433 (2B, Q12.4 = 1/16 V)
  bool pid_hv_bus_voltage_d433_valid = false;
  uint16_t pid_hv_bus_voltage_d434 = 0;                 // 0xD434 (2B, Q12.4 = 1/16 V)
  bool pid_hv_bus_voltage_d434_valid = false;
  uint16_t pid_hv_bus_voltage_d435 = 0;                 // 0xD435 (2B, Q12.4 = 1/16 V)
  bool pid_hv_bus_voltage_d435_valid = false;
  uint16_t pid_hv_bus_voltage_d436 = 0;                 // 0xD436 (2B, Q12.4 = 1/16 V)
  bool pid_hv_bus_voltage_d436_valid = false;
  uint16_t pid_hv_bus_voltage_d437 = 0;                 // 0xD437 (2B, Q12.4 = 1/16 V)
  bool pid_hv_bus_voltage_d437_valid = false;
  uint16_t pid_aux_voltage_d472 = 0;                    // 0xD472 (2B, mV)
  bool pid_aux_voltage_d472_valid = false;
  uint16_t pid_capacity_cfg_d410 = 0;                   // 0xD410 (2B R+W)
  bool pid_capacity_cfg_d410_valid = false;
  uint32_t pid_history_counter_d449 = 0;                // 0xD449 (4B R, idx 1)
  bool pid_history_counter_d449_valid = false;
  uint32_t pid_history_counter_d44a = 0;                // 0xD44A (4B R, idx 2)
  bool pid_history_counter_d44a_valid = false;
  uint32_t pid_history_counter_d45f = 0;                // 0xD45F (4B R, idx 3)
  bool pid_history_counter_d45f_valid = false;
  uint32_t pid_history_counter_d462 = 0;                // 0xD462 (4B R, idx 4)
  bool pid_history_counter_d462_valid = false;
  uint32_t pid_history_counter_d463 = 0;                // 0xD463 (4B R, idx 7)
  bool pid_history_counter_d463_valid = false;
  uint32_t pid_history_counter_d464 = 0;                // 0xD464 (4B R, idx 6)
  bool pid_history_counter_d464_valid = false;
  uint8_t pid_cell_soh_flags_d4b6[27] = {0};            // 0xD4B6 (27B = 2b x 108 cells)
  bool pid_cell_soh_flags_d4b6_valid = false;
  uint8_t pid_cell_health_d4b7[54] = {0};               // 0xD4B7 (54B)
  bool pid_cell_health_d4b7_valid = false;
  uint8_t pid_ecu_ref_f080[22] = {0};                   // 0xF080 (22B)
  uint8_t pid_ecu_ref_f080_len = 0;
  uint8_t pid_ecu_cal_ref_f08f[23] = {0};               // 0xF08F (23B)
  uint8_t pid_ecu_cal_ref_f08f_len = 0;
  uint8_t pid_ecu_trace_f0fe[24] = {0};                 // 0xF0FE (24B)
  uint8_t pid_ecu_trace_f0fe_len = 0;
  uint8_t pid_boot_sw_id_f180[13] = {0};                // 0xF180 (13B)
  uint8_t pid_boot_sw_id_f180_len = 0;
  uint8_t pid_active_diag_session = NOT_SAMPLED_YET;       // 0xF186 (1B)
  uint8_t pid_insulation_monitor_state = NOT_SAMPLED_YET;  // 0xD478 (1B — live 0x60019635 IMD enable: 0=OFF, 1=ON)
  uint8_t pid_ecu_serial_f18c[32] = {0};                   // 0xF18C (0..32B)
  uint8_t pid_ecu_serial_f18c_len = 0;
  int32_t pid_current = NOT_SAMPLED_YET;
  uint8_t pid_hw_version_num[18] = {0};  // 17 bytes + null terminator
  bool pid_hw_version_valid = false;
  uint8_t pid_sw_version_num[18] = {0};  // 17 bytes + null terminator
  bool pid_sw_version_valid = false;
  bool pid_battery_serial_valid = false;
  bool cell_soh_valid = false;

  static const uint8_t NOT_SAMPLED_YET = 255;
  static const uint8_t COMPLETED_STATE = 0;

  static const uint16_t PID_WELD_CHECK = 0xD814;
  static const uint16_t PID_CONT_REASON_OPEN = 0xD812;
  static const uint16_t PID_CONTACTOR_STATUS = 0xD813;
  static const uint16_t PID_NEG_CONT_CONTROL = 0xD44F;
  static const uint16_t PID_NEG_CONT_STATUS = 0xD453;
  static const uint16_t PID_POS_CONT_CONTROL = 0xD44E;
  static const uint16_t PID_POS_CONT_STATUS = 0xD452;
  static const uint16_t PID_CONTACTOR_NEGATIVE = 0xD44C;
  static const uint16_t PID_CONTACTOR_POSITIVE = 0xD44D;
  static const uint16_t PID_PRECHARGE_RELAY_CONTROL = 0xD44B;
  static const uint16_t PID_PRECHARGE_RELAY_STATUS = 0xD451;
  static const uint16_t PID_RECHARGE_STATUS = 0xD864;
  static const uint16_t PID_DELTA_TEMPERATURE = 0xD878;
  static const uint16_t PID_COLDEST_MODULE = 0xD446;
  static const uint16_t PID_LOWEST_TEMPERATURE = 0xD87D;
  static const uint16_t PID_AVERAGE_TEMPERATURE = 0xD877;
  static const uint16_t PID_HIGHEST_TEMPERATURE = 0xD817;
  static const uint16_t PID_HOTTEST_MODULE = 0xD445;
  static const uint16_t PID_AVG_CELL_VOLTAGE = 0xD43D;
  static const uint16_t PID_CURRENT = 0xD816;
  static const uint16_t PID_INSULATION_NEG = 0xD87C;
  static const uint16_t PID_INSULATION_POS = 0xD87B;
  static const uint16_t PID_MAX_CURRENT_10S = 0xD876;
  static const uint16_t PID_MAX_DISCHARGE_10S = 0xD873;
  static const uint16_t PID_MAX_DISCHARGE_30S = 0xD874;
  static const uint16_t PID_MAX_CHARGE_10S = 0xD871;
  static const uint16_t PID_MAX_CHARGE_30S = 0xD872;
  static const uint16_t PID_ENERGY_CAPACITY = 0xD860;
  static const uint16_t PID_HIGH_CELL_NUM = 0xD43B;
  static const uint16_t PID_LOW_CELL_NUM = 0xD43C;
  static const uint16_t PID_SUM_OF_CELLS = 0xD438;
  static const uint16_t PID_CELL_MIN_CAPACITY = 0xD413;
  static const uint16_t PID_CELL_VOLTAGE_MEAS_STATUS = 0xD48A;
  static const uint16_t PID_INSULATION_RES = 0xD47A;
  static const uint16_t PID_PACK_VOLTAGE = 0xD815;
  static const uint16_t PID_HIGH_CELL_VOLTAGE = 0xD870;
  static const uint16_t PID_ALL_CELL_VOLTAGES = 0xD440;  //Multi-frame
  static const uint16_t PID_LOW_CELL_VOLTAGE = 0xD86F;
  static const uint16_t PID_BATTERY_ENERGY = 0xD865;
  static const uint16_t PID_CELLBALANCE_STATUS = 0xD46F;      //Multi-frame?
  static const uint16_t PID_CELLBALANCE_HWERR_MASK = 0xD470;  //Multi-frame
  static const uint16_t PID_CRASH_COUNTER = 0xD42F;
  static const uint16_t PID_WIRE_CRASH = 0xD87F;
  static const uint16_t PID_CAN_CRASH = 0xD48D;
  static const uint16_t PID_HISTORY_DATA = 0xD465;
  static const uint16_t PID_LOWSOC_COUNTER = 0xD492;           //Not supported on all batteries
  static const uint16_t PID_LAST_CAN_FAILURE_DETAIL = 0xD89E;  //Not supported on all batteries
  static const uint16_t PID_HW_VERSION_NUM = 0xF193;           //Not supported on all batteries Multiframe
  static const uint16_t PID_SW_VERSION_NUM = 0xF195;           //Not supported on all batteries Multiframe
  static const uint16_t PID_FACTORY_MODE_CONTROL = 0xD900;
  static const uint16_t PID_BATTERY_SERIAL = 0xD901;
  static const uint16_t PID_ALL_CELL_SOH = 0xD4B5;
  static const uint16_t PID_AUX_FUSE_STATE = 0xD86C;
  static const uint16_t PID_BATTERY_STATE = 0xD811;
  static const uint16_t PID_PRECHARGE_SHORT_CIRCUIT = 0xD4D8;
  static const uint16_t PID_ESERVICE_PLUG_STATE = 0xD86A;
  static const uint16_t PID_MAINFUSE_STATE = 0xD86B;
  static const uint16_t PID_MOST_CRITICAL_FAULT = 0xD481;
  static const uint16_t PID_CURRENT_TIME = 0xD47F;
  static const uint16_t PID_TIME_SENT_BY_CAR = 0xD4CA;
  static const uint16_t PID_12V = 0xD822;
  static const uint16_t PID_12V_ABNORMAL = 0xD42B;
  static const uint16_t PID_HVIL_IN_VOLTAGE = 0xD46B;
  static const uint16_t PID_HVIL_OUT_VOLTAGE = 0xD46A;
  static const uint16_t PID_HVIL_STATE = 0xD869;
  static const uint16_t PID_BMS_STATE = 0xD45A;
  static const uint16_t PID_VEHICLE_SPEED = 0xD802;
  static const uint16_t PID_TIME_SPENT_OVER_55C = 0xE082;
  static const uint16_t PID_CONTACTOR_CLOSING_COUNTER = 0xD416;
  static const uint16_t PID_DATE_OF_MANUFACTURE = 0xF18B;
  // Newly mapped DIDs verified from CATL-BMU_CTE1 EMC00 (FF0.hex @ 0x801BE348)
  static const uint16_t PID_ODOMETER = 0xD49C;                 // 4B R  — Vehicle odometer (raw / 1024.0 km)
  static const uint16_t PID_PACK_SOH_D4B0 = 0xD4B0;            // 2B R  — Pack SOH cluster candidate (adjacent to 0xD4B5)
  static const uint16_t PID_PACK_SOH_D4B1 = 0xD4B1;            // 2B R  — Pack SOH cluster candidate (adjacent to 0xD4B5)
  static const uint16_t PID_SOH_STATUS_D4B2 = 0xD4B2;          // 1B R  — SOH status / flag
  static const uint16_t PID_SOH_STATUS_D4B3 = 0xD4B3;          // 1B R  — SOH status / flag
  static const uint16_t PID_SOH_EXTENDED_D4B8 = 0xD4B8;        // 4B R  — Extended SOH metric
  static const uint16_t PID_CAR_DISTANCE_D4CC = 0xD4CC;        // 4B R  — Distance/time counter adjacent to 0xD4CA
  static const uint16_t PID_CAR_COUNTER_D4CD = 0xD4CD;         // 4B R  — Counter adjacent to 0xD4CA
  static const uint16_t PID_CAR_COUNTER_D4CF = 0xD4CF;         // 4B R  — Counter adjacent to 0xD4CA
  static const uint16_t PID_LIFETIME_COUNTER_D417 = 0xD417;    // 4B R+W — Lifetime counter adjacent to 0xD416
  static const uint16_t PID_LIFETIME_COUNTER_D418 = 0xD418;    // 4B R+W — Lifetime counter adjacent to 0xD416
  static const uint16_t PID_ENERGY_EXT_D861 = 0xD861;          // 2B R  — Energy / health metric adjacent to 0xD860
  static const uint16_t PID_ENERGY_CFG_D862 = 0xD862;          // 2B R+W — Energy / health config adjacent to 0xD860
  static const uint16_t PID_ENERGY_CFG_D863 = 0xD863;          // 2B R+W — Energy / health config adjacent to 0xD860
  static const uint16_t PID_BMS_FLAG_D866 = 0xD866;            // 1B R  — Status flag (original ECMP_POLL default)
  static const uint16_t PID_BMS_FLAG_D867 = 0xD867;            // 1B R  — Status flag
  static const uint16_t PID_BMS_FLAG_D868 = 0xD868;            // 1B R  — Status flag
  // Full 10-contactor cycle counter DIDs (all 4B R+W in Extended Session)
  static const uint16_t PID_CONTACTOR_MAIN_B_COUNTER_2 = 0xD419;     // 4B R+W — Main Contactor B counter 2 (max 200k)
  static const uint16_t PID_CONTACTOR_PRECHARGE_COUNTER_1 = 0xD41E;  // 4B R+W — Precharge Relay counter 1 (max 100k)
  static const uint16_t PID_CONTACTOR_PRECHARGE_COUNTER_2 = 0xD41F;  // 4B R+W — Precharge Relay counter 2 (max 100k)
  static const uint16_t PID_CONTACTOR_FC_B_COUNTER_1 = 0xD420;       // 4B R+W — DC Fast-Charge B counter 1 (max 200k)
  static const uint16_t PID_CONTACTOR_FC_B_COUNTER_2 = 0xD421;       // 4B R+W — DC Fast-Charge B counter 2 (max 200k)
  static const uint16_t PID_CONTACTOR_FC_A_COUNTER_1 = 0xD422;       // 4B R+W — DC Fast-Charge A counter 1 (max 200k)
  static const uint16_t PID_CONTACTOR_FC_A_COUNTER_2 = 0xD423;       // 4B R+W — DC Fast-Charge A counter 2 (max 200k)
  // Additional contactor, HV bus, capacity, history & ECU ID DIDs (from FF0.hex audit)
  static const uint16_t PID_CONTACTOR_LIFE_STATUS = 0xD407;          // 1B R  — Contactor/pack summary status
  static const uint16_t PID_CAPACITY_CFG_D410 = 0xD410;              // 2B R+W — Capacity/SOH config word
  static const uint16_t PID_HV_BUS_VOLTAGE_D433 = 0xD433;            // 2B R  — HV bus voltage A (Q12.4 = 1/16 V)
  static const uint16_t PID_HV_BUS_VOLTAGE_D434 = 0xD434;            // 2B R  — HV bus voltage B (Q12.4 = 1/16 V)
  static const uint16_t PID_HV_BUS_VOLTAGE_D435 = 0xD435;            // 2B R  — HV bus voltage C (Q12.4 = 1/16 V)
  static const uint16_t PID_HV_BUS_VOLTAGE_D436 = 0xD436;            // 2B R  — HV bus voltage D (Q12.4 = 1/16 V)
  static const uint16_t PID_HV_BUS_VOLTAGE_D437 = 0xD437;            // 2B R  — HV bus voltage E (Q12.4 = 1/16 V)
  static const uint16_t PID_HISTORY_COUNTER_D449 = 0xD449;           // 4B R  — Indexed history counter #1
  static const uint16_t PID_HISTORY_COUNTER_D44A = 0xD44A;           // 4B R  — Indexed history counter #2
  static const uint16_t PID_FC_POS_CONT_STATUS = 0xD454;             // 1B R  — Fast-Charge Positive Contactor Status
  static const uint16_t PID_FC_NEG_CONT_STATUS = 0xD455;             // 1B R  — Fast-Charge Negative Contactor Status
  static const uint16_t PID_HISTORY_COUNTER_D45F = 0xD45F;           // 4B R  — Indexed history counter #3
  static const uint16_t PID_HISTORY_COUNTER_D462 = 0xD462;           // 4B R  — Indexed history counter #4
  static const uint16_t PID_HISTORY_COUNTER_D463 = 0xD463;           // 4B R  — Indexed history counter #7
  static const uint16_t PID_HISTORY_COUNTER_D464 = 0xD464;           // 4B R  — Indexed history counter #6
  static const uint16_t PID_AUX_VOLTAGE_D472 = 0xD472;               // 2B R  — Aux supply voltage (mV)
  static const uint16_t PID_INSULATION_MONITOR_STATE = 0xD478;       // 1B R  — Live IMD hardware enable (0=OFF, 1=ON)
  static const uint16_t PID_CELL_SOH_FLAGS_D4B6 = 0xD4B6;            // 27B R — 2-bit x 108 cell health/status flags
  static const uint16_t PID_CELL_HEALTH_D4B7 = 0xD4B7;               // 54B R — Cell/module health status array
  static const uint16_t PID_ECU_REF_F080 = 0xF080;                   // 22B R — Stellantis ECU Reference
  static const uint16_t PID_ECU_CAL_REF_F08F = 0xF08F;               // 23B R — ECU Calibration/HW Reference
  static const uint16_t PID_ECU_TRACE_F0FE = 0xF0FE;                 // 24B R — ECU Build/Trace ID
  static const uint16_t PID_BOOT_SW_ID_F180 = 0xF180;                // 13B R — Boot Software ID
  static const uint16_t PID_ACTIVE_DIAG_SESSION = 0xF186;            // 1B R  — Active UDS Diagnostic Session
  static const uint16_t PID_ECU_SERIAL_F18C = 0xF18C;                // 0..32B R — ECU Serial Number
  uint16_t battery_voltage = 0;
  uint16_t battery_soc = 0;
  uint16_t cellvoltages[108];
  uint16_t cell_soh[108] = {0};
  uint16_t min_cell_soh = NOT_SAMPLED_YET;
  uint16_t max_cell_soh = NOT_SAMPLED_YET;
  uint16_t avg_cell_soh = NOT_SAMPLED_YET;
  uint16_t battery_AllowedMaxChargeCurrent = 0;
  uint16_t battery_AllowedMaxDischargeCurrent = 0;
  uint16_t battery_insulationResistanceKOhm = 0;
  uint16_t pid_lowsoc_counter = NOT_SAMPLED_YET;
  uint16_t poll_state = PID_WELD_CHECK;
  uint16_t incoming_poll = 0;
  uint16_t pid_hvil_out_voltage = NOT_SAMPLED_YET;
  uint16_t pid_most_critical_fault = NOT_SAMPLED_YET;
  uint16_t pid_avg_cell_voltage = NOT_SAMPLED_YET;
  uint16_t pid_sum_of_cells = NOT_SAMPLED_YET;
  uint16_t pid_cell_min_capacity = NOT_SAMPLED_YET;
  uint16_t pid_pack_voltage = NOT_SAMPLED_YET;
  uint16_t pid_high_cell_voltage = NOT_SAMPLED_YET;
  uint16_t pid_low_cell_voltage = NOT_SAMPLED_YET;
  uint16_t pid_battery_energy = 0;
  uint16_t pid_12v = 12345;  //Initialized to over 12V to not trigger low 12V event
  uint16_t pid_hvil_in_voltage = NOT_SAMPLED_YET;
  uint16_t SOE_MAX_CURRENT_TEMP = 0;
  uint16_t FRONT_MACHINE_POWER_LIMIT = 0;
  uint16_t REAR_MACHINE_POWER_LIMIT = 0;
  uint16_t EVSE_INSTANT_DC_HV_CURRENT = 0;
  uint16_t HV_BATT_SOE_HD = 0;
  uint16_t HV_BATT_SOE_MAX = 0;
  uint16_t HV_BATT_STABLE_CHARGE_POWER_HD = 0;
  uint16_t HV_BATT_STABLE_DISCH_POWER_HD = 0;
  uint16_t HV_BATT_NOMINAL_DISCH_POWER_HD = 0;
  uint16_t MAX_ALLOW_DISCHRG_CURRENT = 0;
  uint16_t HV_STORAGE_MAX_I = 0;
  uint16_t HV_BATT_PEAK_DISCH_POWER_HD = 0;
  uint16_t HV_BATT_PEAK_CH_POWER_HD = 0;
  uint16_t HV_BATT_NOM_CH_POWER_HD = 0;
  uint16_t MAX_ALLOW_CHRG_CURRENT = 0;
  uint16_t HV_BATT_FC_INSU_MINUS_RES, HV_BATT_FC_INSU_PLUS_RES, HV_BATT_FC_VHL_INSU_PLUS_RES,
      HV_BATT_ONLY_INSU_MINUS_RES = 0;
  uint16_t MIN_ALLOW_DISCHRG_VOLTAGE = 0;
  uint16_t HV_BATT_NOMINAL_DISCH_CURR_HD, HV_BATT_PEAK_DISCH_CURR_HD, HV_BATT_STABLE_DISCH_CURR_HD = 0;
  uint16_t HV_BATT_NOMINAL_CHARGE_CURR_HD, HV_BATT_PEAK_CHARGE_CURR_HD, HV_BATT_STABLE_CHARGE_CURR_HD = 0;
  uint16_t HV_BATT_REAL_VOLT_HD = 0;
  uint16_t HV_BATT_NOM_CH_VOLTAGE = 0;
  uint16_t HV_BATT_REAL_POWER_HD = 0;
  uint16_t MAX_ALLOW_CHRG_POWER = 0;
  uint16_t MAX_ALLOW_DISCHRG_POWER = 0;
  uint16_t HV_BATT_SOC = 0;
  uint16_t HV_BATT_GENERATED_HEAT_RATE = 0;
  uint16_t BMS_DC_RELAY_MES_EVSE_VOLTAGE = 0;
  uint16_t HV_BATT_COP_VOLTAGE = 0;

  int16_t HV_BATT_MAX_REAL_CURR = 0;
  int16_t HV_BATT_REAL_CURR_HD = 0;
  int16_t battery_current = 0;
  int16_t battery_highestTemperature = 0;
  int16_t battery_lowestTemperature = 0;
  int16_t HV_BATT_COP_CURRENT = 0;

  uint8_t ContactorResetStatemachine = 0;
  uint8_t CollisionResetStatemachine = 0;
  uint8_t IsolationResetStatemachine = 0;
  uint8_t timeSpentContactorReset = 0;
  uint8_t timeSpentCollisionReset = 0;
  uint8_t timeSpentIsolationReset = 0;
  uint8_t countIsolationReset = 0;
  uint8_t counter_10ms = 0;
  uint8_t counter_20ms = 0;
  uint8_t counter_50ms = 0;
  uint8_t counter_100ms = 0;
  uint8_t counter_010 = 0;
  uint8_t battery_MainConnectorState = 0;
  uint8_t battery_insulation_failure_diag = 0;
  uint8_t battery_FaultLevel = 0;
  uint8_t battery_FaultFlags_B0 = 0;
  uint8_t battery_FaultFlags_B1 = 0;
  uint8_t battery_OperatingMode = 0;
  uint8_t pid_welding_detection = NOT_SAMPLED_YET;
  uint8_t pid_reason_open = NOT_SAMPLED_YET;
  uint8_t pid_contactor_status = NOT_SAMPLED_YET;
  uint8_t pid_negative_contactor_control = NOT_SAMPLED_YET;
  uint8_t pid_negative_contactor_status = NOT_SAMPLED_YET;
  uint8_t pid_positive_contactor_control = NOT_SAMPLED_YET;
  uint8_t pid_positive_contactor_status = NOT_SAMPLED_YET;
  uint8_t pid_contactor_negative = NOT_SAMPLED_YET;
  uint8_t pid_contactor_positive = NOT_SAMPLED_YET;
  uint8_t pid_precharge_relay_control = NOT_SAMPLED_YET;
  uint8_t pid_precharge_relay_status = NOT_SAMPLED_YET;
  uint8_t pid_recharge_status = NOT_SAMPLED_YET;
  uint8_t pid_coldest_module = NOT_SAMPLED_YET;
  uint8_t pid_hottest_module = NOT_SAMPLED_YET;
  uint8_t pid_highest_cell_voltage_num = NOT_SAMPLED_YET;
  uint8_t pid_lowest_cell_voltage_num = NOT_SAMPLED_YET;
  uint8_t pid_cell_voltage_measurement_status = NOT_SAMPLED_YET;
  uint8_t pid_12v_abnormal = NOT_SAMPLED_YET;
  uint8_t pid_factory_mode_control = NOT_SAMPLED_YET;
  uint8_t pid_battery_serial[14] = {0};
  uint8_t pid_aux_fuse_state = NOT_SAMPLED_YET;
  uint8_t pid_battery_state = NOT_SAMPLED_YET;
  uint8_t pid_precharge_short_circuit = NOT_SAMPLED_YET;
  uint8_t pid_eservice_plug_state = NOT_SAMPLED_YET;
  uint8_t pid_mainfuse_state = NOT_SAMPLED_YET;
  uint8_t pid_hvil_state = NOT_SAMPLED_YET;
  uint8_t pid_bms_state = NOT_SAMPLED_YET;
  uint8_t pid_wire_crash = NOT_SAMPLED_YET;
  uint8_t pid_CAN_crash = NOT_SAMPLED_YET;
  uint8_t EVSE_STATE = 0;
  uint8_t CHECKSUM_FRAME_314, CHECKSUM_FRAME_3B4, CHECKSUM_FRAME_554, CHECKSUM_FRAME_373, CHECKSUM_FRAME_4F4,
      CHECKSUM_FRAME_414, CHECKSUM_FRAME_353, CHECKSUM_FRAME_474, CHECKSUM_FRAME_4D4 = 0;
  uint8_t FAST_CHARGE_CONTACTOR_STATE = 0;
  uint8_t BMS_FASTCHARGE_STATUS = 0;
  uint8_t HV_BATT_NOM_CH_CURRENT = 0;
  uint8_t TBMU_FAULT_TYPE = 0;
  uint8_t CONTACTORS_STATE = 0;
  uint8_t NUMBER_PROBE_TEMP_MAX, NUMBER_PROBE_TEMP_MIN = 0;
  uint8_t NUMBER_OF_TEMPERATURE_SENSORS_IN_BATTERY = 0;
  uint8_t NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY = 0;
  uint8_t CONTACTOR_OPENING_REASON = 0;

  int8_t pid_delta_temperature = 127;
  int8_t pid_lowest_temperature = 127;
  int8_t pid_average_temperature = 127;
  int8_t pid_highest_temperature = 127;
  int8_t BMS_PROBETEMP[7] = {0};
  int8_t TEMPERATURE_MINIMUM_C = 0;

  bool has_362_power_limits = false;
  bool battery_InsulationFaultFlag = false;
  bool battery_FaultActiveFlag = false;
  bool CMD_RESET_MIL = false;
  bool REQ_BLINK_STOP_AND_SERVICE_LAMP = false;
  bool REQ_MIL_LAMP_CONTINOUS = false;
  bool HV_BATT_CRASH_MEMORIZED = false;
  bool HV_BATT_COLD_CRANK_ACK = false;
  bool HV_BATT_CHARGE_NEEDED_STATE = false;
  bool RC01_PERM_SYNTH_TBMU = false;
  bool battery_RelayOpenRequest = false;
  bool battery_InterlockOpen = false;
  bool MysteryVan = false;
  bool TBCU_48V_WAKEUP = false;
  bool REQ_CLEAR_DTC_TBMU = false;
  bool HV_BATT_DISCONT_WARNING_OPEN = false;
  bool ALERT_CELL_POOR_CONSIST = false;
  bool ALERT_OVERCHARGE = false;
  bool ALERT_BATT = false;
  bool ALERT_LOW_SOC = false;
  bool ALERT_HIGH_SOC = false;
  bool ALERT_SOC_JUMP = false;
  bool ALERT_TEMP_DIFF = false;
  bool ALERT_HIGH_TEMP = false;
  bool ALERT_OVERVOLTAGE = false;
  bool ALERT_CELL_OVERVOLTAGE = false;
  bool ALERT_CELL_UNDERVOLTAGE = false;

  bool pid_battery_energy_valid = false;
  bool UserRequestContactorReset = false;
  bool UserRequestCollisionReset = false;
  bool UserRequestIsolationReset = false;
  bool UserRequestDisableIsolation = false;
  bool UserRequestFactoryMode = false;
  bool UserRequestCustomRoutine = false;
  bool UserRequestWriteDid = false;
  bool UserRequestStandbyHold = false;
  bool IsolationTargetDisable = true;
  bool FactoryModeTargetEnable = true;

  void clear_active_uds_requests() {
    UserRequestContactorReset = false;
    UserRequestCollisionReset = false;
    UserRequestIsolationReset = false;
    UserRequestDisableIsolation = false;
    UserRequestFactoryMode = false;
    UserRequestCustomRoutine = false;
    UserRequestWriteDid = false;
    last_uds_nrc = 0;
  }

  uint8_t DisableIsolationStatemachine = 0;
  uint8_t FactoryModeStatemachine = 0;
  uint8_t CustomRoutineStatemachine = 0;
  uint8_t WriteDidStatemachine = 0;
  uint8_t timeSpentDisableIsolation = 0;
  uint8_t timeSpentFactoryMode = 0;
  uint8_t timeSpentCustomRoutine = 0;
  uint8_t timeSpentWriteDid = 0;
  uint8_t last_dfe1_result_status = NOT_SAMPLED_YET;
  uint8_t last_dfe2_result_status = NOT_SAMPLED_YET;
  uint8_t last_dfe2_target_cell = NOT_SAMPLED_YET;  // 0..107 = cell index, 0xFE = Stop All, 0xFF = None
  uint16_t last_dfe2_duration_s = 0;
  uint8_t pid_cellbalance_status[32] = {0};
  uint8_t pid_cellbalance_status_len = 0;
  bool imd_override_active = false;  // True while 0xDFE1 Start+Stop lock-off is held by 0x7FF TesterPresent
  bool imd_session_lost = false;     // True if DCM session transition/timeout released 0x5000A998 unexpectedly
  uint8_t tester_present_ticks = 0;  // 250ms tick divider (8 ticks = 2.0s < 5.0s DCM S3Server timeout)
#ifdef AUTO_DISABLE_ISOLATION_ECMP
  static constexpr uint8_t AUTO_ISOLATION_MAX_RETRIES = 6;
  static constexpr uint8_t AUTO_ISOLATION_BOOT_HOLD_MAX_TICKS = 40;  // 40 x 250ms = 10.0s max Standby hold on boot (releases immediately on OK)
  bool bms_can_rx_seen = false;
  bool auto_isolation_disabled_done = false;
  bool auto_isolation_aborted_permanent_nrc = false;
  uint8_t auto_isolation_retry_cooldown = 0;
  uint8_t auto_isolation_retry_count = 0;
  uint8_t auto_isolation_boot_hold_ticks = 0;
#endif

  // Any 0x10 xx DiagnosticSessionControl call invokes BMS callback 0x8019DAB2 which clears 0x5000A998=0xAAAAAAAA.
  void on_diag_session_reset_sent() {
    if (imd_override_active) {
      imd_override_active = false;
      imd_session_lost = true;
      tester_present_ticks = 0;
      pid_insulation_monitor_state = NOT_SAMPLED_YET;
#ifdef AUTO_DISABLE_ISOLATION_ECMP
      auto_isolation_disabled_done = false;
      auto_isolation_retry_count = 0;
      auto_isolation_retry_cooldown = 0;
      if (battery_MainConnectorState != 0) {
        // Never slam closed contactors open under load; auto-disable will re-arm once in Standby.
        auto_isolation_boot_hold_ticks = AUTO_ISOLATION_BOOT_HOLD_MAX_TICKS;
      }
#endif
    }
  }

  bool is_auto_isolation_boot_hold_active() const {
#ifdef AUTO_DISABLE_ISOLATION_ECMP
    return !MysteryVan && !auto_isolation_disabled_done && !auto_isolation_aborted_permanent_nrc &&
           (auto_isolation_boot_hold_ticks < AUTO_ISOLATION_BOOT_HOLD_MAX_TICKS);
#else
    return false;
#endif
  }

  bool is_standby_hold_active() const { return UserRequestStandbyHold || is_auto_isolation_boot_hold_active(); }
  uint16_t CustomRoutineId = 0;
  uint8_t CustomRoutineSubfunction = 0x01;
  uint8_t CustomRoutineArgs[4] = {0, 0, 0, 0};
  uint8_t CustomRoutineArgLen = 0;
  bool CustomRoutinePollResult = true;
  uint16_t WriteDidQueue[10] = {0};
  uint8_t WriteDidQueueCount = 0;
  uint8_t WriteDidQueueIndex = 0;
  uint32_t WriteDidValue = 0;

  // Human-readable diagnostic routine execution tracking
  uint16_t last_routine_id = 0;
  uint8_t last_routine_status_byte = 0;
  uint8_t last_uds_nrc = 0;
  uint8_t last_uds_nrc_service = 0;
  const char* last_routine_outcome = "Idle";

  // Human-readable formatting helpers implemented in ECMP-BATTERY.cpp
  static uint16_t raw_cell_soh_to_pptt(uint16_t raw_soh);
  static String format_soh_percent(uint16_t raw_soh);
  static String format_odometer_km(uint32_t raw_val);
  static String format_duration_from_tenths(uint32_t tenths_sec);
  static String format_minutes_human(uint32_t total_minutes);
  static String format_bms_timestamp(const uint8_t ts[6]);
  static String format_uds_nrc(uint8_t nrc);
  static String format_contactor_counter(uint32_t count, uint32_t max_cycles);
  static String format_ascii_or_hex(const uint8_t* buf, uint16_t len);
  static const char* decode_diag_session(uint8_t val);
  static const char* decode_relay_state(uint8_t val);
  static const char* decode_fuse_state(uint8_t val);
  static const char* decode_service_plug_state(uint8_t val);
  static const char* decode_battery_state(uint8_t val);
  static const char* decode_bms_state(uint8_t val);
  static const char* decode_contactor_open_reason(uint8_t val);
  static const char* decode_recharge_status(uint8_t val);
  static const char* decode_factory_mode(uint8_t val);
  static const char* decode_dfe1_status(uint8_t val);
  static const char* decode_imd_hw_state(uint8_t val);
  static const char* decode_dfe2_status(uint8_t val);

  uint8_t data_010_CRC[8] = {0xB4, 0x96, 0x78, 0x5A, 0x3C, 0x1E, 0xF0, 0xD2};
  uint8_t data_3A2_CRC[16] = {0x0C, 0x1B, 0x2A, 0x39, 0x48, 0x57,
                              0x66, 0x75, 0x84, 0x93, 0xA2, 0xB1};                 // NOTE. Changes on BMS state
  uint8_t data_345_content[16] = {0x04, 0xF5, 0xE6, 0xD7, 0xC8, 0xB9, 0xAA, 0x9B,  // NOTE. Changes on BMS state
                                  0x8C, 0x7D, 0x6E, 0x5F, 0x40, 0x31, 0x22, 0x13};
};
#endif