/**
 ******************************************************************************
 * @file    ecu_telemetry.h
 * @brief   Single Source of Truth for rideOS & TrakMate Telemetry
 ******************************************************************************
 */

#ifndef ECU_TELEMETRY_H
#define ECU_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  /* =========================================================================
   */
  /* ACTIVE TELEMETRY (Group 1: Live Decoded & Computed) */
  /* =========================================================================
   */
  float speed_kmph;              // Speed in km/h (derived from Motor RPM)
  float trip_km;                 // Current ride trip distance in km
  float last_trip_km;            // Distance of last completed trip in km
  int16_t motor_temp_c;          // Motor temperature in °C
  int16_t controller_mos_temp_c; // Controller inverter MOSFET temp in °C
  int16_t bms_mos_temp_c;        // BMS highest temperature in °C
  float battery_voltage;         // Main pack voltage (V)
  float current_consumption; // Live pack current (A, + = discharge, - = charge)
  float remaining_capacity_ah; // Remaining pack capacity (Ah)
  float soc_percent;           // State of Charge (0.0% - 100.0%)
  float range_estimated_km;    // Estimated distance to empty (DTE in km)
  float in_ah_total;           // Total Ah into battery (Charger + Regen)
  float in_ah_charger;         // Cumulative Ah from AC wall charging
  float in_ah_regen;  // Cumulative Ah recovered from regenerative braking
  float out_ah_total; // Cumulative Ah discharged while driving
  float energy_recovered_wh; // Watt-hours recovered by regen (RecoEngine)
  uint32_t uptime_seconds;   // Seconds since ECU boot
  uint8_t gear;              // 0=Neutral, 1=Drive, 2=Reverse
  uint8_t ev_power_state;    // 0=Parked, 1=Drive, 2=Charging, 3=Fault
  uint8_t charging_status;   // 0=Disconnected, 1=Connected, 2=Active Charging
  uint8_t handle_lock_state; // 0=Locked, 1=Unlocked
  uint16_t cell_vmax_mv;     // Highest cell voltage (mV)
  uint8_t cell_vmax_num;     // Cell number with highest voltage (1-23)
  uint16_t cell_vmin_mv;     // Lowest cell voltage (mV)
  uint8_t cell_vmin_num;     // Cell number with lowest voltage (1-23)
  uint8_t bms_chg_mos;       // BMS Charge FET (1=ON, 0=OFF)
  uint8_t bms_dischg_mos;    // BMS Discharge FET (1=ON, 0=OFF)
  uint8_t controller_errors; // Motor controller fault bitfield
  uint8_t bms_errors[8];     // Daly BMS 8-byte diagnostic alarm mask

  /* =========================================================================
   */
  /* MULTI-FRAME BMS EXPANSION (Group 2: Daly Data ID 0x95)                   */
  /* =========================================================================
   */
  uint16_t cell_voltages[23]; // Individual voltages for all 23 cells in mV

  /* --- Added for TrakMate TMD024 Telemetry v2.0 --- */
  int16_t bms_temp_min_c;      // Minimum cell temperature in °C (Daly 0x92)
  uint8_t mc_throttle_percent; // Throttle position (0% - 100%)
  uint8_t battery_soh_percent; // Battery State of Health (0% - 100%)
  uint8_t cell_data_valid;     // Cell data validity (1=Valid live BMS, 0=Stale)
  uint8_t brake_active;  // Unified brake switch (1=Pulled, 0=Released, PA0)
  float charger_voltage; // Charger output voltage (V, OBC or DCFC)
  float charger_current; // Charger output current (A, OBC or DCFC)

  /* =========================================================================
   */
  /* RESERVED & FUTURE FIELDS (Group 4: Documented for Cloud / Future Sensors)
   */
  /* =========================================================================
   */
  // float   tire_pressure_front_psi;  // RESERVED: TPMS sensor hardware not
  // installed float   tire_pressure_rear_psi;   // RESERVED: TPMS sensor
  // hardware not installed uint8_t current_rider_id;         // FUTURE: Rider
  // profile selected on Android screen float   apu_soc_percent;          //
  // FUTURE: Auxiliary 12V battery fuel gauge float   vcu_temp_c; // FUTURE:
  // Android screen board temperature float   daily_km;                 //
  // FUTURE / CLOUD: Calendar-day distance calculated by backend char vin[18];
  // // FUTURE: Stored in Flash OTP or Cloud IMEI mapping
} RideOS_Telemetry_t;

/* Global telemetry instance */
extern volatile RideOS_Telemetry_t rideos_telemetry;

/* Public Telemetry API */
void ECU_Telemetry_Init(void);
void ECU_Telemetry_Update(uint32_t delta_ms);
void ECU_Telemetry_ProcessDaly0x95(const uint8_t *data, uint8_t dlc);
void ECU_Telemetry_BroadcastToTrakmate(void);

#ifdef __cplusplus
}
#endif

#endif /* ECU_TELEMETRY_H */
