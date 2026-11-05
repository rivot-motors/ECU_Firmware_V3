/**
 ******************************************************************************
 * @file    ecu_telemetry.c
 * @brief   Single Source of Truth for rideOS & TrakMate Telemetry Pipeline
 ******************************************************************************
 */

#include "ecu_telemetry.h"
#include "ecu_can.h"
#include "ecu_config.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

extern CAN_HandleTypeDef hcan2;
extern volatile uint8_t handle_lock_state;
extern volatile uint32_t last_charger_msg_time;

/* Global instance of rideOS telemetry */
volatile RideOS_Telemetry_t rideos_telemetry;

/* Forward declaration for CAN transmit helper */
static void Telemetry_SendCanFrame(uint32_t std_id, const uint8_t *payload, uint8_t dlc);

/**
 * @brief Initializes baseline telemetry values at boot
 */
void ECU_Telemetry_Init(void) {
  memset((void *)&rideos_telemetry, 0, sizeof(RideOS_Telemetry_t));
  rideos_telemetry.battery_voltage = 72.0f;
  rideos_telemetry.ev_power_state = 0; // 0=Parked at boot
  printf("[SYS] rideOS Telemetry Subsystem Initialized\r\n");
}

/**
 * @brief Decodes Daly BMS Data ID 0x95 (Multi-frame individual cell voltages)
 * @param data 8-byte CAN payload
 * @param dlc Data length
 */
void ECU_Telemetry_ProcessDaly0x95(const uint8_t *data, uint8_t dlc) {
  if (dlc < 7 || data[0] == 0xFF) {
    return; // Invalid frame
  }

  uint8_t frame_seq = data[0]; // Frame sequence: 0 to 15
  uint8_t start_cell = frame_seq * 3; // 3 cells per frame

  /* Cell 1 of this frame */
  if (start_cell < 23) {
    rideos_telemetry.cell_voltages[start_cell] = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
  }
  /* Cell 2 of this frame */
  if ((start_cell + 1) < 23) {
    rideos_telemetry.cell_voltages[start_cell + 1] = (uint16_t)(((uint16_t)data[3] << 8) | data[4]);
  }
  /* Cell 3 of this frame */
  if ((start_cell + 2) < 23) {
    rideos_telemetry.cell_voltages[start_cell + 2] = (uint16_t)(((uint16_t)data[5] << 8) | data[6]);
  }

  /* Rate limit debug log to once every 2 seconds */
  static uint32_t last_print_95 = 0;
  if (trakmate_logs_enabled && (HAL_GetTick() - last_print_95 > 2000)) {
    printf("[BMS->ECU] ID:18954001 | Frm:%u | C%u:%umV C%u:%umV C%u:%umV\r\n",
           frame_seq,
           start_cell + 1, (start_cell < 23) ? rideos_telemetry.cell_voltages[start_cell] : 0,
           start_cell + 2, ((start_cell + 1) < 23) ? rideos_telemetry.cell_voltages[start_cell + 1] : 0,
           start_cell + 3, ((start_cell + 2) < 23) ? rideos_telemetry.cell_voltages[start_cell + 2] : 0);
    last_print_95 = HAL_GetTick();
  }
}

/**
 * @brief Periodic calculations (Coulomb counting, trip, range, power states)
 * @param delta_ms Elapsed time in milliseconds (typically 100 ms)
 */
void ECU_Telemetry_Update(uint32_t delta_ms) {
  uint32_t now = HAL_GetTick();
  float dt_hours = (float)delta_ms / 3600000.0f;

  /* 1. Uptime */
  rideos_telemetry.uptime_seconds = now / 1000;

  /* 2. Steering Handle Lock Sync */
  rideos_telemetry.handle_lock_state = handle_lock_state;

  /* 3. EV Power State & Charging Status Detection */
  bool gun_connected = (HAL_GPIO_ReadPin(CP_LINE_DETECT_GPIO_Port, CP_LINE_DETECT_Pin) == GPIO_PIN_RESET);
  bool ignition_on   = (HAL_GPIO_ReadPin(VEHICLE_IGNITION_PORT, VEHICLE_IGNITION) == GPIO_PIN_SET);

  if (gun_connected) {
    rideos_telemetry.charging_status = (last_charger_msg_time > 0 && (now - last_charger_msg_time < 15000)) ? 2 : 1;
    rideos_telemetry.ev_power_state = 2; // Charging
  } else if (ignition_on) {
    rideos_telemetry.charging_status = 0; // Not charging
    rideos_telemetry.ev_power_state = 1; // Driving / RUN
  } else {
    rideos_telemetry.charging_status = 0;
    rideos_telemetry.ev_power_state = 0; // Parked / Standby
  }

  /* 4. Trip Distance Integration (while driving) */
  if (rideos_telemetry.ev_power_state == 1 && rideos_telemetry.speed_kmph > 0.5f) {
    rideos_telemetry.trip_km += rideos_telemetry.speed_kmph * dt_hours;
  }

  /* 5. Energy & Coulomb Counting (Ah In / Ah Out / Regen Wh) */
  if (rideos_telemetry.current_consumption < -0.1f) {
    /* Current flowing INTO battery (Charging or Regen) */
    float in_current = -rideos_telemetry.current_consumption;
    if (rideos_telemetry.ev_power_state == 2) {
      /* AC Wall Charging */
      rideos_telemetry.in_ah_charger += in_current * dt_hours;
    } else if (rideos_telemetry.speed_kmph > 1.0f) {
      /* Regenerative Braking while moving */
      rideos_telemetry.in_ah_regen += in_current * dt_hours;
      rideos_telemetry.energy_recovered_wh += (in_current * rideos_telemetry.battery_voltage) * dt_hours;
    }
  } else if (rideos_telemetry.current_consumption > 0.1f) {
    /* Current consumed by motor (Discharging) */
    rideos_telemetry.out_ah_total += rideos_telemetry.current_consumption * dt_hours;
  }

  rideos_telemetry.in_ah_total = rideos_telemetry.in_ah_charger + rideos_telemetry.in_ah_regen;

  /* 6. Estimated Distance to Empty (Range in km) */
  // Baseline assumption: 120 km full pack range
  rideos_telemetry.range_estimated_km = (rideos_telemetry.soc_percent / 100.0f) * 120.0f;
}

/**
 * @brief Helper to transmit an 11-bit standard CAN frame on CAN2
 */
static void Telemetry_SendCanFrame(uint32_t std_id, const uint8_t *payload, uint8_t dlc) {
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0) {
    /* Abort stalled frames so telematics broadcast never freezes CAN2 */
    HAL_CAN_AbortTxRequest(&hcan2, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    return;
  }

  CAN_TxHeaderTypeDef txHeader;
  txHeader.StdId = std_id;
  txHeader.ExtId = 0;
  txHeader.IDE = CAN_ID_STD;
  txHeader.RTR = CAN_RTR_DATA;
  txHeader.DLC = dlc;
  txHeader.TransmitGlobalTime = DISABLE;

  uint32_t mailbox;
  HAL_CAN_AddTxMessage(&hcan2, &txHeader, (uint8_t *)payload, &mailbox);
}

/**
 * @brief Broadcasts consolidated Method B frames to TrakMate over CAN2
 *        - 0x100 & 0x101 every 100 ms (Fast Core Telemetry)
 *        - 0x102 & 0x103 every 500 ms (Energy & Range)
 *        - 0x104 & Cells every 1000 ms (Health & 23 Cells)
 */
void ECU_Telemetry_BroadcastToTrakmate(void) {
  static uint32_t last_100ms_tx = 0;
#if 0 /* RESERVED: Enable when medium (0x102/0x103) and slow (0x104-0x10A) frames are required */
  static uint32_t last_500ms_tx = 0;
  static uint32_t last_1000ms_tx = 0;
#endif
  uint32_t now = HAL_GetTick();

  /* -------------------------------------------------------------------------
   * 1. ACTIVE FAST TELEMETRY (Every 100 ms) â€” Speed, Voltage, Current, SOC, RPM
   *    CAN IDs: 0x100 & 0x101 (ECU -> TrakMate)
   * ------------------------------------------------------------------------- */
  if (now - last_100ms_tx >= 100) {
    uint8_t frame100[8];
    uint16_t v_scaled = (uint16_t)(rideos_telemetry.battery_voltage * 10.0f);
    uint16_t i_scaled = (uint16_t)((rideos_telemetry.current_consumption + 3000.0f) * 10.0f);

    frame100[0] = (v_scaled >> 8) & 0xFF;
    frame100[1] = v_scaled & 0xFF;
    frame100[2] = (i_scaled >> 8) & 0xFF;
    frame100[3] = i_scaled & 0xFF;
    frame100[4] = (uint8_t)rideos_telemetry.soc_percent;
    frame100[5] = (rideos_telemetry.bms_chg_mos & 0x01) | ((rideos_telemetry.bms_dischg_mos & 0x01) << 1);
    frame100[6] = rideos_telemetry.bms_errors[0];
    frame100[7] = rideos_telemetry.bms_errors[1];
    Telemetry_SendCanFrame(0x100, frame100, 8);

    uint8_t frame101[8];
    uint16_t spd_scaled = (uint16_t)(rideos_telemetry.speed_kmph * 10.0f);
    uint16_t rpm_val = mc_motor_rpm;

    frame101[0] = (spd_scaled >> 8) & 0xFF;
    frame101[1] = spd_scaled & 0xFF;
    frame101[2] = (rpm_val >> 8) & 0xFF;
    frame101[3] = rpm_val & 0xFF;
    frame101[4] = (uint8_t)(rideos_telemetry.motor_temp_c + 40);
    frame101[5] = (uint8_t)(rideos_telemetry.controller_mos_temp_c + 40);
    frame101[6] = rideos_telemetry.gear;
    frame101[7] = rideos_telemetry.controller_errors;
    Telemetry_SendCanFrame(0x101, frame101, 8);

    last_100ms_tx = now;
  }

  /* -------------------------------------------------------------------------
   * 2. MEDIUM TELEMETRY (Every 500 ms) â€” RESERVED (IDs 0x102 & 0x103)
   *    Skipped for now; uncomment when capacity, trip & regen metrics are required
   * ------------------------------------------------------------------------- */
#if 0
  if (now - last_500ms_tx >= 500) {
    uint8_t frame102[8];
    uint16_t rem_cap = (uint16_t)(rideos_telemetry.remaining_capacity_ah * 10.0f);
    uint16_t trip_scaled = (uint16_t)(rideos_telemetry.trip_km * 10.0f);
    uint16_t out_ah = (uint16_t)(rideos_telemetry.out_ah_total * 10.0f);
    uint16_t in_ah = (uint16_t)(rideos_telemetry.in_ah_total * 10.0f);

    frame102[0] = (rem_cap >> 8) & 0xFF;
    frame102[1] = rem_cap & 0xFF;
    frame102[2] = (trip_scaled >> 8) & 0xFF;
    frame102[3] = trip_scaled & 0xFF;
    frame102[4] = (out_ah >> 8) & 0xFF;
    frame102[5] = out_ah & 0xFF;
    frame102[6] = (in_ah >> 8) & 0xFF;
    frame102[7] = in_ah & 0xFF;
    Telemetry_SendCanFrame(0x102, frame102, 8);

    uint8_t frame103[8];
    uint16_t chg_ah = (uint16_t)(rideos_telemetry.in_ah_charger * 10.0f);
    uint16_t reg_ah = (uint16_t)(rideos_telemetry.in_ah_regen * 10.0f);
    uint16_t reco_wh = (uint16_t)rideos_telemetry.energy_recovered_wh;
    uint16_t last_trip = (uint16_t)(rideos_telemetry.last_trip_km * 10.0f);

    frame103[0] = (chg_ah >> 8) & 0xFF;
    frame103[1] = chg_ah & 0xFF;
    frame103[2] = (reg_ah >> 8) & 0xFF;
    frame103[3] = reg_ah & 0xFF;
    frame103[4] = (reco_wh >> 8) & 0xFF;
    frame103[5] = reco_wh & 0xFF;
    frame103[6] = (last_trip >> 8) & 0xFF;
    frame103[7] = last_trip & 0xFF;
    Telemetry_SendCanFrame(0x103, frame103, 8);

    last_500ms_tx = now;
  }
#endif

  /* -------------------------------------------------------------------------
   * 3. SLOW TELEMETRY (Every 1000 ms) â€” RESERVED (IDs 0x104 to 0x10A)
   *    Skipped for now; uncomment when DTE range, uptime, states & 23 cells required
   * ------------------------------------------------------------------------- */
#if 0
  if (now - last_1000ms_tx >= 1000) {
    uint8_t frame104[8];
    uint16_t range_scaled = (uint16_t)(rideos_telemetry.range_estimated_km * 10.0f);
    uint16_t uptime_mins = (uint16_t)(rideos_telemetry.uptime_seconds / 60);

    frame104[0] = (range_scaled >> 8) & 0xFF;
    frame104[1] = range_scaled & 0xFF;
    frame104[2] = (uptime_mins >> 8) & 0xFF;
    frame104[3] = uptime_mins & 0xFF;
    frame104[4] = rideos_telemetry.ev_power_state;
    frame104[5] = rideos_telemetry.charging_status;
    frame104[6] = rideos_telemetry.handle_lock_state;
    frame104[7] = (uint8_t)(rideos_telemetry.bms_mos_temp_c + 40);
    Telemetry_SendCanFrame(0x104, frame104, 8);

    /* Broadcast the 23 Individual Cell Voltages across 6 frames (0x105 - 0x10A) */
    for (uint8_t f = 0; f < 6; f++) {
      uint8_t cell_frame[8] = {0};
      uint8_t base_c = f * 4;

      for (uint8_t c = 0; c < 4; c++) {
        uint8_t idx = base_c + c;
        if (idx < 23) {
          uint16_t mv = rideos_telemetry.cell_voltages[idx];
          cell_frame[c * 2] = (mv >> 8) & 0xFF;
          cell_frame[c * 2 + 1] = mv & 0xFF;
        }
      }
      Telemetry_SendCanFrame(0x105 + f, cell_frame, 8);
    }

    last_1000ms_tx = now;
  }
#endif
}
