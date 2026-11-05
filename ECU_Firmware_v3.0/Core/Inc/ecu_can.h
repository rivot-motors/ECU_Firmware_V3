/**
 ******************************************************************************
 * @file    ecu_can.h
 * @brief   Header for CAN Subsystem
 ******************************************************************************
 */
#ifndef ECU_CAN_H
#define ECU_CAN_H

#include "ecu_types.h"
#include <stdbool.h>

extern volatile uint16_t mc_motor_rpm;
extern volatile float mc_vehicle_speed;
extern volatile float mc_line_voltage;
extern volatile float mc_line_current;
extern volatile uint8_t mc_gear;
extern volatile bool mc_side_stand_open;
extern volatile bool mc_boost_active;
extern volatile bool mc_cruise_active;
extern volatile int16_t mc_motor_temp;
extern volatile int16_t mc_mosfet_temp;
extern volatile uint32_t last_mc_msg_time;

extern volatile float daly_pack_voltage;
extern volatile float daly_pack_current;
extern volatile float daly_soc;
extern volatile uint16_t daly_cell_vmax_mv;
extern volatile uint8_t daly_cell_vmax_num;
extern volatile uint16_t daly_cell_vmin_mv;
extern volatile uint8_t daly_cell_vmin_num;
extern volatile int8_t daly_temp_max_c;
extern volatile int8_t daly_temp_min_c;
extern volatile uint8_t daly_chg_mos_state;
extern volatile uint8_t daly_dischg_mos_state;
extern volatile uint32_t daly_remain_capacity_mah;
extern volatile uint32_t last_daly_msg_time;
extern volatile uint32_t last_charger_msg_time;
extern volatile uint8_t gun_physically_connected; /* 1 when gun is physically plugged in */

/* Interactive Serial Monitor CLI debug flags */
extern volatile bool trakmate_logs_enabled;
extern volatile uint8_t cli_rx_char;

void forward_can_to_vcu(CanRxMsg_t *msg);
void CanToUartBridgeTask(void *argument);
void CanHealthMonitorTask(void *argument);

#endif /* ECU_CAN_H */
