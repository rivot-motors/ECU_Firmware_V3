#ifndef ECU_CONFIG_H
#define ECU_CONFIG_H

#include "stm32f4xx_hal.h"

// =============================================================================
// 1. COMMUNICATION BUSES (UART & CAN)
// =============================================================================

// VCU UART (USART3 - Communication with Android VCU)
#define VCU_TX_PIN GPIO_PIN_10
#define VCU_TX_PORT GPIOB // PB10
#define VCU_RX_PIN GPIO_PIN_5
#define VCU_RX_PORT GPIOC // PC5
#define VCU_UART_AF GPIO_AF7_USART3

// Backward-compatibility aliases for VCU UART
#define VCU_TX_Pin VCU_TX_PIN
#define VCU_TX_GPIO_Port VCU_TX_PORT
#define VCU_RX_Pin VCU_RX_PIN
#define VCU_RX_GPIO_Port VCU_RX_PORT

// Debug UART (USART2 - ST-Link Virtual COM Port / Debug printf)
#define DEBUG_UART_TX_PIN GPIO_PIN_2
#define DEBUG_UART_TX_PORT GPIOA // PA2
#define DEBUG_UART_RX_PIN GPIO_PIN_3
#define DEBUG_UART_RX_PORT GPIOA // PA3
#define DEBUG_UART_AF GPIO_AF7_USART2

// CAN Bus (CAN2 - Vehicle CAN Network)
#define CAN2_RX_PIN GPIO_PIN_12
#define CAN2_RX_PORT GPIOB // PB12
#define CAN2_TX_PIN GPIO_PIN_13
#define CAN2_TX_PORT GPIOB // PB13
#define CAN2_AF GPIO_AF9_CAN2

// Backward-compatibility aliases for CAN2
#define CAN2_RX_Pin CAN2_RX_PIN
#define CAN2_TX_Pin CAN2_TX_PIN
#define CAN2_GPIO_Port CAN2_RX_PORT

// =============================================================================
// 2. POWER & SWITCHING (MOSFET CONTROL)
// =============================================================================

// 12V Switched Rail / Vehicle Ignition (KL15) MOSFET
#define SWITCHING_12V_PIN GPIO_PIN_15
#define SWITCHING_12V_PORT GPIOB // PB15
#define SWITCHING_12V SWITCHING_12V_PIN

// Aliases for Telematics T-Box & Vehicle Ignition Sense
#define VEHICLE_IGNITION_PIN SWITCHING_12V_PIN
#define VEHICLE_IGNITION_PORT SWITCHING_12V_PORT
#define VEHICLE_IGNITION SWITCHING_12V_PIN

// 12V VCU Power / Signal MOSFET
#define VCU_SIG_OP_PIN GPIO_PIN_14
#define VCU_SIG_OP_PORT GPIOB // PB14
#define VCU_SIG_OP VCU_SIG_OP_PIN

// =============================================================================
// 3. ACTUATORS & LOCKS
// =============================================================================

// Handlebar Steering Lock (Single-wire DWT Pulse Protocol)
#define HNDLLOCK_SIG_OP_PIN GPIO_PIN_2
#define HNDLLOCK_SIG_OP_PORT GPIOC // PC2

// Seat Latch Solenoid (Pulse Actuation)
#define SEATLOCK_SIG_OP_PIN GPIO_PIN_9
#define SEATLOCK_SIG_OP_PORT GPIOC // PC9

// =============================================================================
// 4. LIGHTING OUTPUTS & TRAKMATE SENSE TAPS
// =============================================================================

// Left Turn Indicator Lamp (PC10) -> Connect to TrakMate BLUE Wire (CN1 Pin 5)
#define LH_INDICATOR_SIG_OP_PIN GPIO_PIN_10
#define LH_INDICATOR_SIG_OP_PORT GPIOC // PC10
#define LH_INDICATOR_SIG_OP LH_INDICATOR_SIG_OP_PIN
#define TRAKMATE_LEFT_TURN_PIN LH_INDICATOR_SIG_OP_PIN
#define TRAKMATE_LEFT_TURN_PORT LH_INDICATOR_SIG_OP_PORT

// Right Turn Indicator Lamp (PC12) -> Connect to TrakMate GREY Wire (CN1 Pin 4)
#define RH_INDICATOR_SIG_OP_PIN GPIO_PIN_12
#define RH_INDICATOR_SIG_OP_PORT GPIOC // PC12
#define RH_INDICATOR_SIG_OP RH_INDICATOR_SIG_OP_PIN
#define TRAKMATE_RIGHT_TURN_PIN RH_INDICATOR_SIG_OP_PIN
#define TRAKMATE_RIGHT_TURN_PORT RH_INDICATOR_SIG_OP_PORT

// Tail Lamp / Brake Light Output (PA6) -> Connect to TrakMate PURPLE Wire (CN1
// Pin 1)
#define TAIL_LAMP_SIG_OP_PIN GPIO_PIN_6
#define TAIL_LAMP_SIG_OP_PORT GPIOA // PA6
#define TAIL_LAMP_SIG_OP TAIL_LAMP_SIG_OP_PIN
#define BRAKE_LIGHT_OP_PIN TAIL_LAMP_SIG_OP_PIN
#define BRAKE_LIGHT_OP_PORT TAIL_LAMP_SIG_OP_PORT
#define TRAKMATE_BRAKE_SENSE_PIN TAIL_LAMP_SIG_OP_PIN
#define TRAKMATE_BRAKE_SENSE_PORT TAIL_LAMP_SIG_OP_PORT

// =============================================================================
// 5. VEHICLE INPUTS & SWITCHES
// =============================================================================

// Push-to-Off Digital Brake Switch (PA0, internal pull-up from lever)
#define BRAKE_INP_PIN GPIO_PIN_0
#define BRAKE_INP_PORT GPIOA // PA0
#define BRAKE_INP BRAKE_INP_PIN
#define BRAKE_SWITCH_INP_PIN BRAKE_INP_PIN
#define BRAKE_SWITCH_INP_PORT BRAKE_INP_PORT

// Left Turn Handlebar Switch Input (PC0)
#define LEFT_INDICATOR_INP_PIN GPIO_PIN_0
#define LEFT_INDICATOR_INP_PORT GPIOC // PC0
#define LEFT_INDICATOR_INP LEFT_INDICATOR_INP_PIN

// Right Turn Handlebar Switch Input (PB1)
#define RIGHT_INDICATOR_INP_PIN GPIO_PIN_1
#define RIGHT_INDICATOR_INP_PORT GPIOB // PB1
#define RIGHT_INDICATOR_INP RIGHT_INDICATOR_INP_PIN

// Off / Cancel Indicator Switch (PB2)
#define OFF_INDICATOR_INP_PIN GPIO_PIN_2
#define OFF_INDICATOR_INP_PORT GPIOB // PB2
#define OFF_INDICATOR_INP OFF_INDICATOR_INP_PIN

// Hazard Light Switch (PC6)
#define HAZARD_INP_PIN GPIO_PIN_6
#define HAZARD_INP_PORT GPIOC // PC6
#define HAZARDAS HAZARD_INP_PIN

// Seat Latch Push Button (PC1)
#define BUTTON_LOCK_PIN GPIO_PIN_1
#define BUTTON_LOCK_PORT GPIOC // PC1

// Headlight / High Beam Sense (PC8) -> Connect to TrakMate WHITE Wire (CN1 Pin
// 2)
#define HIGH_BEAM_PIN GPIO_PIN_8
#define HIGH_BEAM_PORT GPIOC // PC8
#define TRAKMATE_LIGHTING_PIN HIGH_BEAM_PIN
#define TRAKMATE_LIGHTING_PORT HIGH_BEAM_PORT

// =============================================================================
// 6. REGENERATIVE BRAKING ANALOG OUTPUT (DAC)
// =============================================================================

// Regenerative Braking Signal to Motor Controller (PA4 -> LM358 Buffer)
#define BRAKE_REGEN_DAC_PIN GPIO_PIN_4
#define BRAKE_REGEN_DAC_PORT GPIOA // PA4
#define BRAKE_REGEN_DAC_CH DAC_CHANNEL_1

// 12-bit DAC Counts for 3.3V VREF: (Target_Voltage / 3.3V) * 4095
// Brake Released: 0.8V -> (0.8 / 3.3) * 4095 = 993 counts
// Brake Pulled:   2.5V -> (2.5 / 3.3) * 4095 = 3102 counts
#define BRAKE_REGEN_DAC_VAL_RELEASED 993U
#define BRAKE_REGEN_DAC_VAL_PULLED 3102U

#endif // ECU_CONFIG_H
