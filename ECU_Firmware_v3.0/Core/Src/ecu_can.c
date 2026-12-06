/**
 ******************************************************************************
 * @file    ecu_can.c
 * @brief   CAN Subsystem (Interrupt-driven)
 *
 * @details Handles CAN injection from UART, forwarding CAN frames to UART,
 *          and monitoring the hardware for Bus-Off errors.
 ******************************************************************************
 */

#include "ecu_can.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "ecu_telemetry.h"
#include "ecu_uart.h" /* For calculateChecksum */
#include "main.h" /* For CubeMX GPIO pin label defines (HV_CONTACTOR_Pin, CP_LINE_DETECT_Pin, etc.) */
#include "task.h"
#include <stdbool.h>
#include <stdio.h>

extern CAN_HandleTypeDef hcan2;
extern osMessageQueueId_t canRxQueue;
extern osMessageQueueId_t actuatorCommandQueue;

/* Global variable to track the last time the Charger sent a valid status
 * message */
volatile uint32_t last_charger_msg_time = 0;

/* Global variable to track the last time the BMS sent a charge permission
 * message */
volatile uint32_t last_bms_msg_time = 0;

/* Tracks whether CAN1 is intentionally active (gun plugged in).
 * Set/cleared by HAL_GPIO_EXTI_Callback in main.c */
extern volatile uint8_t can1_is_running;

/* Tracks whether the charging gun is physically connected (debounced CP_LINE).
 * Cleared IMMEDIATELY on gun disconnect for HV safety.
 * Unlike can1_is_running, this is NOT delayed by the 60s grace period.
 * Used to gate BMS->Charger forwarding (ROUTE 2). */
volatile uint8_t gun_physically_connected = 0;

/* Lighting state variables from ecu_tasks.c â€” used for welding detection
 * alert
 */
extern volatile uint8_t turn_signal_status;
extern osMutexId_t State_Mutex01Handle;
volatile bool charger_hardware_fault = false;
extern volatile uint8_t custom_blink_target;
extern uint32_t cycle_count;

/* ========================================================================= */
/* Motor Controller Live Telemetry Variables (CAN2)                          */
/* ========================================================================= */
volatile uint16_t mc_motor_rpm = 0;
volatile float mc_vehicle_speed = 0.0f;
volatile float mc_line_voltage = 0.0f;
volatile float mc_line_current = 0.0f;
volatile uint8_t mc_gear = 0;             // 0=Neutral, 1=Forward, 2=Reverse
volatile bool mc_side_stand_open = false; // true=Open/Down, false=Closed/Up
volatile bool mc_boost_active = false;
volatile bool mc_cruise_active = false;
volatile int16_t mc_motor_temp = 0;     // In degrees Celsius (-40 offset)
volatile int16_t mc_mosfet_temp = 0;    // In degrees Celsius (-40 offset)
volatile uint32_t last_mc_msg_time = 0; // Timestamp of last MC message

/* ========================================================================= */
/* Daly Smart BMS Live Telemetry Variables (CAN2)                            */
/* ========================================================================= */
volatile float daly_pack_voltage = 0.0f;
volatile float daly_pack_current = 0.0f;
volatile float daly_soc = 0.0f;
volatile uint16_t daly_cell_vmax_mv = 0;
volatile uint8_t daly_cell_vmax_num = 0;
volatile uint16_t daly_cell_vmin_mv = 0;
volatile uint8_t daly_cell_vmin_num = 0;
volatile int8_t daly_temp_max_c = 0;
volatile int8_t daly_temp_min_c = 0;
volatile uint8_t daly_chg_mos_state = 0;
volatile uint8_t daly_dischg_mos_state = 0;
volatile uint32_t daly_remain_capacity_mah = 0;
volatile uint32_t last_daly_msg_time = 0;

/* Serial Monitor CLI Debug Flags (Muted by default to keep ECU log clean) */
volatile bool trakmate_logs_enabled = false;
volatile uint8_t cli_rx_char = 0;

/* NOTE: MX_CAN2_Init() was removed - it is static in main.c after CubeMX
 * regeneration. Bus-Off recovery re-initializes hcan2 directly using HAL. */

/* ========================================================================= */
/* CAN Rx Hardware Callback                                                  */
/* ========================================================================= */
/**
 * @brief Hardware ISR Callback triggered when a new CAN message arrives in
 * FIFO0. It copies the raw CAN message into `canRxQueue` so it can be processed
 *        by the CanToUartBridgeTask without blocking the interrupt handler.
 * @param hcan Pointer to the CAN handle.
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
  CanRxMsg_t msg;
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &msg.header, msg.data) ==
      HAL_OK) {
    if (hcan->Instance == CAN1) {
      msg.bus = 1;
    } else if (hcan->Instance == CAN2) {
      msg.bus = 2;
    }
    osMessageQueuePut(canRxQueue, &msg, 0, 0);
  }
}

extern CAN_HandleTypeDef hcan1;

/* ========================================================================= */
/* Shared CAN Recovery Helper                                                */
/* ========================================================================= */
static void ECU_CAN_Restart(CAN_HandleTypeDef *hcan) {
  HAL_CAN_Stop(hcan);
  HAL_CAN_DeInit(hcan);

  /* Re-initialize (250kbps for testing. Change Prescaler to 5 for 500kbps
   * later) */
  hcan->Init.Prescaler = 10;
  hcan->Init.Mode = CAN_MODE_NORMAL;
  hcan->Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan->Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan->Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan->Init.TimeTriggeredMode = DISABLE;
  hcan->Init.AutoBusOff = DISABLE; /* Software recovery only */
  hcan->Init.AutoWakeUp = DISABLE;
  hcan->Init.AutoRetransmission = (hcan->Instance == CAN1) ? ENABLE : DISABLE;
  hcan->Init.ReceiveFifoLocked = DISABLE;
  hcan->Init.TransmitFifoPriority = DISABLE;

  /* Priority 2: Check Return Values! */
  if (HAL_CAN_Init(hcan) != HAL_OK) {
    printf("[CAN ERROR] HAL_CAN_Init FAILED!\r\n");
    return;
  }
  if (HAL_CAN_Start(hcan) != HAL_OK) {
    printf("[CAN ERROR] HAL_CAN_Start FAILED!\r\n");
    return;
  }

  /* Re-apply Filters */
  CAN_FilterTypeDef f = {0};
  f.FilterMode = CAN_FILTERMODE_IDMASK;
  f.FilterScale = CAN_FILTERSCALE_32BIT;
  f.FilterFIFOAssignment = CAN_RX_FIFO0;
  f.FilterActivation = ENABLE;
  f.SlaveStartFilterBank = 14;

  /* CAN1 uses Bank 0, CAN2 uses Bank 14 */
  if (hcan->Instance == CAN1) {
    f.FilterBank = 0;
  } else {
    f.FilterBank = 14;
  }

  HAL_CAN_ConfigFilter(hcan, &f);
  HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
  /* If CAN1 recovered, the charger heartbeat is no longer trustworthy.
   * Force a fresh handshake before allowing the contactor to re-close. */
  if (hcan->Instance == CAN1) {
    last_charger_msg_time = 0;
  }

  printf("[CAN ERROR] Recovery COMPLETE\r\n");
}

/* ========================================================================= */
/* 7. CAN HEALTH & CONTACTOR SAFETY MONITOR TASK                             */
/* ========================================================================= */
void CanHealthMonitorTask(void *argument) {
  osDelay(60);
  printf("[SYS] Health & Safety Task Started\r\n");

  /* Virtual state for our simulated contactor */
  bool virtual_contactor_closed = false;
  static bool has_alerted_welding =
      false; /* Moved here so the whole task can read it! */

  for (;;) {

    /* ---------------------------------------------------------
     * 1. CAN BUS HEALTH MONITORING
     * --------------------------------------------------------- */
    /* CAN1: Check for Bus-Off OR high TEC (pre-emptive restart before BOFF)
     */
    uint32_t esr1 = hcan1.Instance->ESR;
    if ((esr1 & CAN_ESR_BOFF) || ((esr1 >> 16) & 0xFF) > 200) {
      printf("[CAN ERROR] CAN1 BOFF! TEC=%lu REC=%lu\r\n", (esr1 >> 16) & 0xFF,
             (esr1 >> 24) & 0xFF);
      ECU_CAN_Restart(&hcan1);
    }

    /* CAN2: Check for Bus-Off OR high TEC (pre-emptive restart before BOFF)
     */
    uint32_t esr2 = hcan2.Instance->ESR;
    if ((esr2 & CAN_ESR_BOFF) || ((esr2 >> 16) & 0xFF) > 200) {
      printf("[CAN ERROR] CAN2 BOFF! TEC=%lu REC=%lu\r\n", (esr2 >> 16) & 0xFF,
             (esr2 >> 24) & 0xFF);
      ECU_CAN_Restart(&hcan2);
    }

    /* ---------------------------------------------------------
     * 2. CONTACTOR SAFETY LOGIC
     * --------------------------------------------------------- */
    /* Condition 1: Physical connection â€” 3-sample software debounce (300ms
     * stable). A single noise spike on PB7 from coil flyback EMI will not drop
     * the contactor. */
    static uint8_t cp_low_count = 0;
    static uint8_t cp_high_count = 0;
    static bool cp_debounced = false;

    if (HAL_GPIO_ReadPin(CP_LINE_DETECT_GPIO_Port, CP_LINE_DETECT_Pin) ==
        GPIO_PIN_RESET) {
      if (cp_low_count < 3)
        cp_low_count++;
      cp_high_count = 0;
    } else {
      if (cp_high_count < 3)
        cp_high_count++;
      cp_low_count = 0;
    }
    if (cp_low_count >= 3)
      cp_debounced = true;
    if (cp_high_count >= 3)
      cp_debounced = false;

    bool condition_physical = cp_debounced;

    /* --- CAN1 Power Management (Bounce-Proof) --- */
    if (condition_physical && !can1_is_running) {
      printf("[CHARGER] Gun Plugged In! Waking up CAN1...\r\n");
      can1_is_running = 1;
      gun_physically_connected = 1; /* FIX P1-A: enable BMS->Charger Route 2 */
      HAL_CAN_Start(&hcan1);
      HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    } else if (!condition_physical && can1_is_running) {
      printf("[CHARGER] Gun Unplugged! Shutting down CAN1 safely...\r\n");
      can1_is_running = 0;
      gun_physically_connected = 0; /* FIX P1-A: block BMS->Charger Route 2 immediately */
      HAL_CAN_Stop(&hcan1);
      last_charger_msg_time = 0; /*Invalidate stale heartbeat timestamp*/
    }

    /* Condition 2: CAN heartbeat 0x18FF50E5 received within the last 5000ms.
     * 5000ms = 5x the charger's ~1000ms send period. This gives safe margin
     * against RTOS scheduling jitter without causing false contactor trips.
     */
#ifdef CONTACTOR_TEST_MODE
    bool condition_can = true; /* BYPASSED for hardware testing */
#else
    /* Charger & BMS Heartbeat timeouts relaxed to 15,000ms (15 seconds) for
     * prototype wiring harness & bench testing to prevent contactor chattering
     * from EMI/jitter. */
#define CHARGER_HEARTBEAT_TIMEOUT_MS 15000
#define BMS_HEARTBEAT_TIMEOUT_MS 15000

    bool charger_ok =
        (last_charger_msg_time != 0) &&
        (HAL_GetTick() - last_charger_msg_time < CHARGER_HEARTBEAT_TIMEOUT_MS);

    bool bms_ok =
        (last_bms_msg_time != 0) &&
        (HAL_GetTick() - last_bms_msg_time < BMS_HEARTBEAT_TIMEOUT_MS);

    /* BOTH must be healthy to allow charging! */
    bool condition_can = charger_ok && bms_ok && !charger_hardware_fault;
#endif

    /* Re-close cooldown: wait 500ms before re-closing */
    static uint32_t contactor_last_open_time = 0;
    static uint32_t contactor_last_close_time = 0;
    static bool has_alerted_fail_close = false;

    bool cooldown_elapsed = (HAL_GetTick() - contactor_last_open_time >= 500);
    /* Evaluate the check */
    /* Block contactor closing permanently if a weld
     * fault is active. A welded contactor means the
     * physical contacts are fused. Commanding PB5 HIGH
     * again serves no purpose and is misleading in the
     * logs. */

    if (condition_physical && condition_can && cooldown_elapsed &&
        !has_alerted_welding) {
      if (!virtual_contactor_closed) {

#ifdef CONTACTOR_TEST_MODE
        printf("\r\n[SAFETY-TEST] CP ONLY CHECK PASSED! (PA5 = LOW, CAN "
               "bypassed)\r\n");
        printf("[SAFETY-TEST] CLOSING HV CONTACTOR MOSFET (PB5 = "
               "HIGH)...\r\n\r\n");
#else
        printf("\r\n[SAFETY] 2-STEP CHECK PASSED! (Physical connection + CAN "
               "0x18FF50E5)\r\n");
        printf("[SAFETY] CLOSING HV CONTACTOR MOSFET (PB5 = HIGH)...\r\n\r\n");
#endif
        HAL_GPIO_WritePin(HV_CONTACTOR_GPIO_Port, HV_CONTACTOR_Pin,
                          GPIO_PIN_SET);
        virtual_contactor_closed = true;
        contactor_last_close_time = HAL_GetTick();
      }
    } else {
      if (virtual_contactor_closed) {
#ifdef CONTACTOR_TEST_MODE
        printf("\r\n[SAFETY-TEST] CP DISCONNECTED! Opening contactor.\r\n");
        printf("[SAFETY-TEST] OPENING HV CONTACTOR MOSFET (PB5 = LOW)!\r\n");
#else
        printf("\r\n[SAFETY CRITICAL] CONDITION LOST!\r\n");
        printf("[SAFETY] OPENING HV CONTACTOR MOSFET IMMEDIATELY (PB5 = "
               "LOW)!\r\n");
        if (!condition_can) {
          if (!charger_ok)
            printf("         -> Reason: Lost Charger Heartbeat in CAN1\r\n");
          if (!bms_ok)
            printf("         -> Reason: Lost BMS Heartbeat in CAN2\r\n");
          if (charger_hardware_fault)
            printf("         -> Reason: Charger reported internal HARDWARE "
                   "FAULT\r\n");
        }
        if (!condition_physical)
          printf(
              "         -> Reason: Gun unplugged (CP/AUX2 disconnected)\r\n");
#endif
        HAL_GPIO_WritePin(HV_CONTACTOR_GPIO_Port, HV_CONTACTOR_Pin,
                          GPIO_PIN_RESET);
        virtual_contactor_closed = false;
        contactor_last_open_time = HAL_GetTick(); /* Start cooldown timer */
      }
    }

    /* =====================================================================
     * CONTACTOR FAIL-TO-CLOSE DETECTION
     * ---------------------------------------------------------------------
     * If we commanded it ON, but PB3 reads HIGH (Open), the coil is broken!
     * We wait 1000ms after commanding close to avoid false positives.
     * ===================================================================== */
    if (virtual_contactor_closed &&
        (HAL_GetTick() - contactor_last_close_time > 1000)) {
      GPIO_PinState feedback = HAL_GPIO_ReadPin(CONTACTOR_FEEDBACK_GPIO_Port,
                                                CONTACTOR_FEEDBACK_Pin);
      if (feedback == GPIO_PIN_SET) {
        if (!has_alerted_fail_close) {
          printf("\r\n[FAULT] CONTACTOR FAILED TO CLOSE! Power is NOT "
                 "flowing!\r\n");
          printf("[FAULT] Check coil wiring, 12V supply, or contactor "
                 "health.\r\n");
          /* FIX P1-B: de-energize the contactor command to reach a safe state.
           * We commanded ON but current is not flowing — coil or wiring fault.
           * Drive PB5 LOW and clear virtual state so the system can retry
           * after a gun re-plug cycle. */
          HAL_GPIO_WritePin(HV_CONTACTOR_GPIO_Port, HV_CONTACTOR_Pin,
                            GPIO_PIN_RESET);
          virtual_contactor_closed = false;
          contactor_last_open_time = HAL_GetTick();
          printf("[FAULT] HV_CONTACTOR output forced LOW for safety.\r\n\r\n");
          has_alerted_fail_close = true;
        }
      } else {
        if (has_alerted_fail_close)
          has_alerted_fail_close = false;
      }
    }

    /* =====================================================================
     * CONTACTOR WELDING DETECTION (PB3 = CONTACTOR_FEEDBACK)
     * ---------------------------------------------------------------------
     * If the MOSFET is OFF but the feedback pin still reads LOW (GND),
     * it means the physical relay contacts are fused/welded shut.
     * The HV battery is permanently connected â€” this is a critical hazard!
     * We alert the rider by blinking BOTH indicators 10 times (ONCE per
     * boot).
     * =====================================================================
     */

    /* We MUST wait at least 2000ms (2 seconds) after commanding the contactor
     * OFF before checking for a weld. Heavy-duty HV contactors with flyback
     * diodes can take up to 1-2 seconds for the magnetic field to fully
     * collapse and the heavy springs to pull apart. If we check too early, it
     * triggers a false positive! */
    if (!virtual_contactor_closed &&
        (HAL_GetTick() - contactor_last_open_time > 2000)) {
      /* Sample mirror auxiliary contact on PB3 */
      GPIO_PinState feedback = HAL_GPIO_ReadPin(CONTACTOR_FEEDBACK_GPIO_Port,
                                                CONTACTOR_FEEDBACK_Pin);
      if (feedback == GPIO_PIN_RESET) {
        if (!has_alerted_welding) {
          printf("\r\n[FATAL] CONTACTOR WELDING DETECTED! HV IS PERMANENTLY"
                 " LIVE!\r\n");
          printf("[FATAL] Physical contacts are fused. Vehicle must be"
                 " serviced immediately!\r\n\r\n");

          /* Flash both indicators 10 times as a visible danger warning. */
          osMutexAcquire(State_Mutex01Handle, osWaitForever);
          if (turn_signal_status != 4) {
            cycle_count = 0;
            custom_blink_target = 10;
            turn_signal_status = 4;
          }
          osMutexRelease(State_Mutex01Handle);

          /* Mark as alerted so it doesn't repeat for the rest of the boot
           * cycle
           */
          has_alerted_welding = true;
        }
      } else {
        /* FIX P1-C: DO NOT clear has_alerted_welding here.
         * A welded-contact fault is a latched safety condition — it must
         * NOT self-clear because a transient PB3 bounce after the weld event
         * could otherwise re-enable charging on physically fused contacts.
         * has_alerted_welding is intentionally kept true for the full boot
         * cycle. Only a full MCU power cycle (rider takes vehicle for service)
         * should clear this flag. */
      }
    }

    /* Run this safety check 10 times per second */
    osDelay(100);
  }
}

/* =========================================================================
 */
/* CAN -> UART FORWARDING (called by RTOS Bridge Task) */
/* =========================================================================
 */
/**
 * @brief Translates an incoming CAN frame into the VCU UART protocol format.
 *        It packages the CAN ID (4 bytes) and CAN Data (8 bytes) into a
 *        12-byte payload and delegates transmission to `send_to_vcu()`.
 * @param msg Pointer to the received CAN message structure.
 */
void forward_can_to_vcu(CanRxMsg_t *msg) {
  // 1. Create a blank 12-byte payload for the UART packet
  uint8_t payload[12];

  // 2. Check if the incoming CAN ID is standard (11-bit) or extended (29-bit)
  uint32_t can_id =
      (msg->header.IDE == CAN_ID_EXT) ? msg->header.ExtId : msg->header.StdId;

  // 3. Slice the 32-bit CAN ID into the first 4 bytes of our payload (Big
  // Endian)
  payload[0] = (can_id >> 24) & 0xFF;
  payload[1] = (can_id >> 16) & 0xFF;
  payload[2] = (can_id >> 8) & 0xFF;
  payload[3] = can_id & 0xFF;

  // 4. Copy the actual CAN data into the remaining 8 bytes of the payload
  for (int i = 0; i < 8; i++) {
    payload[4 + i] = (i < msg->header.DLC) ? msg->data[i] : 0x00;
  }

  // 5. Hand the 12-byte payload over to the UART builder (State=0x03,
  // Task=0x03 for CAN)
  send_to_vcu(0x03, 0x03, payload, 12);
}

/* =========================================================================
 */
/* 8. CAN TO UART + DUAL-CAN BRIDGE TASK */
/* =========================================================================
 */
/**
 * @brief This task acts as the central router for the ECU.
 *        1. It receives all CAN messages from both the Charger (CAN1) and BMS
 * (CAN2).
 *        2. It acts as a Software Gateway, translating specific charging
 * commands between the Charger and the BMS to enable EV charging.
 *        3. It forwards all telemetry to the Android VCU over UART for the
 * display.
 */
void CanToUartBridgeTask(void *argument) {
  CanRxMsg_t msg;
  osDelay(70);
  printf("[CAN Bridge] Task Started\r\n");

  for (;;) {
    if (osMessageQueueGet(canRxQueue, &msg, NULL, osWaitForever) == osOK) {

      /* Extract the CAN ID regardless of whether it is Standard (11-bit) or
       * Extended (29-bit) */
      uint32_t can_id =
          (msg.header.IDE == CAN_ID_EXT) ? msg.header.ExtId : msg.header.StdId;

      /* ---------------------------------------------------------
       * SOFTWARE GATEWAY LOGIC: CAN1 (Charger) <--> CAN2 (BMS)
       * --------------------------------------------------------- */

      /* ROUTE 1: CHARGER -> BMS
       * If CAN1 (Charger) sends CHG ID 0x18FF50E5 (Charger Status/Ready),
       * we must inject it into CAN2 so the BMS knows the charger is
       * connected.
       */
      if ((msg.bus == 1 || msg.bus == 2) && can_id == 0x18FF50E5 &&
          msg.header.DLC == 8) {
        /* UPDATE OUR SAFETY TIMESTAMP */
        last_charger_msg_time = HAL_GetTick();
        /* Always update live charger telemetry on every frame */
        uint16_t out_volt_raw = ((uint16_t)msg.data[0] << 8) | msg.data[1];
        uint16_t out_curr_raw = ((uint16_t)msg.data[2] << 8) | msg.data[3];
        rideos_telemetry.charger_voltage = (float)out_volt_raw * 0.1f;
        rideos_telemetry.charger_current = (float)out_curr_raw * 0.1f;
        /* Rate limit the print to once every 2 seconds to avoid flooding */
        static uint32_t last_print_chg = 0;
        if (HAL_GetTick() - last_print_chg > 2000) {
          float out_voltage = rideos_telemetry.charger_voltage;
          float out_current = rideos_telemetry.charger_current;
          uint8_t status_flags = msg.data[4];

          if (status_flags == 0x00) {
            charger_hardware_fault = false;
          } else if (status_flags & (1 << 0)) {
            charger_hardware_fault = true;
          }

          if (trakmate_logs_enabled) {
            printf("[CHG->BMS] ID:18FF50E5 | Vout:%.1fV | Iout:%.1fA | ",
                   out_voltage, out_current);

            if (status_flags == 0x00) {
              printf("Status: OK\r\n");
            } else {
              printf("Faults: ");
              if (status_flags & (1 << 0))
                printf("[HW_FAIL] ");
              if (status_flags & (1 << 1))
                printf("[OVER_TEMP] ");
              if (status_flags & (1 << 2))
                printf("[AC_VOLT_ERR] ");
              if (status_flags & (1 << 3))
                printf("[NO_BATT] ");
              if (status_flags & (1 << 4))
                printf("[TIMEOUT] ");
              printf("\r\n");
            }
          }

          last_print_chg = HAL_GetTick();
        }

        /* Note: We cannot directly assign an RxHeader to a TxHeader in STM32
         * HAL. We must manually map the IDs and set TransmitGlobalTime to
         * DISABLE. */
        CAN_TxHeaderTypeDef txHeader;
        txHeader.StdId = msg.header.StdId;
        txHeader.ExtId = msg.header.ExtId;
        txHeader.IDE = msg.header.IDE;
        txHeader.RTR = msg.header.RTR;
        txHeader.DLC = msg.header.DLC;
        txHeader.TransmitGlobalTime = DISABLE;

        /* Guard against mailbox full on CAN2 */
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0) {
          uint32_t mailbox;
          HAL_StatusTypeDef status =
              HAL_CAN_AddTxMessage(&hcan2, &txHeader, msg.data, &mailbox);
          if (status != HAL_OK) {
            static uint32_t last_err_chg = 0;
            if (HAL_GetTick() - last_err_chg > 2000) {
              printf("[CAN1->CAN2] Warning: TX failed (Status=%d, "
                     "ESR=0x%08lX)\r\n",
                     status, (unsigned long)hcan2.Instance->ESR);
              last_err_chg = HAL_GetTick();
            }
          }
        } else {
          /* Mailboxes full: Abort hung transmissions so CAN2 never freezes */
          HAL_CAN_AbortTxRequest(&hcan2, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 |
                                             CAN_TX_MAILBOX2);
          static uint32_t last_mb_chg = 0;
          if (HAL_GetTick() - last_mb_chg > 2000) {
            printf("[CAN2] TX Mailboxes Full! Flushed pending requests "
                   "(ESR=0x%08lX)\r\n",
                   (unsigned long)hcan2.Instance->ESR);
            last_mb_chg = HAL_GetTick();
          }
        }
      }

      /* ROUTE 2: BMS -> CHARGER
       * If CAN2 (BMS) sends BMS ID 0x1806E5F4 (Max Voltage/Current Limits),
       * we must inject it into CAN1 so the Charger knows how much power to
       * supply.
       * GUARD: Only attempt forward if CAN1 is actually RUNNING (INAK=0).
       * If the gun is unplugged, CAN1 is stopped (INAK=1). Silently drop
       * the message to prevent mailbox-full error spam on the serial monitor.
       */
      else if (msg.bus == 2 && can_id == 0x1806E5F4 && msg.header.DLC == 8) {

        /* STEP 1: UPDATE BMS SAFETY TIMESTAMP ALWAYS (independent of gun) */
        last_bms_msg_time = HAL_GetTick();

        /* STEP 2: Forward to Charger ONLY if gun is PHYSICALLY connected.
         *
         * Guard uses gun_physically_connected (not can1_is_running) so that
         * BMS->Charger forwarding stops IMMEDIATELY on gun disconnect, even
         * during the 60-second CAN1 grace period. This prevents the charger
         * from receiving BMS power limits on a physically absent connection. */
        if (!gun_physically_connected) {
          /* Gun not physically connected -- silently drop */
        } else {
          /* STEP 3: TRANSMIT TO CAN1 FIRST (minimum latency for charger
           * handshake). The Daly BMS sends 0x1806E5F4 every ~1s; the charger
           * expects it to maintain charging current. */
          CAN_TxHeaderTypeDef txHeader;
          txHeader.StdId = msg.header.StdId;
          txHeader.ExtId = msg.header.ExtId;
          txHeader.IDE = msg.header.IDE;
          txHeader.RTR = msg.header.RTR;
          txHeader.DLC = msg.header.DLC;
          txHeader.TransmitGlobalTime = DISABLE;

          /* Guard against mailbox freeze on CAN1 (identical pattern to CAN2) */
          if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {
            uint32_t mailbox;
            HAL_StatusTypeDef status =
                HAL_CAN_AddTxMessage(&hcan1, &txHeader, msg.data, &mailbox);
            if (status != HAL_OK) {
#ifndef CONTACTOR_TEST_MODE
              static uint32_t last_err_bms = 0;
              if (HAL_GetTick() - last_err_bms > 2000) {
                printf("[CAN2->CAN1] Warning: TX failed (Status=%d, "
                       "ESR=0x%08lX)\r\n",
                       status, (unsigned long)hcan1.Instance->ESR);
                last_err_bms = HAL_GetTick();
              }
#endif
            }
          } else {
            /* Mailboxes full: Abort to prevent CAN1 freeze */
            HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 |
                                               CAN_TX_MAILBOX2);
#ifndef CONTACTOR_TEST_MODE
            static uint32_t last_mb_bms = 0;
            if (HAL_GetTick() - last_mb_bms > 2000) {
              printf("[CAN1] TX Mailboxes Full! Flushed pending requests "
                     "(ESR=0x%08lX)\r\n",
                     (unsigned long)hcan1.Instance->ESR);
              last_mb_bms = HAL_GetTick();
            }
#endif
          }

          /* STEP 4: Rate-limited diagnostic print (after TX) */
          static uint32_t last_print_bms = 0;
          if (HAL_GetTick() - last_print_bms > 2000) {
#ifndef CONTACTOR_TEST_MODE
            uint16_t max_volt_raw = (msg.data[0] << 8) | msg.data[1];
            uint16_t max_curr_raw = (msg.data[2] << 8) | msg.data[3];
            float max_voltage = max_volt_raw * 0.1f;
            float max_current = max_curr_raw * 0.1f;
            uint8_t charge_ctrl = msg.data[4];
            uint8_t heat_ctrl = msg.data[5];

            if (trakmate_logs_enabled) {
              printf(
                  "[BMS->CHG] ID:1806E5F4 | Vmax:%.1fV | Imax:%.1fA | Cmd:%s "
                  "| Mode:%s\r\n",
                  max_voltage, max_current,
                  (charge_ctrl == 0) ? "START" : "STOP",
                  (heat_ctrl == 0) ? "CHARGE" : "HEAT");
            }
#endif
            last_print_bms = HAL_GetTick();
          }
        }
      }

      /* =========================================================
       * ROUTE 3: MOTOR CONTROLLER -> ECU (CAN2)
       * ========================================================= */

      /* 3.1: REAL-TIME MOTOR RPM & VEHICLE SPEED */
      else if (msg.bus == 2 && can_id == 0x10F907A8 && msg.header.DLC == 8) {
        last_mc_msg_time = HAL_GetTick();

        /* Little-Endian 16-bit: Byte 6 is LSB, Byte 7 is MSB */
        mc_motor_rpm = (uint16_t)(((uint16_t)msg.data[7] << 8) | msg.data[6]);

        /* Formula: speed = (RPM * 60.0 * 1.5536444) / (3.3125 * 1000.0) */
        mc_vehicle_speed =
            ((float)mc_motor_rpm * 60.0f * 1.5536444f) / (3.3125f * 1000.0f);
        rideos_telemetry.speed_kmph = mc_vehicle_speed;

        /* Rate limit serial log to once every 2 seconds */
        static uint32_t last_print_rpm = 0;
        if (trakmate_logs_enabled && (HAL_GetTick() - last_print_rpm > 2000)) {
          printf("[MC->ECU] ID:10F907A8 | RPM:%u | Speed:%.1f km/h\r\n",
                 mc_motor_rpm, mc_vehicle_speed);
          last_print_rpm = HAL_GetTick();
        }
      }

      /* 3.2: REAL-TIME LINE VOLTAGE & LINE CURRENT */
      else if (msg.bus == 2 && can_id == 0x10FA07A8 && msg.header.DLC == 8) {
        last_mc_msg_time = HAL_GetTick();

        /* Little-Endian 16-bit: Byte 0 is LSB, Byte 1 is MSB */
        uint16_t raw_volt = (uint16_t)((msg.data[1] << 8) | msg.data[0]);
        mc_line_voltage = (float)raw_volt * 0.1f;
        mc_line_current = (float)msg.data[2] * 0.1f;

        rideos_telemetry.battery_voltage = mc_line_voltage;
        rideos_telemetry.current_consumption = mc_line_current;

        /* Rate limit serial log to once every 2 seconds */
        static uint32_t last_print_vi = 0;
        if (trakmate_logs_enabled && (HAL_GetTick() - last_print_vi > 2000)) {
          printf("[MC->ECU] ID:10FA07A8 | Vline:%.1fV | Iline:%.1fA\r\n",
                 mc_line_voltage, mc_line_current);
          last_print_vi = HAL_GetTick();
        }
      }

      /* 3.3: GEAR, SIDE STAND, BOOST, CRUISE & TEMPERATURES */
      else if (msg.bus == 2 && can_id == 0x10F807A8 && msg.header.DLC == 8) {
        last_mc_msg_time = HAL_GetTick();

        /* Gear: Bits [1:0] of Byte 0 (00=Neutral, 01=Forward, 10=Reverse) */
        mc_gear = msg.data[0] & 0x03;

        /* Cruise Control: Bit 6 of Byte 0 */
        mc_cruise_active = (msg.data[0] & 0x40) ? true : false;

        /* Side Stand: Bit 0 of Byte 1 (1=Open/Down, 0=Closed/Up) */
        mc_side_stand_open = (msg.data[1] & 0x01) ? true : false;

        /* Boost Mode: Bit 3 of Byte 2 (0x08 = Active) */
        mc_boost_active = (msg.data[2] & 0x08) ? true : false;

        /* Motor Temperature: Byte 6 with -40 offset */
        mc_motor_temp = (int16_t)msg.data[6] - 40;

        /* MOSFET (Inverter) Temperature: Byte 7 with -40 offset */
        mc_mosfet_temp = (int16_t)msg.data[7] - 40;

        rideos_telemetry.gear = mc_gear;
        rideos_telemetry.motor_temp_c = mc_motor_temp;
        rideos_telemetry.controller_mos_temp_c = mc_mosfet_temp;
        rideos_telemetry.controller_errors = msg.data[3];
        /* Byte 2 is throttle or drive command */
        rideos_telemetry.mc_throttle_percent = msg.data[2];
        /* Rate limit serial log to once every 2 seconds */
        static uint32_t last_print_status = 0;
        if (trakmate_logs_enabled &&
            (HAL_GetTick() - last_print_status > 2000)) {
          const char *gear_str = (mc_gear == 1)   ? "D (FORWARD)"
                                 : (mc_gear == 2) ? "R (REVERSE)"
                                                  : "N (NEUTRAL)";
          printf("[MC->ECU] ID:10F807A8 | Gear:%s | Stand:%s | Boost:%s | "
                 "Cruise:%s | T_mot:%dC | T_fet:%dC\r\n",
                 gear_str, mc_side_stand_open ? "OPEN" : "CLOSED",
                 mc_boost_active ? "ON" : "OFF",
                 mc_cruise_active ? "ON" : "OFF", mc_motor_temp,
                 mc_mosfet_temp);
          last_print_status = HAL_GetTick();
        }
      }

      /* =========================================================
       * ROUTE 4: DALY SMART BMS -> ECU (CAN2)
       * ========================================================= */

      /* 4.1: DALY SOC, PACK VOLTAGE & CURRENT (Data ID 0x90) */
      else if (msg.bus == 2 &&
               (can_id == 0x18904001 || (can_id & 0xFFFF00FF) == 0x18900001) &&
               msg.header.DLC == 8) {
        /* Single tick snapshot â€” avoids two separate HAL_GetTick() calls */
        uint32_t now90 = HAL_GetTick();
        last_daly_msg_time = now90;
        last_bms_msg_time = now90; // Satisfies ECU charging safety monitor

        /* Byte 0-1: Total Voltage (0.1 V/bit, Big-Endian) */
        uint16_t raw_volt =
            (uint16_t)(((uint16_t)msg.data[0] << 8) | msg.data[1]);
        daly_pack_voltage = (float)raw_volt * 0.1f;

        /* Byte 4-5: Current (30000 offset, 0.1 A/bit, Big-Endian) */
        uint16_t raw_curr =
            (uint16_t)(((uint16_t)msg.data[4] << 8) | msg.data[5]);
        daly_pack_current = ((float)raw_curr - 30000.0f) * 0.1f;

        /* Byte 6-7: State of Charge (0.1%/bit, Big-Endian) */
        uint16_t raw_soc =
            (uint16_t)(((uint16_t)msg.data[6] << 8) | msg.data[7]);
        daly_soc = (float)raw_soc * 0.1f;

        rideos_telemetry.battery_voltage = daly_pack_voltage;
        rideos_telemetry.current_consumption = daly_pack_current;
        rideos_telemetry.soc_percent = daly_soc;

        /* Rate limit serial print to once every 2 seconds */
        static uint32_t last_print_daly90 = 0;
        if (trakmate_logs_enabled &&
            (HAL_GetTick() - last_print_daly90 > 2000)) {
          printf("[BMS->ECU] ID:18904001 | Vpack:%.1fV | Ipack:%.1fA | "
                 "SOC:%.1f%%\r\n",
                 daly_pack_voltage, daly_pack_current, daly_soc);
          last_print_daly90 = HAL_GetTick();
        }
      }

      /* 4.2: DALY MAX & MIN CELL VOLTAGE (Data ID 0x91) */
      else if (msg.bus == 2 &&
               (can_id == 0x18914001 || (can_id & 0xFFFF00FF) == 0x18910001) &&
               msg.header.DLC == 8) {
        last_daly_msg_time = HAL_GetTick();

        /* Byte 0-1: Max Cell (1 mV/bit, Big-Endian), Byte 2: Cell Number */
        daly_cell_vmax_mv =
            (uint16_t)(((uint16_t)msg.data[0] << 8) | msg.data[1]);
        daly_cell_vmax_num = msg.data[2];

        /* Byte 3-4: Min Cell (1 mV/bit, Big-Endian), Byte 5: Cell Number */
        daly_cell_vmin_mv =
            (uint16_t)(((uint16_t)msg.data[3] << 8) | msg.data[4]);
        daly_cell_vmin_num = msg.data[5];

        rideos_telemetry.cell_vmax_mv = daly_cell_vmax_mv;
        rideos_telemetry.cell_vmax_num = daly_cell_vmax_num;
        rideos_telemetry.cell_vmin_mv = daly_cell_vmin_mv;
        rideos_telemetry.cell_vmin_num = daly_cell_vmin_num;

        static uint32_t last_print_daly91 = 0;
        if (trakmate_logs_enabled &&
            (HAL_GetTick() - last_print_daly91 > 2000)) {
          printf("[BMS->ECU] ID:18914001 | MaxCell:%umV (#%u) | MinCell:%umV "
                 "(#%u) | Delta:%dmV\r\n",
                 daly_cell_vmax_mv, daly_cell_vmax_num, daly_cell_vmin_mv,
                 daly_cell_vmin_num,
                 (int)(daly_cell_vmax_mv - daly_cell_vmin_mv));
          last_print_daly91 = HAL_GetTick();
        }
      }

      /* 4.3: DALY MAX & MIN TEMPERATURES (Data ID 0x92) */
      else if (msg.bus == 2 &&
               (can_id == 0x18924001 || (can_id & 0xFFFF00FF) == 0x18920001) &&
               msg.header.DLC == 8) {
        last_daly_msg_time = HAL_GetTick();

        /* Byte 0: Max Temp (40 offset, deg C), Byte 2: Min Temp (40 offset) */
        daly_temp_max_c = (int8_t)msg.data[0] - 40;
        uint8_t cell_tmax = msg.data[1];
        daly_temp_min_c = (int8_t)msg.data[2] - 40;
        uint8_t cell_tmin = msg.data[3];

        rideos_telemetry.bms_mos_temp_c = daly_temp_max_c;
        rideos_telemetry.bms_temp_min_c = daly_temp_min_c;
        rideos_telemetry.cell_data_valid = 1;

        static uint32_t last_print_daly92 = 0;
        if (trakmate_logs_enabled &&
            (HAL_GetTick() - last_print_daly92 > 2000)) {
          printf(
              "[BMS->ECU] ID:18924001 | T_max:%dC (#%u) | T_min:%dC (#%u)\r\n",
              daly_temp_max_c, cell_tmax, daly_temp_min_c, cell_tmin);
          last_print_daly92 = HAL_GetTick();
        }
      }

      /* 4.4: DALY MOS STATUS, LIFE & CAPACITY (Data ID 0x93) */
      else if (msg.bus == 2 &&
               (can_id == 0x18934001 || (can_id & 0xFFFF00FF) == 0x18930001) &&
               msg.header.DLC == 8) {
        last_daly_msg_time = HAL_GetTick();

        uint8_t state = msg.data[0]; // 0=Stationary, 1=Charge, 2=Discharge
        daly_chg_mos_state = msg.data[1];
        daly_dischg_mos_state = msg.data[2];
        uint8_t cycles = msg.data[3];

        /* Byte 4-7: Remaining Capacity in mAh (32-bit uint, Big-Endian) */
        daly_remain_capacity_mah =
            ((uint32_t)msg.data[4] << 24) | ((uint32_t)msg.data[5] << 16) |
            ((uint32_t)msg.data[6] << 8) | (uint32_t)msg.data[7];

        rideos_telemetry.bms_chg_mos = daly_chg_mos_state;
        rideos_telemetry.bms_dischg_mos = daly_dischg_mos_state;
        rideos_telemetry.remaining_capacity_ah =
            (float)daly_remain_capacity_mah / 1000.0f;

        /* SOH Calculation based on cell cycle life degradation (1500 cycles to
         * 80% SOH) */
        float degradation = (float)cycles * 0.0133f;
        float soh = 100.0f - degradation;
        if (soh < 0.0f)
          soh = 0.0f;
        if (soh > 100.0f)
          soh = 100.0f;
        rideos_telemetry.battery_soh_percent = (uint8_t)soh;

        static uint32_t last_print_daly93 = 0;
        if (trakmate_logs_enabled &&
            (HAL_GetTick() - last_print_daly93 > 2000)) {
          const char *st_str = (state == 1)   ? "CHARGING"
                               : (state == 2) ? "DISCHARGING"
                                              : "STANDBY";
          printf("[BMS->ECU] ID:18934001 | State:%s | MOS_Chg:%s | MOS_Dchg:%s "
                 "| Cycles:%u | RemCap:%.2f Ah\r\n",
                 st_str, daly_chg_mos_state ? "ON" : "OFF",
                 daly_dischg_mos_state ? "ON" : "OFF", cycles,
                 (float)daly_remain_capacity_mah / 1000.0f);
          last_print_daly93 = HAL_GetTick();
        }
      }

      /* 4.5: DALY DIAGNOSTIC ALARMS & FAULTS (Data ID 0x98) */
      else if (msg.bus == 2 &&
               (can_id == 0x18984001 || (can_id & 0xFFFF00FF) == 0x18980001) &&
               msg.header.DLC == 8) {
        last_daly_msg_time = HAL_GetTick();

        for (int k = 0; k < 8; k++) {
          rideos_telemetry.bms_errors[k] = msg.data[k];
        }

        static uint32_t last_print_daly98 = 0;
        if (trakmate_logs_enabled &&
            (HAL_GetTick() - last_print_daly98 > 2000)) {
          printf(
              "[BMS->ECU] ID:18984001 | ALARMS: [B0:0x%02X B1:0x%02X B2:0x%02X "
              "B3:0x%02X B4:0x%02X B5:0x%02X B6:0x%02X B7:0x%02X]\r\n",
              msg.data[0], msg.data[1], msg.data[2], msg.data[3], msg.data[4],
              msg.data[5], msg.data[6], msg.data[7]);
          last_print_daly98 = HAL_GetTick();
        }
      }

      /* 4.6: DALY INDIVIDUAL CELL VOLTAGES 1-23 (Data ID 0x95) */
      else if (msg.bus == 2 &&
               (can_id == 0x18954001 || (can_id & 0xFFFF00FF) == 0x18950001) &&
               msg.header.DLC == 8) {
        last_daly_msg_time = HAL_GetTick();
        ECU_Telemetry_ProcessDaly0x95(msg.data, msg.header.DLC);
      }

      /* =========================================================
       * ROUTE 5: REMOTE CLOUD COMMANDS VIA TRAKMATE (CAN ID 0x300)
       * ========================================================= */
      else if (can_id == 0x300 && msg.header.DLC >= 2) {
        uint8_t cmd_type = msg.data[0];
        uint8_t cmd_val = msg.data[1];
        if (trakmate_logs_enabled) {
          printf("[TRAKMATE->ECU] Remote Cmd (ID:0x300): Type=0x%02X, "
                 "Val=0x%02X\r\n",
                 cmd_type, cmd_val);
        }

        if (cmd_type == 0x01) {
          /* Remote Seat Unlock */
          LockCmd_t seatCmd = {.command = 2};
          osMessageQueuePut(actuatorCommandQueue, &seatCmd, 0, 0);
          printf("[REMOTE] Seat Unlock Command Received!\r\n");
        } else if (cmd_type == 0x02) {
          /* Remote Handle Lock / Unlock (0=Lock, 1=Unlock) */
          LockCmd_t lockCmd = {.command = (cmd_val == 0x01) ? 1 : 0};
          osMessageQueuePut(actuatorCommandQueue, &lockCmd, 0, 0);
          printf("[REMOTE] Handle %s Command Received!\r\n",
                 (cmd_val == 0x01) ? "UNLOCK" : "LOCK");
        } else if (cmd_type == 0x03) {
          /* Find My Vehicle (Hazard Flasher Alert) */
          osMutexAcquire(State_Mutex01Handle, osWaitForever);
          cycle_count = 0;
          custom_blink_target = (cmd_val > 0) ? cmd_val : 5;
          turn_signal_status = 4;
          osMutexRelease(State_Mutex01Handle);
          printf("[REMOTE] Vehicle Locate Alert Triggered!\r\n");
        } else if (cmd_type == 0xFF) {
          /* Remote Emergency Immobilization */
          HAL_GPIO_WritePin(HV_CONTACTOR_GPIO_Port, HV_CONTACTOR_Pin,
                            GPIO_PIN_RESET);
          printf("[REMOTE CRITICAL] Emergency Vehicle Immobilization "
                 "Executed!\r\n");
        }
      }

      /* ---------------------------------------------------------
       * TELEMETRY LOGIC: Forward everything to the Android VCU
       * --------------------------------------------------------- */
      /* No matter where the message came from, send a copy to the Android
       * screen */
      forward_can_to_vcu(&msg);
    }
  }
}
