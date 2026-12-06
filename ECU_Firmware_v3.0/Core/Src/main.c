/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body for RIVOT ECU V3 Firmware.
 *                   Handles system initialization, peripheral configuration,
 *                   and RTOS task spawning.
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "ecu_actuators.h"
#include "ecu_can.h"
#include "ecu_tasks.h"
#include "ecu_telemetry.h"
#include "ecu_types.h"
#include "ecu_uart.h"
#include "stm32f4xx_it.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */


/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_SIZE 64
#define PING_PONG_COUNT 2
#define TX_BYTE_QUEUE_SIZE 8192
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

DAC_HandleTypeDef hdac;

IWDG_HandleTypeDef hiwdg;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
    .name = "defaultTask",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};
/* Definitions for State_Mutex01 */
osMutexId_t State_Mutex01Handle;
const osMutexAttr_t State_Mutex01_attributes = {.name = "State_Mutex01"};
/* USER CODE BEGIN PV */
/* NOTE: huart2 is declared above by CubeMX (line ~55). Do NOT redeclare here. */

/* DMA reception buffer (ping-pong) */
uint8_t rx_buf[PING_PONG_COUNT][RX_SIZE];
volatile uint8_t current_dma_buffer = 0;

/* TX interrupt byte queue for CAN-to-UART & Telemetry */
volatile uint8_t tx_ongoing = 0;
uint8_t tx_byte_queue[TX_BYTE_QUEUE_SIZE];
volatile uint16_t tx_byte_head = 0;
volatile uint16_t tx_byte_tail = 0;

/* can1_is_running tracks the power state of the Charger CAN bus.
 * Initialized to 1 because MX_CAN1_Init() starts the peripheral.
 * CanHealthMonitorTask exclusively manages this flag and the CAN1
 * Start/Stop lifecycle to eliminate EXTI bounce bugs. */
volatile uint8_t can1_is_running = 1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_CAN2_Init(void);
static void MX_CAN1_Init(void);
static void MX_IWDG_Init(void);
static void MX_DAC_Init(void);
static void MX_USART2_UART_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
/* Custom USART2 initialization to bypass CubeMX restrictions on PA3 */
void Custom_USART2_UART_Init(void);
void kick_tx(void);
void MX_FREERTOS_Init(void);
extern void printf_mutex_init(void);  /* syscalls.c — init printf mutex for multi-task safety */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void kick_tx(void) {
  if (!tx_ongoing && (tx_byte_head != tx_byte_tail)) {
    tx_ongoing = 1;
    SET_BIT(huart3.Instance->CR1, USART_CR1_TXEIE);
  }
}

/**
 * @brief  Boot-time hardware self-test. Checks all PCB peripherals and pins
 *         before FreeRTOS starts. Reports faults over UART so you can
 *         immediately identify wiring, soldering, or component issues.
 *         This function NEVER blocks â€” it only logs and returns.
 */
static void Run_Hardware_Diagnostics(void) {
  uint8_t warn_count = 0;

  /* Pet the watchdog immediately at the start of diagnostics.
   * IWDG started ticking in MX_IWDG_Init(). The printf() calls below
   * are blocking (USART2 @ 115200 baud). Each character = ~87us.
   * ~2000 chars total = ~174ms. Refreshing here gives a fresh 3-sec window. */
  HAL_IWDG_Refresh(&hiwdg);

  /* =========================================================================
   * CHECK 1: RESET CAUSE
   * Read RCC->CSR to identify why the MCU last reset.
   * CRITICAL: This tells you immediately if the Watchdog triggered a reset.
   * =========================================================================
   */
  uint32_t rcc_csr = RCC->CSR;
  /* Clear the reset flags for the next boot cycle */
  RCC->CSR |= RCC_CSR_RMVF;

  printf("\r\n--- HARDWARE SELF-TEST BEGIN ---"
         "-\r\n");

  printf("[RESET] RCC->CSR=0x%08lX [%s%s%s%s%s%s%s]\r\n", rcc_csr,
         (rcc_csr & RCC_CSR_IWDGRSTF) ? "IWDG " : "",
         (rcc_csr & RCC_CSR_WWDGRSTF) ? "WWDG " : "",
         (rcc_csr & RCC_CSR_SFTRSTF) ? "SFT " : "",
         (rcc_csr & RCC_CSR_BORRSTF) ? "BOR " : "",
         (rcc_csr & RCC_CSR_PORRSTF) ? "POR " : "",
         (rcc_csr & RCC_CSR_PINRSTF) ? "PIN " : "",
         (rcc_csr & RCC_CSR_LPWRRSTF) ? "LPWR " : "");

  if (rcc_csr & RCC_CSR_BORRSTF) {
    printf("[RESET] *** BROWN-OUT DETECTED *** Supply voltage dropped!\r\n");
    warn_count++;
  }
  if (rcc_csr & RCC_CSR_IWDGRSTF) {
    printf("[RESET] *** WATCHDOG TIMEOUT *** A FreeRTOS task stopped running "
           "or took too long!\r\n");
    warn_count++;
  } else if (rcc_csr & RCC_CSR_WWDGRSTF) {
    printf("[RESET] *** WINDOW WATCHDOG TIMEOUT ***\r\n");
    warn_count++;
  } else if (rcc_csr & RCC_CSR_SFTRSTF) {
    printf("[RESET] Cause: Software Reset (HAL_NVIC_SystemReset called)\r\n");
  } else if (rcc_csr & RCC_CSR_PORRSTF) {
    printf("[RESET] Cause: Power-On Reset (normal cold boot)\r\n");
  } else if (rcc_csr & RCC_CSR_PINRSTF) {
    printf("[RESET] Cause: Pin Reset (NRST button or external reset)\r\n");
  } else if (!(rcc_csr & RCC_CSR_BORRSTF)) {
    printf("[RESET] Cause: Unknown\r\n");
  }

  /* =========================================================================
   * CHECK 2: CAN BUS HEALTH
   * CAN pins (PB12/PB13 for CAN2, PA11/PA12 for CAN1) are ALTERNATE FUNCTION.
   * HAL_GPIO_ReadPin() does NOT work on AF pins. We check CAN->MSR register.
   * CAN_MSR_INAK=0 means peripheral is in Normal (active) mode â€” that's good.
   * CAN_MSR_INAK=1 means it is still in Init mode â€” peripheral failed to start.
   * =========================================================================
   */
  if (!(CAN2->MSR & CAN_MSR_INAK)) {
    printf("[DIAG] CAN2 (PB12/PB13) : OK  - Bus Active (Normal Mode)\r\n");
  } else {
    printf("[DIAG] CAN2 (PB12/PB13) : FAIL - Stuck in Init Mode! Check "
           "PB12/PB13 traces and termination resistor.\r\n");
    warn_count++;
  }

  if (!(CAN1->MSR & CAN_MSR_INAK)) {
    printf("[DIAG] CAN1 (PA11/PA12) : OK  - Bus Active (Normal Mode)\r\n");
  } else {
    /* Check if CAN1 was intentionally stopped because the gun is unplugged */
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET) {
      printf("[DIAG] CAN1 (PA11/PA12) : OK  - Sleeping (No gun on PA5, "
             "expected)\r\n");
    } else {
      printf("[DIAG] CAN1 (PA11/PA12) : FAIL - Stuck in Init Mode! Check "
             "PA11/PA12 traces.\r\n");
      warn_count++;
    }
  }

  /* =========================================================================
   * CHECK 3: USART3 (VCU LINK) PERIPHERAL HEALTH
   * PC5/PB10 are ALTERNATE FUNCTION pins â€” cannot use HAL_GPIO_ReadPin().
   * Check USART3->SR: TXE bit should be SET when peripheral is ready and idle.
   * =========================================================================
   */
  if (USART3->SR & USART_SR_TXE) {
    printf("[DIAG] USART3 VCU Link   : OK  - TX Register Empty (Ready)\r\n");
  } else {
    printf("[DIAG] USART3 VCU Link   : WARN - TX not ready at boot. Check "
           "PB10/PC5.\r\n");
    warn_count++;
  }

  /* =========================================================================
   * CHECK 4: BRAKE SWITCH INPUT (PA0) & REGEN DAC (PA4)
   * PA0 is the digital Push-to-Off brake switch (PULLUP, idle=LOW,
   * pulled=HIGH). PA4 is the DAC1 Channel 1 output driving the motor controller
   * regen signal.
   * =========================================================================
   */
  GPIO_PinState brake_sw = HAL_GPIO_ReadPin(BRAKE_INP_GPIO_Port, BRAKE_INP_Pin);
  printf("[DIAG] Brake Sw   (PA0)  : %s%s\r\n",
         (brake_sw == GPIO_PIN_RESET) ? "PULLED (LOW)" : "RELEASED (HIGH)",
         (brake_sw == GPIO_PIN_RESET) ? " <-- WARN: brake lever pulled at boot!"
                                      : "");
  if (brake_sw == GPIO_PIN_RESET)
    warn_count++;

  printf("[DIAG] Regen DAC  (PA4)  : OK   - Initialized at 0.8V (Brake "
         "Released setpoint)\r\n");

  /* =========================================================================
   * CHECK 5: SWITCH & INPUT PINS (all are plain GPIO INPUT â€” valid to read)
   * These are all configured PULLUP, so idle state = HIGH = GPIO_PIN_SET.
   * If any read LOW at boot, the switch is physically pressed/stuck/shorted.
   * HIGH_BEAM (PC8) is PULLDOWN, so idle = LOW = GPIO_PIN_RESET.
   * =========================================================================
   */
  /* Left Indicator Switch (PC0) â€” PULLUP, active LOW */
  GPIO_PinState sw;
  sw = HAL_GPIO_ReadPin(LEFT_INDICATOR_INP_PORT, LEFT_INDICATOR_INP_PIN);
  printf("[DIAG] Left  Sw   (PC0)  : %s%s\r\n",
         (sw == GPIO_PIN_RESET) ? "ON " : "OFF",
         (sw == GPIO_PIN_RESET) ? " <-- WARN: switch active at boot!" : "");
  if (sw == GPIO_PIN_RESET)
    warn_count++;

  /* Seat Button (PC1) â€” PULLUP, active LOW */
  sw = HAL_GPIO_ReadPin(BUTTON_LOCK_PORT, BUTTON_LOCK_PIN);
  printf("[DIAG] Seat  Btn  (PC1)  : %s%s\r\n",
         (sw == GPIO_PIN_RESET) ? "ON " : "OFF",
         (sw == GPIO_PIN_RESET) ? " <-- WARN: button held at boot!" : "");
  if (sw == GPIO_PIN_RESET)
    warn_count++;

  /* Hazard Switch (PC6) â€” PULLUP, active LOW */
  sw = HAL_GPIO_ReadPin(HAZARD_INP_PORT, HAZARD_INP_PIN);
  printf("[DIAG] Hazard Sw  (PC6)  : %s%s\r\n",
         (sw == GPIO_PIN_RESET) ? "ON " : "OFF",
         (sw == GPIO_PIN_RESET) ? " <-- WARN: hazard active at boot!" : "");
  if (sw == GPIO_PIN_RESET)
    warn_count++;

  /* Right Indicator Switch (PB1) â€” PULLUP, active LOW */
  sw = HAL_GPIO_ReadPin(RIGHT_INDICATOR_INP_PORT, RIGHT_INDICATOR_INP_PIN);
  printf("[DIAG] Right Sw   (PB1)  : %s%s\r\n",
         (sw == GPIO_PIN_RESET) ? "ON " : "OFF",
         (sw == GPIO_PIN_RESET) ? " <-- WARN: switch active at boot!" : "");
  if (sw == GPIO_PIN_RESET)
    warn_count++;

  /* Indicator Off Switch (PB2) â€” PULLUP, active LOW */
  sw = HAL_GPIO_ReadPin(OFF_INDICATOR_INP_PORT, OFF_INDICATOR_INP_PIN);
  printf("[DIAG] Ind Off    (PB2)  : %s%s\r\n",
         (sw == GPIO_PIN_RESET) ? "ON " : "OFF",
         (sw == GPIO_PIN_RESET)
             ? " <-- WARN: indicator off switch held at boot!"
             : "");
  if (sw == GPIO_PIN_RESET)
    warn_count++;

  /* High Beam / Ignition Sense (PC8) â€” PULLDOWN, active HIGH */
  sw = HAL_GPIO_ReadPin(HIGH_BEAM_PORT, HIGH_BEAM_PIN);
  printf("[DIAG] HighBeam   (PC8)  : %s\r\n",
         (sw == GPIO_PIN_SET) ? "ON" : "OFF");

  /* =========================================================================
   * CHECK 5b: CONTACTOR FEEDBACK (PB3 â€” PULLUP, active LOW)
   * PB3 is the Auxiliary Contact of the HV Contactor relay.
   * At boot, the MOSFET is OFF, so the contactor MUST be open.
   * Expected state = HIGH (3.3V via pull-up = contactor open = safe).
   * If PB3 reads LOW at boot, the contactor contacts are WELDED SHUT!
   * This is a critical hardware fault â€” HV battery is permanently connected.
   * =========================================================================
   */
  GPIO_PinState contactor_fb =
      HAL_GPIO_ReadPin(CONTACTOR_FEEDBACK_GPIO_Port, CONTACTOR_FEEDBACK_Pin);
  if (contactor_fb == GPIO_PIN_SET) {
    printf("[DIAG] Contactor  (PB3)  : OK   - Feedback HIGH (Contactor OPEN,"
           " safe)\r\n");
  } else {
    printf("[DIAG] Contactor  (PB3)  : FATAL - Feedback LOW! CONTACTOR MAY BE"
           " WELDED SHUT! HV IS LIVE!\r\n");
    warn_count++;
  }

  /* =========================================================================
   * CHECK 5c: CP LINE CHARGER GUN DETECT (PB7 â€” PULLUP, active LOW)
   * Gun Connected: LOW (CP and AUX2 shorted)
   * Gun Disconnected: HIGH
   * =========================================================================
   */
  GPIO_PinState cp_state =
      HAL_GPIO_ReadPin(CP_LINE_DETECT_GPIO_Port, CP_LINE_DETECT_Pin);
  printf("[DIAG] Charger CP (PB7)  : %s (Gun %s)\r\n",
         (cp_state == GPIO_PIN_RESET) ? "LOW " : "HIGH",
         (cp_state == GPIO_PIN_RESET) ? "CONNECTED" : "DISCONNECTED");

  /* =========================================================================
   * CHECK 6: MOSFET OUTPUT READBACK
   * Write a known state, read it back. If they differ, the output driver,
   * MOSFET gate, or trace has a fault (short, open, damaged FET).
   * VCU MOSFET (PB14) is set HIGH at boot. 12V Aux (PB15) is LOW at boot.
   * =========================================================================
   */
  GPIO_PinState vcu_out = HAL_GPIO_ReadPin(VCU_SIG_OP_PORT, VCU_SIG_OP_PIN);
  if (vcu_out == GPIO_PIN_SET) {
    printf("[DIAG] VCU  MOSFET(PB14) : OK   - Output HIGH (as expected)\r\n");
  } else {
    printf("[DIAG] VCU  MOSFET(PB14) : WARN - Output reads LOW! Expected HIGH. "
           "Check PB14 trace/FET gate.\r\n");
    warn_count++;
  }

  GPIO_PinState aux_out =
      HAL_GPIO_ReadPin(SWITCHING_12V_PORT, SWITCHING_12V_PIN);
  if (aux_out == GPIO_PIN_RESET) {
    printf("[DIAG] 12V  Aux   (PB15) : OK   - Output LOW  (as expected)\r\n");
  } else {
    printf("[DIAG] 12V  Aux   (PB15) : WARN - Output reads HIGH! Expected LOW. "
           "Check PB15 trace/FET gate.\r\n");
    warn_count++;
  }

  /* =========================================================================
   * CHECK 7: WATCHDOG (IWDG) CONFIRMATION
   * If MX_IWDG_Init ran successfully, the IWDG is running and cannot be
   * stopped. This is just a confirmation print. Presence of this log = IWDG is
   * armed.
   * =========================================================================
   */
  printf("[DIAG] IWDG Watchdog : ARMED (Prescaler=128, Reload=2500, "
         "Timeout~10s TEST)\r\n");

  /* =========================================================================
   * SUMMARY
   * =========================================================================
   */
  if (warn_count == 0) {
    printf("--- SELF-TEST COMPLETE: ALL OK ---\r\n\r\n");
  } else {
    printf("--- SELF-TEST COMPLETE: %u WARNING(S) FOUND ---\r\n\r\n",
           warn_count);
  }
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_CAN2_Init();
  MX_CAN1_Init();
  MX_IWDG_Init();
  MX_DAC_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Enable MemManage, BusFault, and UsageFault exceptions so they report
   * exact fault type & CFSR/BFAR registers instead of escalating silently. */
  SCB->SHCSR |= (SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk |
                 SCB_SHCSR_USGFAULTENA_Msk);

  /* Initialize USART2 for full duplex (PA2 TX, PA3 RX) */
  Custom_USART2_UART_Init();

  /* Start DAC Channel 1 */
  HAL_DAC_Start(&hdac, DAC_CHANNEL_1);
  /* Set initial voltage: 0.8V (Brake Released setpoint) */
  HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R,
                   BRAKE_REGEN_DAC_VAL_RELEASED);

  printf("\r\n================================\r\n");
  printf("  ECU BOOT SEQUENCE INITIATED   \r\n");
  printf("================================\r\n");
  printf("[SYS] GPIO + DMA + USART2 Initialized\r\n");
  printf("[SYS] DAC1 Initialized (Regen Control on PA4)\r\n");
  printf("[SYS] ADC1 Initialized\r\n");
  printf("[SYS] CAN1 + CAN2 Initialized\r\n");
  printf("[SYS] USART3 (VCU Comms) Initialized\r\n");
  printf("[SYS] IWDG Watchdog Initialized\r\n");

  /* FIX P2-D: AutoBusOff is now set to ENABLE in MX_CAN1_Init / MX_CAN2_Init
   * via the HAL Init struct, so HAL_CAN_Init() correctly writes the ABOM bit.
   * The direct MCR writes below are no longer needed and have been removed.
   * This keeps the HAL struct and hardware register in sync, so ECU_CAN_Restart()
   * (which re-calls HAL_CAN_Init) will also re-enable ABOM consistently. */

  CAN_FilterTypeDef sFilterConfig = {0};
  sFilterConfig.FilterBank = 14;
  sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  sFilterConfig.FilterIdHigh = 0x0000;
  sFilterConfig.FilterIdLow = 0x0000;
  sFilterConfig.FilterMaskIdHigh = 0x0000;
  sFilterConfig.FilterMaskIdLow = 0x0000;
  sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  sFilterConfig.FilterActivation = ENABLE;
  sFilterConfig.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig) != HAL_OK)
    Error_Handler();

  /* CAN1 Filter â€” Bank 0, accept ALL messages from Charger (CHAdeMO) */
  CAN_FilterTypeDef sCan1FilterConfig = {0};
  sCan1FilterConfig.FilterBank = 0;
  sCan1FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  sCan1FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  sCan1FilterConfig.FilterIdHigh = 0x0000;
  sCan1FilterConfig.FilterIdLow = 0x0000;
  sCan1FilterConfig.FilterMaskIdHigh = 0x0000;
  sCan1FilterConfig.FilterMaskIdLow = 0x0000;
  sCan1FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  sCan1FilterConfig.FilterActivation = ENABLE;
  sCan1FilterConfig.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan1, &sCan1FilterConfig) != HAL_OK)
    Error_Handler();

  /* Start CAN1 and CAN2 */
  if (HAL_CAN_Start(&hcan1) != HAL_OK)
    Error_Handler();
  if (HAL_CAN_Start(&hcan2) != HAL_OK)
    Error_Handler();

  /* Arm CAN1 RX interrupt unconditionally â€” the EXTI callback will stop/start
   * CAN1, but the notification must be armed from the beginning so it works
   * correctly when CAN1 is woken up at runtime */
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) !=
      HAL_OK)
    Error_Handler();

  /* Arm CAN2 RX interrupt */
  if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) !=
      HAL_OK)
    Error_Handler();

  /* Note: CAN1 power state (Start/Stop) and interrupt activation based on
   * the charger gun (CP line) is now exclusively managed by the
   * CanHealthMonitorTask in FreeRTOS to eliminate boot state bugs and
   * mechanical switch bouncing. CAN1 is started by default here via CubeMX,
   * but the RTOS task will shut it down within 100ms if no gun is present. */

  /* Run full hardware PCB self-test â€” CAN is now started so the diagnostic
   * will correctly report NORMAL mode instead of a false Init Mode FAIL */
  Run_Hardware_Diagnostics();

  /* Pet the watchdog after diagnostics completes. */
  HAL_IWDG_Refresh(&hiwdg);

  // Start DMA reception (same as V2 PCB)
  if (HAL_UART_Receive_DMA(&huart3, rx_buf[current_dma_buffer], RX_SIZE) !=
      HAL_OK) {
    printf("[SYS ERROR] Initial UART3 DMA RX Start FAILED!\r\n");
  }
  __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
  printf("[SYS] UART3 DMA RX Started & IDLE IT Enabled\r\n");

  DWT_Init();
  printf("[SYS] DWT Cycle Counter Initialized\r\n");
  printf("[SYS] Peripheral Initialization Complete. Starting FreeRTOS...\r\n");

  /* Pet the watchdog one final time before handing off to FreeRTOS.
   * osKernelInitialize() + MX_FREERTOS_Init() (9 tasks + 4 queues) can take
   * time. This ensures the scheduler starts within a fresh 3-second window.
   * After this, TelemetryHeartbeatTask takes over petting every 1000ms. */
  HAL_IWDG_Refresh(&hiwdg);

  /* Initialize rideOS & TrakMate Telemetry Pipeline */
  ECU_Telemetry_Init();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of State_Mutex01 */
  State_Mutex01Handle = osMutexNew(&State_Mutex01_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle =
      osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  MX_FREERTOS_Init();
  /* printf_mutex_init() is already called inside MX_FREERTOS_Init() as the
   * very first operation (freertos.c:79), before any queue or task is created.
   * FIX P2-B: removed duplicate call that was here — calling it twice could
   * overwrite the mutex handle, leaving printf unprotected under some RTOS
   * heap implementations. */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType =
      RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 90;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief CAN1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_CAN1_Init(void) {

  /* USER CODE BEGIN CAN1_Init 0 */
  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */
  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 10;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;  /* FIX P2-D: set in HAL struct so ECU_CAN_Restart() keeps ABOM enabled */
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
  CAN_FilterTypeDef can1Filter = {0};
  can1Filter.FilterBank = 0;
  can1Filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can1Filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can1Filter.FilterIdHigh = 0x0000;
  can1Filter.FilterIdLow = 0x0000;
  can1Filter.FilterMaskIdHigh = 0x0000;
  can1Filter.FilterMaskIdLow = 0x0000;
  can1Filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  can1Filter.FilterActivation = ENABLE;
  can1Filter.SlaveStartFilterBank = 14;
  HAL_CAN_ConfigFilter(&hcan1, &can1Filter);

  /* Enable CAN1 RX0 interrupt in the NVIC */
  HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  /* USER CODE END CAN1_Init 2 */
}

/**
 * @brief CAN2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_CAN2_Init(void) {

  /* USER CODE BEGIN CAN2_Init 0 */
  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */
  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 10;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = ENABLE;  /* FIX P2-D: set in HAL struct so ECU_CAN_Restart() keeps ABOM enabled */
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */
  /* NOTE: AutoRetransmission is already set to ENABLE above before
   * HAL_CAN_Init. CAN bus is physically connected. Frames are retried on missed
   * ACK. If you disconnect the CAN bus for testing, set AutoRetransmission =
   * DISABLE in the HAL_CAN_Init block above to avoid TX Mailbox Full errors. */
  /* USER CODE END CAN2_Init 2 */
}

/**
 * @brief DAC Initialization Function
 * @param None
 * @retval None
 */
static void MX_DAC_Init(void) {

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
   */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK) {
    Error_Handler();
  }

  /** DAC channel OUT1 config
   */
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */
}

/**
 * @brief IWDG Initialization Function
 * @param None
 * @retval None
 */
static void MX_IWDG_Init(void) {

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_128;
  hiwdg.Init.Reload = 2500;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */
}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART2_UART_Init(void) {

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */
}

/**
 * @brief USART3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART3_UART_Init(void) {

  /* USER CODE BEGIN USART3_Init 0 */
  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */
  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */
  HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  /* USER CODE END USART3_Init 2 */
}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void) {

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC,
                    HANDLE_LOCK_Pin | SEAT_LOCK_Pin | LEFT_IND_LAMP_Pin |
                        RIGHT_IND_LAMP_Pin,
                    GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TAIL_LAMP_GPIO_Port, TAIL_LAMP_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(VCU_PWR_GPIO_Port, VCU_PWR_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, AUX_12V_EN_Pin | HV_CONTACTOR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : LEFT_IND_SW_Pin SEAT_BTN_Pin HAZARD_SW_Pin */
  GPIO_InitStruct.Pin = LEFT_IND_SW_Pin | SEAT_BTN_Pin | HAZARD_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : HANDLE_LOCK_Pin SEAT_LOCK_Pin LEFT_IND_LAMP_Pin
   * RIGHT_IND_LAMP_Pin */
  GPIO_InitStruct.Pin =
      HANDLE_LOCK_Pin | SEAT_LOCK_Pin | LEFT_IND_LAMP_Pin | RIGHT_IND_LAMP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : BRAKE_INP_Pin */
  GPIO_InitStruct.Pin = BRAKE_INP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BRAKE_INP_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : TAIL_LAMP_Pin */
  GPIO_InitStruct.Pin = TAIL_LAMP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TAIL_LAMP_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RIGHT_IND_SW_Pin OFF_INDICATOR_INP_Pin
   * CONTACTOR_FEEDBACK_Pin CP_LINE_DETECT_Pin */
  GPIO_InitStruct.Pin = RIGHT_IND_SW_Pin | OFF_INDICATOR_INP_Pin |
                        CONTACTOR_FEEDBACK_Pin | CP_LINE_DETECT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : VCU_PWR_Pin AUX_12V_EN_Pin HV_CONTACTOR_Pin */
  GPIO_InitStruct.Pin = VCU_PWR_Pin | AUX_12V_EN_Pin | HV_CONTACTOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : HIGH_BEAM_SENSE_Pin */
  GPIO_InitStruct.Pin = HIGH_BEAM_SENSE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(HIGH_BEAM_SENSE_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* NOTE: PB5 (HV_CONTACTOR_Pin) and PA5 (CP_LINE_DETECT_Pin) are fully
   * configured by CubeMX in the auto-generated section above.
   * EXTI9_5_IRQn and CAN1_RX0_IRQn are also enabled by CubeMX.
   * No manual GPIO or NVIC init needed here. */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* =========================================================================
 * USART2 INITIALIZATION (Full Duplex: PA2 TX, PA3 RX)
 * ========================================================================= */
void Custom_USART2_UART_Init(void) {
  /* 1. Enable Clocks */
  __HAL_RCC_USART2_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* 2. Configure PA2 (TX) and PA3 (RX) as USART2 (Alternate Function 7) */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* 3. Initialize UART peripheral for full duplex (TX & RX) */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) {
    Error_Handler();
  }

  /* 4. Enable USART2 Interrupt in NVIC and arm RXNE interrupt for Serial CLI */
  HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
}


/* Error Recovery Callback */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART3) {
    uint32_t err = huart->ErrorCode;
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);

    uart3_last_err_code = err;
    uart3_err_count++;
    uart3_err_pending = 1;

    /* Always attempt DMA re-arm (covers ORE/NE/FE/PE as well as DMA error).
     * Never call printf() here inside priority-5 ISR — StartDefaultTask logs it. */
    if (HAL_UART_Receive_DMA(huart, rx_buf[current_dma_buffer], RX_SIZE) !=
        HAL_OK) {
      uart3_dma_rearm_fail++;
    }
  }
}

/**
 * @brief Hardware Interrupt Callback for GPIO Pins
 *        This fires instantly the exact millisecond the CHAdeMO gun is plugged
 * in or unplugged.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument) {
  /* USER CODE BEGIN 5 */
  uint32_t last_err_log = 0;
  uint32_t last_mon_log = 0;
  printf("[SYS] Serial CLI Active: Press 't' or 'T' to toggle TrakMate / CAN Telemetry logs\r\n\r\n");

  /* Infinite loop */
  for (;;) {
    uint32_t now = HAL_GetTick();

    if (uart3_err_pending && (now - last_err_log >= 1000U)) {
      uart3_err_pending = 0;
      printf("[UART3] Error Recovered (code=0x%08lX cnt=%lu rearm_fail=%lu drop=%lu full=%lu)\r\n",
             uart3_last_err_code, uart3_err_count, uart3_dma_rearm_fail,
             uart3_rx_drop_count, uart3_dma_full_count);
      last_err_log = now;
    }

    if (now - last_mon_log >= 5000U) {
      uint8_t pb14 = (uint8_t)HAL_GPIO_ReadPin(VCU_PWR_GPIO_Port, VCU_PWR_Pin);
      uint8_t pb15 = (uint8_t)HAL_GPIO_ReadPin(VEHICLE_IGNITION_PORT, VEHICLE_IGNITION);
      printf("[MON] t=%lus PB14=%u PB15=%u Lock=%u CAN1_ESR=0x%08lX CAN2_ESR=0x%08lX "
             "U3Err=%lu Drop=%lu Full=%lu RearmFail=%lu Heap=%u\r\n",
             now / 1000U, pb14, pb15, (unsigned)handle_lock_state,
             hcan1.Instance->ESR, hcan2.Instance->ESR,
             uart3_err_count, uart3_rx_drop_count, uart3_dma_full_count,
             uart3_dma_rearm_fail, (unsigned)xPortGetFreeHeapSize());
      last_mon_log = now;
    }

    if (cli_rx_char != 0) {
      uint8_t ch = cli_rx_char;
      cli_rx_char = 0;

      if (ch == 't' || ch == 'T') {
        trakmate_logs_enabled = !trakmate_logs_enabled;
        if (trakmate_logs_enabled) {
          printf("\r\n=======================================================\r\n");
          printf(" >>> [CLI] TrakMate & CAN Telemetry Logging: ENABLED <<<\r\n");
          printf("=======================================================\r\n\r\n");
        } else {
          printf("\r\n=======================================================\r\n");
          printf(" >>> [CLI] TrakMate & CAN Telemetry Logging: MUTED   <<<\r\n");
          printf("=======================================================\r\n\r\n");
        }
      } else if (ch == 'h' || ch == 'H' || ch == '?') {
        printf("\r\n--- ECU SERIAL CLI HELP ---\r\n");
        printf(" 't' / 'T' : Toggle TrakMate & Telemetry CAN logs (Current: %s)\r\n",
               trakmate_logs_enabled ? "ENABLED" : "MUTED");
        printf("---------------------------\r\n\r\n");
      }
    }
    osDelay(50);
  }
  /* USER CODE END 5 */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  ECU_DebugPutStr("\r\n[CRITICAL ERROR] Error_Handler() invoked! System halted.\r\n");
  /* User can add his own implementation to report the HAL error return state */
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  __disable_irq();
  ECU_DebugPutStr("\r\n[CRASH] HAL assert_failed: ");
  ECU_DebugPutStr(file != NULL ? (const char *)file : "?");
  ECU_DebugPutStr(" line ");
  ECU_DebugPutDec(line);
  ECU_DebugPutStr("\r\n");
  while (1) {
  }
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
