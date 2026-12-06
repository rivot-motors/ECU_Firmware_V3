/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    stm32f4xx_it.c
 * @brief   Interrupt Service Routines.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_it.h"
#include "FreeRTOS.h"
#include "task.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ecu_types.h"
#include "ecu_can.h"
#include "ecu_uart.h"
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief Polled direct-register string print on USART2 (safe inside faults,
 *        assertions, and disabled-IRQ states where HAL_GetTick()/mutexes fail).
 */
void ECU_DebugPutStr(const char *s) {
  if (s == NULL || !(RCC->APB1ENR & RCC_APB1ENR_USART2EN)) {
    return;
  }
  while (*s != '\0') {
    uint32_t guard = 200000U;
    while (!(USART2->SR & USART_SR_TXE) && (--guard > 0U)) {
    }
    if (guard == 0U) {
      return;
    }
    USART2->DR = (uint32_t)(uint8_t)(*s++);
  }
  uint32_t tc_guard = 200000U;
  while (!(USART2->SR & USART_SR_TC) && (--tc_guard > 0U)) {
  }
}

/**
 * @brief Polled 32-bit hex print ("0xXXXXXXXX") on USART2 without libc/printf.
 */
void ECU_DebugPutHex32(uint32_t val) {
  static const char hex[] = "0123456789ABCDEF";
  char buf[11];
  buf[0] = '0';
  buf[1] = 'x';
  for (int i = 0; i < 8; i++) {
    buf[2 + i] = hex[(val >> ((7 - i) * 4)) & 0xFU];
  }
  buf[10] = '\0';
  ECU_DebugPutStr(buf);
}

/**
 * @brief Polled unsigned decimal print on USART2 without libc/printf.
 */
void ECU_DebugPutDec(uint32_t val) {
  char buf[11];
  int idx = 10;
  buf[idx] = '\0';
  do {
    buf[--idx] = (char)('0' + (val % 10U));
    val /= 10U;
  } while (val > 0U && idx > 0);
  ECU_DebugPutStr(&buf[idx]);
}

/**
 * @brief Direct-UART2 assertion reporter invoked by configASSERT().
 */
void ECU_AssertFailed(const char *file, int line) {
  ECU_DebugPutStr("\r\n[CRASH] FreeRTOS configASSERT FAILED: ");
  ECU_DebugPutStr(file != NULL ? file : "?");
  ECU_DebugPutStr(" line ");
  ECU_DebugPutDec((uint32_t)line);
  ECU_DebugPutStr("\r\n");
}

static void ECU_FaultDumpAndHalt(const char *fault_name) {
  uint32_t msp = __get_MSP();
  uint32_t psp = __get_PSP();

  ECU_DebugPutStr("\r\n[CRASH] ");
  ECU_DebugPutStr(fault_name);
  ECU_DebugPutStr("!\r\n[CRASH] CFSR=");
  ECU_DebugPutHex32(SCB->CFSR);
  ECU_DebugPutStr(" HFSR=");
  ECU_DebugPutHex32(SCB->HFSR);
  ECU_DebugPutStr(" SHCSR=");
  ECU_DebugPutHex32(SCB->SHCSR);
  ECU_DebugPutStr("\r\n[CRASH] MMFAR=");
  ECU_DebugPutHex32(SCB->MMFAR);
  ECU_DebugPutStr(" BFAR=");
  ECU_DebugPutHex32(SCB->BFAR);
  ECU_DebugPutStr(" RCC_CSR=");
  ECU_DebugPutHex32(RCC->CSR);
  ECU_DebugPutStr("\r\n[CRASH] MSP=");
  ECU_DebugPutHex32(msp);
  ECU_DebugPutStr(" PSP=");
  ECU_DebugPutHex32(psp);

  /* Dump stacked task LR & PC if PSP points to valid STM32F446 SRAM (128KB) */
  if (psp >= 0x20000000UL && psp <= 0x2001FFE0UL && ((psp & 3U) == 0U)) {
    const uint32_t *sf = (const uint32_t *)psp;
    ECU_DebugPutStr(" TaskLR=");
    ECU_DebugPutHex32(sf[5]);
    ECU_DebugPutStr(" TaskPC=");
    ECU_DebugPutHex32(sf[6]);
  }
  ECU_DebugPutStr("\r\n");
  while (1) {
  }
}

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart2;
/* USER CODE BEGIN EV */
extern osMessageQueueId_t uartRxQueue;

#define RX_SIZE 64
#define PING_PONG_COUNT 2
extern uint8_t rx_buf[PING_PONG_COUNT][RX_SIZE];
extern volatile uint8_t current_dma_buffer;

#define TX_BYTE_QUEUE_SIZE 8192
extern uint8_t tx_byte_queue[TX_BYTE_QUEUE_SIZE];
extern volatile uint16_t tx_byte_head;
extern volatile uint16_t tx_byte_tail;
extern volatile uint8_t tx_ongoing;
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */
  ECU_FaultDumpAndHalt((RCC->CIR & RCC_CIR_CSSF) ? "NMI (HSE Clock Loss)"
                                                 : "NMI");
  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1) {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  ECU_FaultDumpAndHalt("HardFault");
  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */
  ECU_FaultDumpAndHalt("MemManage Fault");
  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */
  ECU_FaultDumpAndHalt("BusFault");
  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */
  ECU_FaultDumpAndHalt("UsageFault");
  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
#if (INCLUDE_xTaskGetSchedulerState == 1 )
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
#endif /* INCLUDE_xTaskGetSchedulerState */
  xPortSysTickHandler();
#if (INCLUDE_xTaskGetSchedulerState == 1 )
  }
#endif /* INCLUDE_xTaskGetSchedulerState */
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles DMA1 stream1 global interrupt.
  */
void DMA1_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream1_IRQn 0 */

  /* USER CODE END DMA1_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart3_rx);
  /* USER CODE BEGIN DMA1_Stream1_IRQn 1 */

  /* USER CODE END DMA1_Stream1_IRQn 1 */
}

/**
  * @brief This function handles CAN1 RX0 interrupt.
  */
void CAN1_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */

  /* USER CODE END CAN1_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */

  /* USER CODE END CAN1_RX0_IRQn 1 */
}

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void)
{
  /* USER CODE BEGIN USART3_IRQn 0 */
  /* Handle IDLE line detection for DMA ping-pong reception */
  if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE)) {
    __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    HAL_UART_DMAStop(&huart3);

    uint16_t len = RX_SIZE - __HAL_DMA_GET_COUNTER(huart3.hdmarx);
    if (len == RX_SIZE) {
      uart3_dma_full_count++;
    }
    if (len > 0 && len <= RX_SIZE) {
      UartRxFrame_t frame;
      frame.length = len;
      memcpy(frame.data, rx_buf[current_dma_buffer], len);
      if (osMessageQueuePut(uartRxQueue, &frame, 0, 0) != osOK) {
        uart3_rx_drop_count++;
      }
    }
    current_dma_buffer ^= 1;
    if (HAL_UART_Receive_DMA(&huart3, rx_buf[current_dma_buffer], RX_SIZE) != HAL_OK) {
      uart3_dma_rearm_fail++;
    }
  }

  /* Handle TXE interrupt for CAN-to-UART circular buffer */
  if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TXE) != RESET &&
      __HAL_UART_GET_IT_SOURCE(&huart3, UART_IT_TXE) != RESET) {
    if (tx_byte_head != tx_byte_tail) {
      huart3.Instance->DR = tx_byte_queue[tx_byte_tail];
      tx_byte_tail = (tx_byte_tail + 1) % TX_BYTE_QUEUE_SIZE;
    } else {
      CLEAR_BIT(huart3.Instance->CR1, USART_CR1_TXEIE);
      tx_ongoing = 0;
    }
    /* Only return early if no UART error flag needs HAL_UART_IRQHandler */
    if (!(huart3.Instance->SR &
          (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE))) {
      return; /* Prevent HAL_UART_IRQHandler from disabling TXE! */
    }
  }
  /* USER CODE END USART3_IRQn 0 */
  HAL_UART_IRQHandler(&huart3);
  /* USER CODE BEGIN USART3_IRQn 1 */

  /* USER CODE END USART3_IRQn 1 */
}

/**
  * @brief This function handles CAN2 RX0 interrupt.
  */
void CAN2_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN2_RX0_IRQn 0 */

  /* USER CODE END CAN2_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan2);
  /* USER CODE BEGIN CAN2_RX0_IRQn 1 */

  /* USER CODE END CAN2_RX0_IRQn 1 */
}

/* USER CODE BEGIN 1 */
/**
  * @brief This function handles USART2 global interrupt for Serial CLI input.
  */
void USART2_IRQHandler(void)
{
  /* STM32F4 RM0390 §30.6.1: Read SR then DR atomically to clear RXNE, NE,
   * FE, PE, ORE flags in a single sequence.  We MUST NOT call
   * HAL_UART_IRQHandler() here — USART2 uses only blocking HAL_UART_Transmit
   * (no IT-mode Rx), so HAL_UART_IRQHandler would abort huart2.gState
   * mid-transmission on any EMI-triggered error flag, producing garbage on
   * the debug serial port the moment the 12V switched rail powers on. */
  uint32_t sr = huart2.Instance->SR;   /* latch status flags            */
  uint32_t dr = huart2.Instance->DR;   /* reading DR clears all flags   */
  if (sr & USART_SR_RXNE) {
    cli_rx_char = (uint8_t)(dr & 0xFF);
  }
  /* All error flags (ORE/NE/FE/PE) are already cleared by the DR read above */
}
/* USER CODE END 1 */
