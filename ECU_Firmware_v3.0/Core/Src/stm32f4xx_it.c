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
  /* Direct USART2 register poll — safe inside a fault handler where the
   * FreeRTOS scheduler, HAL tick, and mutex subsystem may be dead.
   * printf() calls HAL_UART_Transmit which calls HAL_GetTick() which reads
   * uwTick — if SysTick is faulted this hangs forever inside the fault. */
  {
    const char *msg = "\r\n[CRASH] HardFault!\r\n";
    for (const char *p = msg; *p; p++) {
      while (!(USART2->SR & USART_SR_TXE));
      USART2->DR = (uint32_t)(*p);
    }
  }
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
    if (len > 0 && len <= RX_SIZE) {
      UartRxFrame_t frame;
      frame.length = len;
      memcpy(frame.data, rx_buf[current_dma_buffer], len);
      osMessageQueuePut(uartRxQueue, &frame, 0, 0);
    }
    current_dma_buffer ^= 1;
    HAL_UART_Receive_DMA(&huart3, rx_buf[current_dma_buffer], RX_SIZE);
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
    return; /* Prevent HAL_UART_IRQHandler from disabling TXE! */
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
