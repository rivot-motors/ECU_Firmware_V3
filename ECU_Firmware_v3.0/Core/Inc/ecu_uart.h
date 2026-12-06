/**
 ******************************************************************************
 * @file    ecu_uart.h
 * @brief   Header for UART Parsing Subsystem
 ******************************************************************************
 */
#ifndef ECU_UART_H
#define ECU_UART_H

#include "ecu_types.h"
#include <stddef.h>

/* Expose these functions so main.c can call them */
uint16_t calculate_checksum(uint8_t *buffer, size_t totalLength);
void parse_vcu_frame(uint8_t *buf, uint16_t len);
void UartRxTask(void *argument);
void send_to_vcu(uint8_t state, uint8_t task, uint8_t *payload, uint16_t payload_len);

/* Diagnostic counters for USART3 DMA/IRQ health (updated in ISR, read in tasks) */
extern volatile uint32_t uart3_err_count;
extern volatile uint32_t uart3_last_err_code;
extern volatile uint8_t uart3_err_pending;
extern volatile uint32_t uart3_dma_rearm_fail;
extern volatile uint32_t uart3_rx_drop_count;
extern volatile uint32_t uart3_dma_full_count;

#endif /* ECU_UART_H */
