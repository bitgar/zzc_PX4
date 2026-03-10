/**
 * @file uart.h
 *
 * UART bootloader definitions.
 */

#pragma once

extern void uart_cinit(void *config);
extern void uart_cfini(void);
extern int uart_cin(void);
extern void uart_cout(uint8_t *buf, unsigned len);
