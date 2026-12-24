#ifndef UART_H
#define UART_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void uart_init(uint32_t baud);
void uart_putc(char c);
void uart_write(const char *buf, size_t len);
void uart_print(const char *str);
bool uart_available(void);
int  uart_getc(void);

#ifdef __cplusplus
}
#endif

#endif
