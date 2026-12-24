#include "uart.h"
#include <avr/io.h>

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

void uart_init(uint32_t baud)
{
    uint16_t ubrr = (uint16_t)((F_CPU + 4UL * baud) / (8UL * baud) - 1UL);
    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)ubrr;

    UCSR0A = (1 << U2X0);
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void uart_putc(char c)
{
    while (!(UCSR0A & (1 << UDRE0))) { }
    UDR0 = (uint8_t)c;
}

void uart_write(const char *buf, size_t len)
{
    if (buf == NULL) return;
    for (size_t i = 0; i < len; i++) {
        uart_putc(buf[i]);
    }
}

void uart_print(const char *str)
{
    if (str == NULL) return;
    while (*str) {
        uart_putc(*str++);
    }
}

bool uart_available(void)
{
    return (UCSR0A & (1 << RXC0)) != 0;
}

int uart_getc(void)
{
    if (!uart_available()) return -1;
    return UDR0;
}
