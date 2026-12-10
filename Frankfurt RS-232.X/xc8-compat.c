/* ******************************************************************************
 * xc8-compat.c
 *
 * Replacements for the parts of the PIC18 peripheral library (plib) and the
 * XC8 1.x C library this firmware uses. See xc8-compat.h.
 *
 * This file is part of the CAN4VSCP Frankfurt RS-232 firmware.
 * ******************************************************************************/

#include "xc8-compat.h"
#include <ctype.h>
#include <string.h>

/* The PIC18F2580 has one USART, the K80 parts call it EUSART1 */
#if defined(_18F2580)
#define U_TXSTA      TXSTA
#define U_TXSTAbits  TXSTAbits
#define U_RCSTA      RCSTA
#define U_RCSTAbits  RCSTAbits
#define U_SPBRG      SPBRG
#define U_SPBRGH     SPBRGH
#define U_BAUDCON    BAUDCON
#define U_TXREG      TXREG
#define U_RCREG      RCREG
#define U_RCIE       PIE1bits.RCIE
#define U_TXIE       PIE1bits.TXIE
#else
#define U_TXSTA      TXSTA1
#define U_TXSTAbits  TXSTA1bits
#define U_RCSTA      RCSTA1
#define U_RCSTAbits  RCSTA1bits
#define U_SPBRG      SPBRG1
#define U_SPBRGH     SPBRGH1
#define U_BAUDCON    BAUDCON1
#define U_TXREG      TXREG1
#define U_RCREG      RCREG1
#define U_RCIE       PIE1bits.RC1IE
#define U_TXIE       PIE1bits.TX1IE
#endif

/* --------------------------------------------------------------------------
 * USART: asynchronous, 8 bit, continuous receive, BRGH = 1, BRG16 = 1,
 * receive interrupt on, transmit interrupt off.
 */

void compat_usart_open(uint16_t spbrg)
{
    U_TXSTA = 0;
    U_RCSTA = 0;
    U_BAUDCON = 0x08;            /* BRG16 = 1: 16 bit baud rate generator */

    U_TXSTAbits.BRGH = 1;
    U_RCSTAbits.CREN = 1;        /* Continuous receive */

    U_TXIE = 0;
    U_RCIE = 1;

    U_SPBRGH = (uint8_t)(spbrg >> 8);
    U_SPBRG = (uint8_t)spbrg;

    U_TXSTAbits.TXEN = 1;
    U_RCSTAbits.SPEN = 1;
}

void compat_usart_close(void)
{
    U_RCSTAbits.SPEN = 0;
    U_RCSTAbits.CREN = 0;
    U_TXSTAbits.TXEN = 0;
    U_RCIE = 0;
    U_TXIE = 0;
}

/* Busy while the transmit shift register is not empty (like plib) */
uint8_t compat_usart_busy(void)
{
    return U_TXSTAbits.TRMT ? 0 : 1;
}

void compat_usart_putc(char c)
{
    U_TXREG = (uint8_t)c;
}

char compat_usart_read(void)
{
    return (char)U_RCREG;
}

/* Unlike plib, the terminating NUL is not sent */
void compat_usart_puts(const char *s)
{
    while (*s) {
        while (compat_usart_busy());
        compat_usart_putc(*s++);
    }
}

/* --------------------------------------------------------------------------
 * Timer0: 16 bit, internal clock (Fosc/4), prescaler 1:8, interrupt on.
 */

void compat_timer0_open(void)
{
    T0CON = 0;
    T0CONbits.T08BIT = 0;        /* 16 bit */
    T0CONbits.T0CS = 0;          /* Fosc/4 */
    T0CONbits.PSA = 0;           /* Prescaler assigned */
    T0CONbits.T0PS = 0b010;      /* 1:8 */
    TMR0H = 0;
    TMR0L = 0;
    INTCONbits.TMR0IF = 0;
    INTCONbits.TMR0IE = 1;
    T0CONbits.TMR0ON = 1;
}

void compat_timer0_write(uint16_t value)
{
    TMR0H = (uint8_t)(value >> 8);   /* High byte is latched until TMR0L is written */
    TMR0L = (uint8_t)value;
}

uint16_t compat_timer0_read(void)
{
    uint8_t low = TMR0L;         /* Reading TMR0L latches TMR0H (16 bit mode) */
    return ((uint16_t)TMR0H << 8) | low;
}

/* --------------------------------------------------------------------------
 * Timer3: 16 bit read/write, Fosc/4, prescaler 1:1, no interrupt.
 */

void compat_timer3_open(void)
{
    T3CON = 0;
#if defined(_18F2580)
    T3CONbits.RD16 = 1;
    T3CONbits.TMR3CS = 0;        /* Fosc/4 */
#else
    T3GCON = 0;                  /* No gate */
    T3CONbits.RD16 = 1;
    T3CONbits.TMR3CS = 0b00;     /* Fosc/4 */
#endif
    T3CONbits.T3CKPS = 0b00;     /* 1:1 */
    TMR3H = 0;
    TMR3L = 0;
    PIR2bits.TMR3IF = 0;
    PIE2bits.TMR3IE = 0;
    T3CONbits.TMR3ON = 1;
}

uint16_t compat_timer3_read(void)
{
    uint8_t low = TMR3L;         /* Reading TMR3L latches TMR3H (RD16) */
    return ((uint16_t)TMR3H << 8) | low;
}

void compat_timer3_write(uint16_t value)
{
    TMR3H = (uint8_t)(value >> 8);
    TMR3L = (uint8_t)value;
}

/* --------------------------------------------------------------------------
 * Data EEPROM
 */

static void eeprom_select(uint16_t addr)
{
    while (EECON1bits.WR);       /* Wait for a write in progress */
    EEADR = (uint8_t)addr;
#if !defined(_18F2580)
    EEADRH = (uint8_t)(addr >> 8);
#endif
    EECON1bits.EEPGD = 0;        /* Data EEPROM */
    EECON1bits.CFGS = 0;
}

uint8_t compat_eeprom_read(uint16_t addr)
{
    eeprom_select(addr);
    EECON1bits.RD = 1;
    return EEDATA;
}

void compat_eeprom_write(uint16_t addr, uint8_t value)
{
    uint8_t gie;

    eeprom_select(addr);
    EEDATA = value;
    EECON1bits.WREN = 1;

    gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;          /* The unlock sequence must not be interrupted */
    EECON2 = 0x55;
    EECON2 = 0xAA;
    EECON1bits.WR = 1;
    INTCONbits.GIE = gie;

    /* Return when the byte is written, like the XC8 1.x eeprom_write():
       the firmware resets right after writing the bootloader flag, and a
       reset aborts a write in progress */
    while (EECON1bits.WR);
    EECON1bits.WREN = 0;
}

/* --------------------------------------------------------------------------
 * XC8 1.x library extensions
 */

static const char digits[] = "0123456789ABCDEF";

char *compat_ultoa(char *buf, unsigned long value, int base)
{
    char tmp[33];
    uint8_t n = 0;
    uint8_t i;

    if ((base < 2) || (base > 16)) {
        base = 10;
    }

    do {
        tmp[n++] = digits[value % (unsigned)base];
        value /= (unsigned)base;
    } while (value && (n < sizeof(tmp)));

    for (i = 0; i < n; i++) {
        buf[i] = tmp[n - 1 - i];
    }
    buf[n] = 0;
    return buf;
}

char *compat_itoa(char *buf, int value, int base)
{
    if ((value < 0) && (10 == base)) {
        buf[0] = '-';
        compat_ultoa(buf + 1, (unsigned long)(-(long)value), base);
        return buf;
    }
    /* Other bases show the bit pattern, as the old library did */
    return compat_ultoa(buf, (unsigned long)(unsigned int)value, base);
}

char *compat_stristr(const char *haystack, const char *needle)
{
    size_t len = strlen(needle);

    if (0 == len) {
        return (char *)haystack;
    }

    for (; *haystack; haystack++) {
        size_t i;
        for (i = 0; i < len; i++) {
            if (!haystack[i] ||
                (toupper((unsigned char)haystack[i]) != toupper((unsigned char)needle[i]))) {
                break;
            }
        }
        if (i == len) {
            return (char *)haystack;
        }
    }
    return NULL;
}
