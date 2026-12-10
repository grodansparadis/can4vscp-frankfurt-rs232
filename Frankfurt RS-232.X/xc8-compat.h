/* ******************************************************************************
 * xc8-compat.h
 *
 * Replacements for the parts of the PIC18 peripheral library (plib) and the
 * XC8 1.x C library this firmware uses. plib is not part of XC8 2.x and later.
 *
 * Only the configurations the firmware uses are supported:
 *   USART:  asynchronous, 8 bit, continuous receive, BRGH = 1, RX interrupt on
 *   Timer0: 16 bit, internal clock, prescaler 1:8, interrupt on
 *   Timer3: 16 bit read/write, Fosc/4, prescaler 1:1, no interrupt
 *
 * Supported devices: PIC18F2580 (USART) and PIC18F2xK80 (EUSART1).
 *
 * This file is part of the CAN4VSCP Frankfurt RS-232 firmware.
 * ******************************************************************************/

#ifndef XC8_COMPAT_H
#define XC8_COMPAT_H

#include <xc.h>
#include <stdint.h>

/* Types and values from the old headers */
#ifndef BOOL_DEFINED
#define BOOL_DEFINED
typedef unsigned char BOOL;
#endif
#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif

/* Old spellings of the XC8 built in macros */
#ifndef ClrWdt
#define ClrWdt() CLRWDT()
#endif
#ifndef Reset
#define Reset() RESET()
#endif

/* --------------------------------------------------------------------------
 * USART. The config argument is accepted for source compatibility and must
 * be the one configuration above; spbrg is the 16 bit baud rate generator
 * value for BRGH = 1, BRG16 = 1.
 */
#define USART_TX_INT_OFF  0x7f
#define USART_RX_INT_ON   0xff
#define USART_ASYNCH_MODE 0xfe
#define USART_EIGHT_BIT   0xfd
#define USART_CONT_RX     0xff
#define USART_BRGH_HIGH   0xff

void compat_usart_open(uint16_t spbrg);
void compat_usart_close(void);
uint8_t compat_usart_busy(void);
void compat_usart_putc(char c);
char compat_usart_read(void);
void compat_usart_puts(const char *s);

#define OpenUSART(config, spbrg)  compat_usart_open(spbrg)
#define Open1USART(config, spbrg) compat_usart_open(spbrg)
#define CloseUSART()              compat_usart_close()
#define Close1USART()             compat_usart_close()
#define BusyUSART()               compat_usart_busy()
#define Busy1USART()              compat_usart_busy()
#define putcUSART(c)              compat_usart_putc(c)
#define putc1USART(c)             compat_usart_putc(c)
#define ReadUSART()               compat_usart_read()
#define Read1USART()              compat_usart_read()
#define putsUSART(s)              compat_usart_puts(s)
#define puts1USART(s)             compat_usart_puts(s)

/* --------------------------------------------------------------------------
 * Timers
 */
#define TIMER_INT_ON      0xff
#define TIMER_INT_OFF     0x7f
#define T0_16BIT          0xbf
#define T0_SOURCE_INT     0xdf
#define T0_PS_1_8         0xf2
#define T3_SOURCE_INT     0xfd
#define T3_SOURCE_FOSC_4  0x3f
#define T3_PS_1_1         0xcf
#define T3_16BIT_RW       0xff
#define T3_SYNC_EXT_OFF   0xff

void compat_timer0_open(void);
void compat_timer0_write(uint16_t value);
uint16_t compat_timer0_read(void);
void compat_timer3_open(void);
uint16_t compat_timer3_read(void);
void compat_timer3_write(uint16_t value);

#define OpenTimer0(config)      compat_timer0_open()
#define WriteTimer0(value)      compat_timer0_write(value)
#define ReadTimer0()            compat_timer0_read()
#if defined(_18F2580)
#define OpenTimer3(config)      compat_timer3_open()
#else
#define OpenTimer3(config, gate) compat_timer3_open()
#endif
#define ReadTimer3()            compat_timer3_read()
#define WriteTimer3(value)      compat_timer3_write(value)

/* --------------------------------------------------------------------------
 * Data EEPROM
 */
uint8_t compat_eeprom_read(uint16_t addr);
void compat_eeprom_write(uint16_t addr, uint8_t value);

#undef eeprom_read
#undef eeprom_write
#define eeprom_read(addr)         compat_eeprom_read(addr)
#define eeprom_write(addr, value) compat_eeprom_write((addr), (value))

/* --------------------------------------------------------------------------
 * XC8 1.x C library extensions. Buffer first, like the old library:
 * itoa(buf, value, base) and ultoa(buf, value, base).
 */
char *compat_itoa(char *buf, int value, int base);
char *compat_ultoa(char *buf, unsigned long value, int base);
char *compat_stristr(const char *haystack, const char *needle);

#define itoa(buf, value, base)  compat_itoa((buf), (value), (base))
#define ultoa(buf, value, base) compat_ultoa((buf), (value), (base))
#define stristr(h, n)           compat_stristr((h), (n))

#endif /* XC8_COMPAT_H */
