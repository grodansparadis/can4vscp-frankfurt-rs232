/* ******************************************************************************
 * 	VSCP (Very Simple Control Protocol)
 * 	http://www.vscp.org
 *
 *  Frankfurt RS-232
 *  ================
 *
 *  Copyright (C)1995-2020 Ake Hedman, Grodans Paradis AB
 *                          http://www.grodansparadis.com
 *                          <akhe@grodansparadis.com>
 *
 *  This work is licensed under the Creative Common
 *  Attribution-NonCommercial-ShareAlike 3.0 Unported license. The full
 *  license is available in the top folder of this project (LICENSE) or here
 *  http://creativecommons.org/licenses/by-nc-sa/3.0/legalcode
 *  It is also available in a human readable form here
 *  http://creativecommons.org/licenses/by-nc-sa/3.0/
 *
 *	This file is part of VSCP - Very Simple Control Protocol
 *	http://www.vscp.org
 *
 * ******************************************************************************
 */

#ifndef FRANKFURT_RS232_MAIN_H
#define FRANKFURT_RS232_MAIN_H

#define	TRUE                            1
#define	FALSE                           0

#define	STATUS_LED_OFF                  0
#define	STATUS_LED_ON                   1
#define	STATUS_LED_VERY_SLOW_BLINK      2
#define	STATUS_LED_SLOW_BLINK           3
#define	STATUS_LED_NORMAL_BLINK         4
#define	STATUS_LED_FAST_BLINK           5
#define	STATUS_LED_VERY_FAST_BLINK      6


#define SIZE_SERIAL_INPUT_BUFFER        128u
#define SIZE_CAN_INPUT_FIFO             38      // Max total 512 bytes
                                                // (13* this value) is total memory
                                                // for buffer

// CAN frames in one multi frame to the host. A record is id (4), timestamp (4),
// dlc (1) and data (8). wrkbuf holds a full multi frame with timestamps.
#define MAX_MULTI_CANAL_FRAMES          5
#define MAX_CANAL_RECORD_SIZE           17

// Working modes
#define WORKING_MODE_VERBOSE            0
#define WORKING_MODE_VSCP_DRIVER        1
#define WORKING_MODE_SL_DRIVER          2
#define WORKING_MODE_VSCP_NODE          3

#define NUMERICAL_PRINTOUTMODE_HEX      TRUE
#define NUMERICAL_PRINTOUTMODE_DECIMAL  FALSE

// Default
#define DEFAULT_REGISTER_RW_TIMEOUT     20u // Reg r/w timeout

// Baudrate generator values for 40 MHz, BRGH = 1 and BRG16 = 1:
// baudrate = 40000000 / (4 * (value + 1))
#define BAUDRATE_9600                   1041 //    9597 baud, -0.03%
#define BAUDRATE_19200                  520  //   19194 baud, -0.03%
#define BAUDRATE_38400                  259  //   38462 baud, +0.16%
#define BAUDRATE_57600                  173  //   57471 baud, -0.22%
#define BAUDRATE_115200                 86   //  114943 baud, -0.22%
#define BAUDRATE_128000                 77   //  128205 baud, +0.16%
#define BAUDRATE_230400                 42   //  232558 baud, +0.94%
#define BAUDRATE_256000                 38   //  256410 baud, +0.16%
#define BAUDRATE_460800                 21   //  454545 baud, -1.36%
#define BAUDRATE_500000                 19   //  500000 baud, +0.00%
#define BAUDRATE_625000                 15   //  625000 baud, +0.00%
#define BAUDRATE_921600                 10   //  909091 baud, -1.36%
#define BAUDRATE_1000000                9    // 1000000 baud, +0.00%

#define SET_BAUDRATE_115200             0
#define SET_BAUDRATE_128000             1
#define SET_BAUDRATE_230400             2
#define SET_BAUDRATE_256000             3
#define SET_BAUDRATE_460800             4
#define SET_BAUDRATE_500000             5
#define SET_BAUDRATE_625000             6
#define SET_BAUDRATE_921600             7
#define SET_BAUDRATE_1000000            8
#define SET_BAUDRATE_9600               9
#define SET_BAUDRATE_19200              10
#define SET_BAUDRATE_38400              11
#define SET_BAUDRATE_57600              12
#define SET_BAUDRATE_MAX                13

//
// 10 MHz with PLL => 40 MHz
// 1:4 prescaler => 1.25 MHz ( 0.800 uS cycle )
// 1 ms == 1000 uS
// 65535 - 1250 = 64285 = 0xfb1d
//
// Timer2 use 156 and prescaler 1:8
//
#define TIMER0_RELOAD_VALUE             0xfb1d

// The adapter restarts if the main loop stands still this long (ms)
#define MAIN_LOOP_TIMEOUT               10000u
#define RESTART_MARK                    0xA55Au

// Most CAN messages the interrupt routine reads per millisecond. The shortest
// extended frame takes 0.5 ms at 125 kbps. In listen only mode a disturbed bus
// can give more, which must not take all the time from the main loop.
#define MAX_CAN_RX_PER_MS               2

// Our capabilities
#define OUR_CAPS_MAX_CANAL_FRAMES       1
#define OUR_CAPS_MAX_VSCP_FRAMES        1

// VSCP driver commands
#define VSCP_DRIVER_COMMAND_NOOP        0
#define VSCP_DRIVER_COMMAND_OPEN        1
#define VSCP_DRIVER_COMMAND_LISTEN      2
#define VSCP_DRIVER_COMMAND_LOOPBACK    3
#define VSCP_DRIVER_COMMAND_CLOSE       4
#define VSCP_DRIVER_COMMAND_SET_FILTER  5
#define VSCP_DRIVER_COMMAND_SET_MASK    6

// VSCP driver configuration
#define VSCP_DRIVER_CONFIG_NOOP         0
#define VSCP_DRIVER_CONFIG_MODE         1
#define VSCP_DRIVER_CONFIG_TIMESTAMP    2
#define VSCP_DRIVER_CONFIG_BAUDRATE     3

#define SLCAN_TIMESTAMP_NOT_USED        0
#define SLCAN_TIMESTAMP_USE             1

// I/f state to use on startup
#define STARTUP_IFMODE_CLOSE            0
#define STARTUP_IFMODE_OPEN             1
#define STARTUP_IFMODE_SILENT           2
#define STARTUP_IFMODE_LISTEN           3
#define STARTUP_IFMODE_LOOPBACK         4

// EEPROM Storage
#define MODULE_EEPROM_BOOTLOADER_FLAG   0x00	// Reserved for bootloader
                                                // != 00 is go bootloader
#define MODULE_EEPROM_INIT_BYTE1        0x01
#define MODULE_EEPROM_INIT_BYTE2        0x02
#define MODULE_EEPROM_STARTUP_MODE      0x03    // Working mode to start in
#define MODULE_EEPROM_RW_DELAY          0x04    // R/W Delay
#define MOUDLE_EEPROM_SLCAN_TIMESTAMP   0x05    // SLCAN timestamp
#define MOUDLE_EEPROM_PRINTOUT_IN_HEX   0x06    // HEX/DECIMAL  printout
#define MODULE_EEPROM_STARTUP_OPEN      0x07    // Close/Open/silent/listen/loopback
#define MODULE_EEPROM_SLCAN_TIMESTAMP   0x08    // True if timestamp should be sent
#define MODULE_EEPROM_RW_TIMEOUT        0x09    // Register/read/write timeout

// Filters 0-15
#define MODULE_EEPROM_FILTER0           0x20	// Filter 0 - 4 bytes
#define MODULE_EEPROM_FILTER1           0x24	// Filter 1 - 4 bytes
#define MODULE_EEPROM_FILTER2           0x28	// Filter 2 - 4 bytes
#define MODULE_EEPROM_FILTER3           0x2C	// Filter 3 - 4 bytes
#define MODULE_EEPROM_FILTER4           0x30	// Filter 4 - 4 bytes
#define MODULE_EEPROM_FILTER5           0x34	// Filter 5 - 4 bytes
#define MODULE_EEPROM_FILTER6           0x38	// Filter 6 - 4 bytes
#define MODULE_EEPROM_FILTER7           0x3C	// Filter 7 - 4 bytes
#define MODULE_EEPROM_FILTER8           0x40	// Filter 8 - 4 bytes
#define MODULE_EEPROM_FILTER9           0x44	// Filter 9 - 4 bytes
#define MODULE_EEPROM_FILTER10          0x48	// Filter 10 - 4 bytes
#define MODULE_EEPROM_FILTER11          0x4C	// Filter 11 - 4 bytes
#define MODULE_EEPROM_FILTER12          0x50	// Filter 12 - 4 bytes
#define MODULE_EEPROM_FILTER13          0x54	// Filter 13 - 4 bytes
#define MODULE_EEPROM_FILTER14          0x58	// Filter 14 - 4 bytes
#define MODULE_EEPROM_FILTER15          0x5C	// Filter 15 - 4 bytes

// Mask 0-1
#define MODULE_EEPROM_MASK0             0x60	// Mask 0 - 4 bytes
#define MODULE_EEPROM_MASK1             0x64	// Mask 1 - 4 bytes

#define MODULE_LOCAL_ECHO               0x65	// non zero == yes
#define MODULE_TIMESTAMP                0x66    // bon zero == yes

#define STR_ERR_ONLY_IF_OPEN    "-ERROR - Command only works if interface is open.\r\n"

// Function Prototypes
void checkCANBusState( void );
void doModeVerbose( void );
void doModeVscp( void );
void doModeSLCAN( void );
void doModeVscpNode();
void init( void );
void init_app_ram( void );
void init_app_eeprom( void );
uint32_t getTimestamp( void );

uint8_t calcCRC( uint8_t *p, uint8_t len );
void sendEscapedUartData( uint8_t c, uint8_t *pcrc );
void sendVSCPDriverErrorFrame( uint8_t errorcode );
void sendVSCPDriverAck( void );
void sendVSCPDriverNack( void );
BOOL readRegister( uint8_t nodeid,
                        uint8_t reg,
                        uint16_t timeout,
                        uint8_t *value);
BOOL readRegisterExtended( uint8_t nodeid,
                                uint16_t page,
                                uint8_t reg,
                                uint16_t timeout,
                                uint8_t *value );
BOOL writeRegister( uint8_t nodeid,
                        uint8_t reg,
                        uint16_t timeout,
                        uint8_t *value);
BOOL writeRegisterExtended(uint8_t nodeid,
                                uint16_t page,
                                uint8_t reg,
                                uint16_t timeout,
                                uint8_t *value );
void printBinary( uint8_t value );
BOOL receivePrintEventVerbose( void );
BOOL receiveSendEventCANAL( void );
BOOL receiveSendMultiEventCANAL(void);
BOOL receiveSendEventVSCP( void );
BOOL receiveSendEventSLCAN( void );
BOOL receiveVSCPModeCanalMsg( void );
BOOL receiveVSCPModeMultiCanalMsg(void);
BOOL sendVSCPModeCapabilities(void);
void sendVSCPDriverCommandReply( uint8_t cmdReplyCode, uint8_t cmdCode );
void printHelp( void );
void findNodes( void );
void printGUID( uint8_t nodeid );
void printMDF( uint8_t nodeid );
void printNodeFirmwareVersion( uint8_t nodeid );

void printStatistics( void );
void printErrors( void );

void vscp_restoreDefaults( void );
void printFirmwareVersion( void );
void printMode( void );

void setFilter( uint8_t nFilter, uint32_t filter, BOOL bPersistent );
void setMask( uint8_t maskno, uint32_t mask, BOOL bPersistent );
void changeBaudrate( uint8_t nBaud );

/*!
	Send Extended ID CAN frame
	@param id CAN extended ID for frame.
	@param size Number of databytes 0-8
	@param pData Pointer to databytes of frame.
	@return TRUE (!=0) on success, FALSE (==0) on failure.
*/
int8_t sendCANFrame( uint32_t id, uint8_t size, uint8_t *pData );

/*!
	Get extended ID CAN frame
	@param pid Pointer to CAN extended ID for frame.
	@param psize Pointer to number of databytes 0-8
	@param pData Pointer to databytes of frame.
	@return TRUE (!=0) on success, FALSE (==0) on failure.
*/
int8_t getCANFrame( uint32_t *pid, uint8_t *psize, uint8_t *pData );


/*!
    Get a VSCP frame frame
    @param pvscpclass Pointer to variable that will get VSCP class.
    @param pvscptype Pointer to variable which will get VSCP type.
    @param pNodeId Pointer to variable which will get nodeid.
        @param pPriority Pointer to variable which will get priority (0-7).
    @param pSize Pointer to variable that will get datasize.
    @param pData pointer to array that will get event data.
    @return TRUE on success.
 */
int8_t getVSCPFrame(uint16_t *pvscpclass,
                        uint8_t *pvscptype,
                        uint8_t *pNodeId,
                        uint8_t *pPriority,
                        uint8_t *pSize,
                        uint8_t *pData);

/*!
    Send a VSCP frame
    @param vscpclass VSCP class for event.
    @param vscptype VSCP type for event.
        @param nodeid Nodeid for originating node.
        @param priority Priority for event.
    @param size Size of data portion.
    @param pData Pointer to event data.
    @return TRUE on success.
 */
int8_t sendVSCPFrame(uint16_t vscpclass,
                        uint8_t vscptype,
                        uint8_t nodeid,
                        uint8_t priority,
                        uint8_t size,
                        uint8_t *pData);



#endif
