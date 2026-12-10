# Changes in can4vscp-frankfurt-rs232

Every change that goes into a release is listed here, newest release first.
Add each change under **Unreleased** when it is made. When a release is
tagged, rename **Unreleased** to the version and date, and start a new
**Unreleased** section above it.

## Unreleased

- Documentation: troubleshooting for firmware updates, and how to replace a lost bootloader
- Documentation: removed docs/start.md, an old start page with broken links that was not in the menu
- Replaced dead links in the documentation. Removed the links to FrogShop, which is gone

## v1.2.1 - 2026-12-10

- Add a bootloader image for the PIC18F26K80 in pic18_bootloader/firmware. The bootloader now selects the 10 MHz crystal and RC0/RC1 as I/O on this chip, as the application does; before, it selected the internal oscillator. The image has not been tested on hardware
- A received CAN frame with a length code of 9-15 is read as eight data bytes. Before, up to 15 bytes were written to an eight byte buffer in the interrupt routine
- The free space of the receive fifo was reported one byte too large, so a frame could be stored incomplete and the frames after it were read wrong
- Change the CAN receive interrupt, which could leave messages in the receive buffers until they were full, turn off the CAN error interrupt, and read at most two messages per millisecond. Before, the adapter could stop answering in listen only mode with only one other node on the bus, as that node then repeats its frames without pause
- Restart the adapter if the main loop stands still for ten seconds. The start text then says "Restarted: the main loop had stopped" and shows the registers CANCON, CANSTAT, COMSTAT and the CAN interrupt flag and enable registers
- Timestamps are in microseconds. Before, they ran about 65 times too fast and started over every 65 seconds
- Baudrate change: wait until the answer is sent before the USART is closed. The last byte of the ACK was cut off, so the host never saw a complete ACK
- Use the 16 bit baudrate generator. All baudrates are now within 1.4%; before, 460800 gave 500000 baud, 921600 and 1000000 gave 833333 and 9600 gave 38462
- Fix a buffer overrun with timestamps on: five full CAN frames in one multi frame take 85 bytes, the buffer was 80
- Frames with timestamps sent one at a time (CANAL_TIMESTAMP) had a payload size that did not include the four timestamp bytes

## v1.2.0 - 2026-12-09

- Fix the CAN id of frames sent from the host: the first id byte was shifted by 26 instead of 24, so the priority, hard coded bit and class bit 8 (id bits 24-28) were wrong on every frame
- Fix the swapped LISTEN and LOOPBACK commands of the binary (VSCP serial) protocol: LISTEN set loopback mode and LOOPBACK set listen only mode
- Refuse (NACK) CAN frames from the host unless the interface is in normal or loopback mode: a frame sent in listen only mode made the adapter stop answering until it was power cycled
- Fix the binary SET_FILTER and SET_MASK commands: the 32 bit value was cut to 8 bits, SET_MASK set a filter and always answered with an error for SET_FILTER, the size check could not reject anything, and the interface was always left in normal mode (now it returns to the mode it was in)
- Fix masks 0 and 1 being swapped (setMask and the ASCII MASK command)
- Persistent filters and masks were saved as the last received CAN id instead of the given value
- Writing the default EEPROM content only cleared the first filter and mask byte
- Build with XC8 v4.00 (was XC8 1.21). The peripheral library (plib) is not part of newer XC8 versions: the USART, timer, data EEPROM and itoa/ultoa/stristr functions the firmware used are now in xc8-compat.c. The project uses PIC18F-K_DFP 1.15.303 and PIC18Fxxxx_DFP 1.7.171
- The interrupt routine is now at the high priority vector (0x408 behind the bootloader). Interrupt priorities are not enabled, so all interrupts go there; before, the routine was at the low priority vector and was reached by running through empty flash
- On the PIC18F2xK80 the ECAN receive flags are read from PIR5 (the PIC18F2580 has them in PIR3)
- Strings are sent without the terminating NUL byte that the peripheral library sent after each one
- Statistics printed in hex showed only the low 16 bits of the 32 bit counters
- The vscp-firmware folders are no longer on the include path: their old inttypes.h conflicts with the compiler's
- Corrected spelling in documentation, MDF and comments, the CAN4VSCP bus name and mailto links.
- Updated license to CERN (c841268)
- Added pictures from the website (150f319)
- Clean up (1355ceb)
- Fixed link to issues (00f7081)
- /home/akhe/development/VSCP/can4vscp-odessa/LICENSE (684989a)
- Cleaning up (03d4efa)
- Fixed broken links (fe57c87)
- Fixed link to latest schema (764e27e)
- Fixed link to manual (fe643cb)
- Driver links (5547000)
- Chamhed link to schema (1b7b06f)
- Fixed link to docs and release files (d9c7559)
- Fixed links to changed URL's (8519485)
- Updated docs to Markdown (docisfy) (71f4d80)
- Moved inages to docs folder (47285b1)
- Updated README to look like for other modules (d1feeeb)
- Removed old hydrogen project (d79632c)
- Converted schema to kicad (d88f099)
- Renamed files for new naming convention (d738922)
- Added raw copy for future manual update (c389fed)
- Updated project files (123e4a2)
- Moved wiki to docs for firther processing (6edd2a2)
- Updated copyright dates (eaa4495)
- Added image for group 'dialout' permission (a8f3bca)
- Fixed path to firmware file that changed earlier in history (e02ec0d)
- Updated instructions in firmware folder (f94aabe)

## v1.1.4 - 2019-10-09

- Fixed problem that prevented mode switching when in VSCP serial protocol mode. (6dcea48)
- Added an image folder (1fd2196)
- Fixed uart char write error (3786bf7)
- Fixed path changes that caused a show stopper (f627dd2)
- Changed copyright year (8b3ad1c)
- Changed bit time calculation link (4426327)
- RA4 set to input to prevent collision with VCAP circuits in PIC18F2580. Brown out raised to maximum (3V & 4.6V). Valuable input from Anders Forsgren, AJE Electronics AB. (f3dcd8e)
- Fixed environment (96c0519)
- Updated copyright info (044c73a)
- Adopted for PIC18F26K80. (c4be38b)
- Added ignores (ed34b53)
- Changed copyright info in headers so it is correct (fcc3a74)
- Updated readme and license (5ede958)
- Edit (4c67111)
- Edit (f7eed4e)
