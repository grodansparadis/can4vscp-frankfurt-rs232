# Changes in can4vscp-frankfurt-rs232

Every change that goes into a release is listed here, newest release first.
Add each change under **Unreleased** when it is made. When a release is
tagged, rename **Unreleased** to the version and date, and start a new
**Unreleased** section above it.

## Unreleased

- Fix the CAN id of frames sent from the host: the first id byte was shifted by 26 instead of 24, so the priority, hard coded bit and class bit 8 (id bits 24-28) were wrong on every frame
- Fix the swapped LISTEN and LOOPBACK commands of the binary (VSCP serial) protocol: LISTEN set loopback mode and LOOPBACK set listen only mode
- Refuse (NACK) CAN frames from the host unless the interface is in normal or loopback mode: a frame sent in listen only mode made the adapter stop answering until it was power cycled
- Fix the binary SET_FILTER and SET_MASK commands: the 32 bit value was cut to 8 bits, SET_MASK set a filter and always answered with an error for SET_FILTER, the size check could not reject anything, and the interface was always left in normal mode (now it returns to the mode it was in)
- Fix masks 0 and 1 being swapped (setMask and the ASCII MASK command)
- Persistent filters and masks were saved as the last received CAN id instead of the given value
- Writing the default EEPROM content only cleared the first filter and mask byte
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
