# Frankfurt RS-232

<img src="docs/images/frankfurt_rs232_4_small.png">

## Abstract

Frankfurt RS-232 interfaces serial RS-232 to the CAN4VSCP bus and is powered from the CAN4VSCP bus. It can be used with a USB to serial adapter free of charge so it can also be connected to host computers that does not have a RS-232 port. The Frankfurt RS-232 is designed to be mounted on a DIN rail or screwed on to a wall or used in an other installed fashion. This module is as our other modules designed to do its work behind the scenes. It is a powerful and reliable workhorse that does not need to be in the centre of the spotlights to do the work it is designed for.

It is important to note that Frankfurt RS-232 is not a general CAN interface. The CAN speed of the device is fixed to 125 kbps and the serial speed is fixed at 115200 baud 8N1. This is because the Frankfurt RS-232 is made for the CAN4VSCP bus and VSCP and therefore does not need the variable speeds. If you need a general CAN adapter please look at [Rusoku Technologies TouCan](https://www.rusoku.com/products) or other CAN <-> USB interfaces.

Frankfurt RS-232 have three working modes:

## Verbose mode
In this mode easy to remember and use text based commands can be issued to control the device. It is possible to find VSCP nodes on the connected CAN4VSCP bus, read and write registers and many other of the common functions needed to diagnose a CAN4VSCP system. The mode is created for users that need to check up on a CAN4VSCP network and get diagnostic information etc. It is possible to go to this mode from any of the other modes at any time and therefore get the most out of each modes available functionality.

## CAN4VSCP mode
This mode uses the efficient and secure VSCP serial protocol to talk to a host computer. Drivers for Windows and Linux is readably available and it is a turn key solution to connect any CAN4VSCP bus to a host. The driver follows the CANAL standard so both the VSCP Daemon and the VSCP Works programs can be used.

## SLCAN mode
The Swedish company Lawicel AB and Lars Wictorsson created a serial protocol for CAN adapters that since been a standard for such devices. The SLCAN mode of Frankfurt RS-232 support a limited set of commands from this standard so that the module can be connected to the Socketcan system available for Linux. Se the manual for the commands that are implemented. Also in this case the CAN speed is fixed at 125 kbps and the serial speed is fixed at 115200 kbps.


It is possible to have hundreds of Frankfurt RS-232 modules connected to a host computer where each in turn is connected to hundreds of nodes, thereby building very large and complex systems. Together with cards like Raspberry Pi, Beaglebone and others it is possible to have distributed control systems controlled over Ethernet and TCP/IP. 

<hr>

## Project files

### User manual
  * [User Manual](https://grodansparadis.github.io/can4vscp-frankfurt-rs232/#)

### Schematic, PCB, 3D files etc
  * [Schematics reversion B](docs/images/schema_rev_B.png)
 * Hardware design files is made in [KiCad](https://kicad.org) and can be found in the `kicad` directory. Valid from reversion C of the hardware.
   * Gerber files for PCB production can be found in the `gerber` directory (in the `kicad` folder).
 * Eagle schema and board files for reversion A, B and B can be found in the `eagle` directory. Only the KiCad version is actively updated.

 ### Firmware

 The firmware is developed in [MPLAB X IDE](https://www.microchip.com/mplab/mplab-x-ide) using the [XC8 compiler](https://www.microchip.com/mplab/compilers).

 It builds with XC8 v4.00 and the PIC18F-K_DFP (PIC18F26K80) or PIC18Fxxxx_DFP (PIC18F2580) device pack. The [vscp](https://github.com/grodansparadis/vscp) repository must be checked out next to this one, as `../vscp`. Configurations:

  * `relocated_26K80` and `relocated_2580`: release builds that start at 0x400, behind the bootloader.
  * `debug_26K80` and `debug_2580`: builds without the bootloader.

 To build from the command line, in `Frankfurt RS-232.X`: `make CONF=relocated_26K80 build`. The hex file is put in `dist/relocated_26K80/production`.

  * Binary release files is available [here](https://github.com/grodansparadis/can4vscp-frankfurt-rs232/releases)

### MDF - Module Description File(s)
No MDF is available for this module.

### Support
If you need support, please open an issue in the [GitHub repository](https://github.com/grodansparadis/can4vscp-frankfurt-rs232/issues).

### Buy a ready made modules
You can buy a ready made module from [Grodans Paradis](http://www.grodansparadis.com).

### Project related links
  * [VSCP project](https://www.vscp.org)
  * [VSCP Documentation site](https://docs.vscp.org/)
  * [VSCP Wiki](https://github.com/grodansparadis/vscp/wiki)


<hr>

This project is part of the <a href="http://www.vscp.org">VSCP (Very Simple Control Protocol) project</a>. 

<hr>

This project is licensed under the 
<a href="http://creativecommons.org/licenses/by-nc-sa/3.0/">Creative Commons open source license Attribution-NonCommercial-ShareAlike 3.0 Unported</a>. 
Other license options are available by contacting <a href="mailto:info@grodansparadis.com">Paradis of the Frog AB</a>

## Manual as PDF

The whole manual is available as a PDF:
[can4vscp-frankfurt-rs232.pdf](https://github.com/grodansparadis/can4vscp-frankfurt-rs232/releases/download/docs-latest/can4vscp-frankfurt-rs232.pdf) (latest, made from the docs on master).
Every release includes the PDF manual of its own version, made by the
**PDF manual** workflow; see [docs/tools/README.md](docs/tools/README.md).
