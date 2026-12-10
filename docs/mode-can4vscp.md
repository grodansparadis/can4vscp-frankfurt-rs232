# The CAN4VSCP mode

This mode export a [standard VSCP serial
interface](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_over_a_serial_channel_rs-232). The CAN4VSCP driver can be used to export this interface to a [CANAL interface](https://grodansparadis.github.io/vscp-doc-canal/#/) which in turn can be used by the [VSCP daemon](https://grodansparadis.github.io/vscp/#/), [VSCP Works](https://grodansparadis.github.io/vscp-works-qt/#/) and other software that can work with a CANAL interface.

An end user does not have to worry about any of this of course. He/she just use the [CAN4VSCP driver](https://github.com/grodansparadis/vscpl1drv-can4vscp) that is available both for Windows and Linux.


## Available commands for driver

  | Code | Command |
  |------|---------|
  | 0    | NOOP - No operation. |
  | 1    | Open connection to CAN4VSCP bus in normal mode. |
  | 2    | Open connection to CAN4VSCP bus in listen only mode. |
  | 3    | Open connection to CAN4VSCP bus in loopback mode. |
  | 4    | Close connection to CAN4VSCP bus. |
  | 5    | Set filter. One of fifteen. |
  | 6    | Set mask. One of two. |
  | 0    | NOOP - No operation. |
  | 1    | Open connection to CAN4VSCP bus in normal mode. |
  | 2    | Open connection to CAN4VSCP bus in listen only mode. |
  | 3    | Open connection to CAN4VSCP bus in loopback mode. |
  | 4    | Close connection to CAN4VSCP bus. |
  | 5    | Set filter. One of fifteen. |
  | 6    | Set mask. One of two. |

For all of the above a command reply frame (op=254) is replied from the node with a 0 (==OK) as payload if the operation was carried out.

### NOOP

The payload has the following content.

| pos | content |
|-----|---------|
| 0   | Command code = 0 |

### Open

The payload has the following content.

| pos | content |
|-----|---------|
| 0   | Command code = 1 |

### Listen

The payload has the following content.

| pos | content |
|-----|---------|
| 0   | Command code = 2 |

**With only one other node on the bus**, nothing acknowledges its frames while the adapter is in listen only mode, so the node sends the same frame again and again. This is how CAN works, not a fault in the node. The adapter passes the copies on to the host (about 470 frames per second at 115200 baud in a test). Some frames can be lost and some commands can go unanswered meanwhile, so send a command again if there is no answer. With two or more other nodes that are not in listen only mode this does not happen, as they acknowledge each other.

### Loopback

The payload has the following content.

| pos | content |
|-----|---------|
| 0   | Command code = 3 |

### Close

The payload has the following content.

| pos | content |
|-----|---------|
| 0   | Command code = 4 |

### Set filter

The payload has the following content.

| pos | content |
|-----|---------|
| 0   | Command code = 5 |
| 1   | Filter number to set 0-15 |
| 2-5 | 32-bit filter MSB first |
| 6   | Nonzero if filter should be stored persistently |

### Set mask

The payload has the following content.

| pos | content |
|-----|---------|
| 0   | Command code = 6 |
| 1   | Mask number to set 0-1 |
| 2-5 | 32-bit mask MSB first |
| 6   | Nonzero if mask should be stored persistently |

## Available configuration settings for driver

Settings have an op-code in byte zero of the payload and can use the rest of the payload, up to the size it needs for

  | Code | Payload size | Command
  ------|--------------|-----------------------------------------------------
  0     | x            | NOOP - No operation.
  1     | 2            | Set mode. The change is persistent.
  2     | 2            | Enable disable timestamp. The change is persistent.
  3     | 2            | Set baudrate. NOT persistent

### NOOP

No operation. Nothing happens other than that an ACK is returned.

### Set mode

Set the mode of the device. Second byte of the payload contains the
requested mode. The change is persistent.

| Mode | Description               |
|------|---------------------------|
| 0    | Verbose.                  |
| 1    | CAN4VSCP (this mode).     |
| 2    | SLCAN.                    |
| 3    | VSCP serial node.         |

### Enable/disable timestamp

Enable or disable timestamp. Set payload byte 2 to zero to disable or to non zero to enable. The change is persistent. The timestamp is in microseconds since the module started and wraps after 71 minutes. It is taken when the frame is sent to the host.

### Set baudrate

With this setting you can temporarily change the baudrate of the serial line. Restarting the module makes it go back to the default baudrate 115200 baud again. The following settings are available

| Baudrate | Code | Actual rate | Error |
| --- | --- | --- | --- |
| 115200 | 0 | 114943 | -0.22% |
| 128000 | 1 | 128205 | +0.16% |
| 230400 | 2 | 232558 | +0.94% |
| 256000 | 3 | 256410 | +0.16% |
| 460800 | 4 | 454545 | -1.36% |
| 500000 | 5 | 500000 | 0% |
| 625000 | 6 | 625000 | 0% |
| 921600 | 7 | 909091 | -1.36% |
| 1000000 | 8 | 1000000 | 0% |
| 9600 | 9 | 9597 | -0.03% |
| 19200 | 10 | 19194 | -0.03% |
| 38400 | 11 | 38462 | +0.16% |
| 57600 | 12 | 57471 | -0.22% |

The table is for firmware after v1.2.0. In v1.2.0 and earlier the codes for 460800, 921600, 1000000 and 9600 gave other baudrates (500000, 833333, 833333 and 38462). On Linux with a CH340 USB adapter, 9600 to 57600, 115200, 230400, 460800 and 500000 work. 921600 and 1000000 do not: bytes are corrupted. 128000, 256000 and 625000 have not been tested.

[filename](./bottom-copyright.md ':include')
