# Integrating the driver into an OpenBeken checkout

Three edits, no makefile change — `bouffalo.mk` already lists `src/driver` in
`COMPONENT_SRCDIRS`, so a new `.c` there is compiled automatically.

`install.sh` in this directory does all of it.

## 1. Copy the sources

```
src/drv_miotMCU.c  ->  <openbeken>/src/driver/drv_miotMCU.c
src/drv_miotMCU.h  ->  <openbeken>/src/driver/drv_miotMCU.h
```

## 2. Enable it for the platform

In `<openbeken>/src/obk_config.h`, inside the `#elif PLATFORM_BL602` block:

```c
#define ENABLE_DRIVER_MIOTMCU 1
```

## 3. Register it

In `<openbeken>/src/driver/drv_main.c`, add the include near the other driver
includes:

```c
#include "drv_miotMCU.h"
```

and this entry to the driver table. The aligned trailing comments are house
style — match them.

```c
#if ENABLE_DRIVER_MIOTMCU
	//drvdetail:{"name":"MiotMCU",
	//drvdetail:"title":"Xiaomi MIoT MCU",
	//drvdetail:"descr":"Implements the module (WiFi) half of the Xiaomi MIoT serial protocol - 115200 8N1, plain ASCII, CR terminated. The device MCU is the master and polls with get_down at about 5Hz; this driver answers it and bridges MIoT properties to OpenBeken channels.",
	//drvdetail:"requires":""}
	{ "MiotMCU",                             // Driver Name
	MiotMCU_Init,                            // Init
	MiotMCU_RunEverySecond,                  // onEverySecond
	NULL,                                    // appendInformationToHTTPIndexPage
	MiotMCU_RunFrame,                        // runQuickTick
	MiotMCU_Shutdown,                        // stopFunction
	MiotMCU_OnChannelChanged,                // onChannelChanged
	MiotMCU_OnHassDiscovery,                 // onHassDiscovery
	false,                                   // loaded
	},
#endif
```

## Bring-up on the device

```
SetFlag 26 1        # OBK_FLAG_USE_SECONDARY_UART -> /dev/ttyS1
                    # without this the driver fights the log console on ttyS0
reboot
startDriver MiotMCU
```

## Testing without hardware

OpenBeken can inject bytes as though they arrived on the UART, so the line
framer and the poll response can be exercised on any board — or in the Windows
simulator — with no feeder attached:

```
uartFakeHex 67 65 74 5F 64 6F 77 6E 0D      # "get_down\r"
```

Expect `down none` on the wire. Then:

```
miot_allowRaw 1
miot_action 3 1 1 1
uartFakeHex 67 65 74 5F 64 6F 77 6E 0D
```

Expect `down action 3 1 1 1`.
