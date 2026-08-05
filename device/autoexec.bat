// MOVA PF10 Pro (Dreame AFF155) - drv_miotMCU
//
// The module talks to the N32G435 over the Xiaomi MIoT serial protocol, but
// NOT on the BL602's default UART pins: Dreame routed the link to the module's
// GPIO1 (rx, pad 10) and GPIO12 (tx, pad 9). Those come from the SDK device
// tree's ttyS1 node, patched at build time -- see the drv-miot-mcu repo.
//
// Flag 26 (OBK_FLAG_USE_SECONDARY_UART) selects /dev/ttyS1 over /dev/ttyS0.
// Without it the driver would fight the log console on ttyS0 and never see a
// byte from the MCU.

clearIO
SetFlag 26 1

// NTP must run BEFORE the MIoT driver is useful for timekeeping. The MCU asks
// "time posix" and we answer from NTP; without it we reply 0 and the MCU keeps
// re-asking (observed: 6 times in 18 seconds). This is not cosmetic -- the
// feeder runs its own feeding schedules, so it needs a real clock.
startDriver NTP
ntp_timeZoneOfs 3

startDriver MiotMCU

// siid/piid -> channel. Semantics come from controlled captures, not from the
// published MIoT spec for mova.feeder.q2401, which is a stub: it declares
// siid 1/3/5/6 and defines almost no properties, while live traffic uses
// 2/3/4/8. See docs/protocol/device-map.md in the mova-pf10-pro repo.
//
// EVERY channel needs an explicit setChannelType. A channel left at the
// default type is silently never published AND never discovered, so it would
// simply not appear in Home Assistant.

// 2/1 device fault: 1 = normal, 2 = feeding, 4 = hopper empty
linkMiotPropertyToChannel 2 1 1
setChannelType 1 ReadOnly
setChannelLabel 1 "Status"

// 3/1 battery percent. The pack is 4S1P: 0% at 3.0 V, 56% at 4.0 V, 100% at 4.5 V
linkMiotPropertyToChannel 3 1 2
setChannelType 2 BatteryLevelPercent
setChannelLabel 2 "Battery"

// 3/5 portion size in grams (3/4 carries the same value in 0.1 g)
linkMiotPropertyToChannel 3 5 3
setChannelType 3 ReadOnly
setChannelLabel 3 "Portion Size"

// 4/1 bowl weight in grams, from the load cell
linkMiotPropertyToChannel 4 1 4
setChannelType 4 ReadOnly
setChannelLabel 4 "Bowl Weight"

// 4/3 feed counter since MCU boot
linkMiotPropertyToChannel 4 3 5
setChannelType 5 ReadOnly
setChannelLabel 5 "Feed Count"

// 5/2 portions dispensed on the last feed
linkMiotPropertyToChannel 5 2 6
setChannelType 6 ReadOnly
setChannelLabel 6 "Last Portions"

// 3/2 indicator light. The trailing 1 marks it writable, so changing the
// channel emits "down set_properties 3 2 <value>" and it works as a real
// switch in Home Assistant.
linkMiotPropertyToChannel 3 2 7 1 1
setChannelType 7 Toggle
setChannelLabel 7 "Indicator Light"

// The MCU never volunteers a full state, it only answers what it is asked.
miot_pollInterval 10

// Read the feeding schedule once at boot so the Home Assistant text entity
// shows the device's real state rather than sitting empty until someone asks.
//
// The schedule is a string, so it cannot be a channel (OpenBeken channels are
// ints). The driver gives it its own entity and its own MQTT topics:
//   state    <clientId>/schedule/get
//   command  cmnd/<clientId>/miot_scheduleSet
//
// Format: HH:MM,portions,days,enabled  separated by ';'  (days 255 = daily)
//
// TIMES ARE UTC. Confirmed by experiment: a schedule written as 20:12 fired at
// 20:12 real UTC while this module was configured for UTC+3. Convert local ->
// UTC before writing, or feeds land hours out.
miot_scheduleGet

// Actions. Writing the channel invokes the action with the written value, and
// the driver snaps the channel back to 0 afterwards -- CHANNEL_Set ignores a
// write that does not change the value, so without that reset "dispense 2"
// would work exactly once.
//
// Dispense N portions. Enum renders as a Home Assistant *select*, which is far
// clearer than a free-text box. The 0:Idle option matters: the driver snaps
// action channels back to 0 after firing, and without a label for 0 the select
// would sit in an invalid state between dispenses.
linkMiotActionToChannel 3 1 1 8
setChannelType 8 Enum
SetChannelEnum 8 0:Idle "1:1 portion" "2:2 portions" "3:3 portions" "4:4 portions" "5:5 portions" "6:6 portions"
setChannelLabel 8 "Dispense"

// Tare the scale: set channel 9 to 1.
linkMiotActionToChannel 6 1 1 9
setChannelType 9 Toggle
setChannelLabel 9 "Tare Scale"

// Do NOT add `waitFor MQTTState 1` above the mappings: if the broker is ever
// unreachable it blocks forever and none of this file runs.
