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

// 3/2 indicator light. READ ONLY for now -- the driver has no write-back yet,
// so a Toggle here would render in HA as a switch that silently does nothing.
// It becomes a real toggle once setting the channel emits
// "down set_properties 3 2 <value>".
linkMiotPropertyToChannel 3 2 7
setChannelType 7 ReadOnly
setChannelLabel 7 "Indicator Light"

// The MCU never volunteers a full state, it only answers what it is asked.
miot_pollInterval 10

// Actions have no channel representation yet and must be invoked by hand:
//   miot_action 3 1 1 <portions>   dispense N portions
//   miot_action 6 1 1 0            tare the scale
// They need onHassDiscovery to surface as HA buttons.
//
// Do NOT add `waitFor MQTTState 1` above the mappings: if the broker is ever
// unreachable it blocks forever and none of this file runs.
