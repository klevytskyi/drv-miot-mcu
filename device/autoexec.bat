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

// Nothing below yet. Property-to-channel mapping goes here once the driver
// parses `result` / `properties_changed` / `event_occured`. Each channel will
// need an explicit setChannelType -- ChType_Default is silently never
// published and never discovered.
//
// Do NOT add `waitFor MQTTState 1` until MQTT is actually configured; with no
// broker set it blocks forever and the rest of this file never runs.
