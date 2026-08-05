#pragma once

void MiotMCU_Init();
void MiotMCU_RunFrame();
void MiotMCU_RunEverySecond();
void MiotMCU_Shutdown();
// Write-back: HA (or anything else) changing a mapped channel reaches the MCU
void MiotMCU_OnChannelChanged(int ch, int val);
// The schedule is a string, so it cannot be a channel; it gets its own entity
void MiotMCU_OnHassDiscovery(const char *topic);
// Queues a CR-less "down ..." line, delivered on the MCU's next get_down poll
void MiotMCU_QueueDown(const char *s);
