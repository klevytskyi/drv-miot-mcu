#pragma once

// Self-contained: this header is pulled in from drv_main.c, which does not
// necessarily include new_common.h first, so do not rely on bool arriving
// from somewhere else.
#include <stdbool.h>

void MiotMCU_Init();
void MiotMCU_RunFrame();
void MiotMCU_RunEverySecond();
void MiotMCU_Shutdown();
// Write-back: HA (or anything else) changing a mapped channel reaches the MCU
void MiotMCU_OnChannelChanged(int ch, int val);
// The schedule is a string, so it cannot be a channel; it gets its own entity
void MiotMCU_OnHassDiscovery(const char *topic);
// Queues a CR-less "down ..." line, delivered on the MCU's next get_down poll.
// Returns false (and queues nothing) if the queue is full or the line is too
// long -- never silently truncates, since a shortened command is a different
// command.
bool MiotMCU_QueueDown(const char *s);
