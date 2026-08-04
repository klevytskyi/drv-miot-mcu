#pragma once

void MiotMCU_Init();
void MiotMCU_RunFrame();
void MiotMCU_RunEverySecond();
void MiotMCU_Shutdown();
// Queues a CR-less "down ..." line, delivered on the MCU's next get_down poll
void MiotMCU_QueueDown(const char *s);
