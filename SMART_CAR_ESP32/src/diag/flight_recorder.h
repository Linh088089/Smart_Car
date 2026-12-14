/* ESP32 flight recorder (DIAGNOSTIC ONLY). Single writer: Arduino loopTask. No control decision reads it. */
#pragma once
#include <Arduino.h>
#include "diag/flight_recorder_core.h"

void FlightRecorder_Rec(uint8_t id, uint8_t a, uint16_t b, uint32_t c, uint32_t d);
void FlightRecorder_RecStr(uint8_t id, uint8_t a, const char* s, uint32_t d);
void FlightRecorder_NoteTx(uint8_t id, uint8_t err, uint8_t dir, uint8_t duty, uint32_t alerts);
void FlightRecorder_NoteWsRx(uint32_t rx_ms);
uint32_t FlightRecorder_WsAgeMs(void);
void FlightRecorder_LoopBegin(void);
void FlightRecorder_LoopEnd(void);
void FlightRecorder_Func(uint8_t fn, uint32_t t0_us);
void FlightRecorder_Trigger(uint8_t kind);
void FlightRecorder_Poll(uint32_t now_ms);
void FlightRecorder_PrintSummary(void);
#define FR_T0() const uint32_t _fr_t0 = micros()
#define FR_T1(fn) FlightRecorder_Func((fn), _fr_t0)
