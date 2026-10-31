#ifndef RTOS_OBJECTS_H
#define RTOS_OBJECTS_H

#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_bit_defs.h"

// ====================================================
// QUEUES
// ====================================================
//
// displayQueue (depth 1, SensorData)
//     Producer: SensorTask   Consumer: DisplayTask
// alarmQueue   (depth 1, SensorData)
//     Producer: SensorTask   Consumer: AlarmTask
//     Depth 1 + xQueueOverwrite: consumers always see the NEWEST
//     reading; a slow consumer never builds up a backlog.
// modeQueue    (depth 1, DisplayMode)
//     Producer: InputTask    Consumer: DisplayTask
// encoderQueue (depth 8, int8_t direction +1/-1)
//     Producer: encoder ISR  Consumer: InputTask

extern QueueHandle_t displayQueue;
extern QueueHandle_t alarmQueue;
extern QueueHandle_t modeQueue;
extern QueueHandle_t encoderQueue;

// ====================================================
// SERIAL MUTEX - Part XI
// ====================================================
//
// Shared resource: the console (stdout over the UART).
// Competing tasks: all five tasks (SensorTask and MotionTask on
// core 0; InputTask, DisplayTask and AlarmTask on core 1) and app_main.
//
// ESP-IDF already locks stdout for each single printf() call, so one
// line can never be torn. What the library cannot do is keep SEVERAL
// calls together. serialMutex does that:
//   - serialPrintf() takes it for every line, and
//   - serialLock()/serialUnlock() hold it across a whole multi-line
//     report (SensorTask's measurement report), so no other task's
//     line can land in the middle of it.
//
// The mutex is RECURSIVE so serialPrintf() can be called while the
// same task already holds the lock. FreeRTOS priority inheritance
// still applies. Keep locked sections short: other tasks that want to
// print must wait while it is held.
//
// Always print through serialPrintf(), never printf() directly.

extern SemaphoreHandle_t serialMutex;

// ====================================================
// EVENT GROUP - Part X
// ====================================================
//
// EVENT_ACTIVE:
//     Producer: app_main (startup) / MotionTask
//     Consumers: DisplayTask / InputTask / AlarmTask
//     Set: system startup or motion detected
//     Clear: 15-second inactivity timeout (MotionTask)
//
// EVENT_MOTION:
//     Producer: MotionTask
//     Consumer: DisplayTask
//     Set: PIR rising edge
//     Clear: 15-second inactivity timeout (MotionTask)
//
// EVENT_ALARM:
//     Producer: AlarmTask (sets and clears)
//     Also cleared by: MotionTask on the inactivity timeout
//     Consumer: DisplayTask
//     Set: LOW_TEMPERATURE or HIGH_TEMPERATURE
//     Clear: NORMAL temperature or system inactive

#define EVENT_ACTIVE BIT0
#define EVENT_MOTION BIT1
#define EVENT_ALARM  BIT2

extern EventGroupHandle_t systemEvents;

// ====================================================
// TASK PRIORITIES - Part XII
// ====================================================
//
// Higher number = more urgent. Priority expresses how quickly a
// task must respond, NOT how "important" it is. Priorities only
// compete between tasks pinned to the SAME core:
//
//   Core 0: MotionTask (3) preempts SensorTask (2)
//   Core 1: InputTask (3) > AlarmTask (2) > DisplayTask (1)
//
// MotionTask  (3): tiny job every 100 ms; owns the inactivity timer
//                  and wake-up, must never wait behind sensor work.
// InputTask   (3): human input; encoder events must be consumed
//                  before the 8-slot encoderQueue overflows.
// SensorTask  (2): periodic, 2 s deadline; tolerates jitter but
//                  should still preempt screen drawing.
// AlarmTask   (2): runs briefly per sensor update; should preempt a
//                  screen redraw so alarm handling is prompt.
// DisplayTask (1): heaviest job (I2C redraw, tens of ms) and the
//                  least time-critical; lowest priority means it can
//                  never delay input or alarm handling.

#define PRIORITY_MOTION  3
#define PRIORITY_INPUT   3
#define PRIORITY_SENSOR  2
#define PRIORITY_ALARM   2
#define PRIORITY_DISPLAY 1

// ====================================================
// FUNCTIONS
// ====================================================

// Create every queue, the event group and the serial mutex.
// Returns false (after printing the reason) if any creation fails.
bool rtosObjectsCreate();

// printf() protected by serialMutex (one line at a time).
void serialPrintf(const char *format, ...);

// Hold the console across several serialPrintf() calls so they appear
// as one uninterrupted block. Every serialLock() must be matched by a
// serialUnlock() in the same task. Safe to nest.
void serialLock();
void serialUnlock();

static inline TickType_t ms_to_ticks(uint32_t ms)
{
    TickType_t ticks = pdMS_TO_TICKS(ms);

    return (ticks == 0) ? 1 : ticks;
}

#endif // RTOS_OBJECTS_H