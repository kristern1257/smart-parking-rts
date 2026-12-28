#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include "esp_timer.h"

// ============================================================================
// Hardware Configuration (ESP32-C3 DevKitM-1)
// ============================================================================
#define NUM_PARKING_BAYS 4

// Safe digital GPIOs on ESP32-C3 (avoiding UART/USB)
static const uint8_t BAY_BUTTON_PINS[NUM_PARKING_BAYS] = { 4, 5, 6, 7 };
static const uint8_t BAY_LED_PINS[NUM_PARKING_BAYS]    = { 0, 1, 3, 10 };

// I2C pins for 16x2 LCD Display (idle HIGH, safe for ESP32-C3 boot)
#define LCD_SDA_PIN 8
#define LCD_SCL_PIN 9
#define LCD_I2C_ADDR 0x27

// ============================================================================
// FreeRTOS Task Priorities (4 distinct application levels)
// ============================================================================
#define PRIO_SENSOR_TASK   4
#define PRIO_PARKING_TASK  3
#define PRIO_DISPLAY_TASK  2
#define PRIO_MONITOR_TASK  1

// Part 3 Communication Experiment Task Priorities
#define PRIO_COMM_SENDER   4
#define PRIO_COMM_LINK     3
#define PRIO_COMM_RECEIVER 2

// ============================================================================
// Task Periods & Deadlines (in milliseconds)
// ============================================================================
#define SENSOR_PERIOD_MS         20
#define DISPLAY_PERIOD_MS        50
#define MONITOR_PERIOD_MS        1000
#define CRITICAL_DEADLINE_MS     200.0

// Part 3 Communication Experiment Constants
#define COMM_TX_DELAY_MS         10
#define COMM_URGENT_DEADLINE_MS  20.0
#define COMM_WORKLOAD_COUNT      3

// ============================================================================
// Workload Parameters (Part 2: Only ONE parameter changes between Normal & Stress)
// ============================================================================
#define NORMAL_WORKLOAD_UNITS    5     // ~5 ms of CPU arithmetic per ParkingTask job
#define STRESS_WORKLOAD_UNITS    220   // ~220 ms of CPU arithmetic per ParkingTask job

// ============================================================================
// Data Structures
// ============================================================================

typedef struct {
  uint32_t jobId;
  uint8_t  bayIndex;       // 0..3
  bool     occupied;       // true = OCCUPIED, false = VACANT
  int64_t  releaseTimeUs;  // esp_timer_get_time() when event was detected/released
  bool     isSimulated;    // true if injected by automated test, false if physical button
} OccupancyEvent;

typedef struct {
  bool     bayOccupied[NUM_PARKING_BAYS];
  uint8_t  occupiedCount;
  uint8_t  availableCount;
  bool     isFull;
  uint32_t lastJobId;
  bool     hasPendingDisplay;
  bool     pendingIsCritical;   // true when last available bay just became occupied
  uint32_t pendingJobId;
  int64_t  pendingReleaseUs;
  int64_t  pendingStartUs;
} ParkingState;

typedef struct {
  uint32_t jobsObserved;
  uint32_t criticalJobsObserved;
  uint32_t deadlineMisses;
  double   maxResponseTimeMs;
  double   lastResponseTimeMs;
  double   lastStartDelayMs;
} TimingStats;

typedef enum {
  MODE_IDLE = 0,
  MODE_NORMAL,
  MODE_STRESS
} WorkloadMode;

typedef enum {
  COMM_ROUTINE = 0,
  COMM_URGENT  = 1
} CommMsgType;

typedef enum {
  POLICY_FIFO = 0,
  POLICY_URGENT_FIRST = 1
} CommPolicy;

typedef struct {
  uint32_t    msgId;
  CommMsgType type;
  int64_t     genTimeUs;
  int64_t     txStartTimeUs;
  int64_t     rxCompleteTimeUs;
} CommMessage;

typedef struct {
  CommPolicy policy;
  uint32_t   totalSent;
  uint32_t   totalDelivered;
  uint32_t   urgentMisses;
  uint32_t   deliveryOrder[COMM_WORKLOAD_COUNT];
  double     responseTimesMs[COMM_WORKLOAD_COUNT];
  CommMsgType msgTypes[COMM_WORKLOAD_COUNT];
  bool       completed;
} CommReport;

// Shared serial mutex helper
extern SemaphoreHandle_t g_serialMutex;
void safePrint(const char* fmt, ...);

#endif // CONFIG_H
