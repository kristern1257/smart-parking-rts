#include "parking_system.h"
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

static LiquidCrystal_I2C g_lcd(LCD_I2C_ADDR, 16, 2);

// ============================================================================
// Internal RTOS Handles & Shared State
// ============================================================================
static QueueHandle_t     g_occupancyQueue = NULL;
static QueueHandle_t     g_simCmdQueue    = NULL;
static SemaphoreHandle_t g_stateMutex     = NULL;

static TaskHandle_t g_sensorTaskHandle  = NULL;
static TaskHandle_t g_parkingTaskHandle = NULL;
static TaskHandle_t g_displayTaskHandle = NULL;
static TaskHandle_t g_monitorTaskHandle = NULL;

static ParkingState g_parkingState;
static TimingStats  g_timingStats;

static volatile WorkloadMode g_workloadMode  = MODE_NORMAL;
static volatile uint32_t     g_workloadUnits = NORMAL_WORKLOAD_UNITS;
static volatile bool         g_verboseDisplay = false;
static volatile bool         g_monitorQuiet   = false;

// Calibrated iterations per ~1 ms of pure CPU arithmetic on this board/sim
static uint32_t g_itersPerMs = 20000;
static volatile uint32_t g_cpuSink = 0;

// Unique Job ID counter
static uint32_t g_nextJobId = 0;

// Preemption demo state
static volatile bool    g_preemptDemoRequested = false;
static volatile bool    g_preemptDemoRunning   = false;
static volatile bool    g_preemptCaptured      = false;
static volatile int64_t g_preemptMonStartUs    = 0;
static volatile int64_t g_preemptSenStartUs    = 0;
static volatile int64_t g_preemptSenFinishUs   = 0;
static volatile int64_t g_preemptMonFinishUs   = 0;

typedef struct {
  uint8_t bayIndex;
  bool    targetOccupied;
  bool    hasTarget;
} SimBayCmd;

// ============================================================================
// CPU Workload Helpers (Actual Computation, NO vTaskDelay)
// ============================================================================

static void runRawCpuIterations(uint32_t iterations) {
  uint32_t acc = 0x12345678u;
  for (uint32_t i = 0; i < iterations; i++) {
    acc = (acc * 1664525u + 1013904223u) ^ (i << 3);
  }
  g_cpuSink = acc;
}

static void calibrateCpuWorkload() {
  const uint32_t testIters = 100000u;
  int64_t t0 = esp_timer_get_time();
  runRawCpuIterations(testIters);
  int64_t elapsedUs = esp_timer_get_time() - t0;
  if (elapsedUs < 100) {
    elapsedUs = 100;
  }
  // iterations per 1000 us (1 ms)
  uint64_t perMs = ((uint64_t)testIters * 1000ULL) / (uint64_t)elapsedUs;
  if (perMs < 500) perMs = 500;
  g_itersPerMs = (uint32_t)perMs;
  safePrint("[CAL] CPU workload calibrated: %lu iters/ms (100k iters took %.2f ms)\n",
            (unsigned long)g_itersPerMs, elapsedUs / 1000.0);
}

static void runCpuWorkload(uint32_t units) {
  if (units == 0) return;
  uint64_t totalIters = (uint64_t)units * (uint64_t)g_itersPerMs;
  if (totalIters > 0xFFFFFFFFULL) {
    totalIters = 0xFFFFFFFFULL;
  }
  runRawCpuIterations((uint32_t)totalIters);
}

// ============================================================================
// Application Tasks (Part 1 & Part 2)
// ============================================================================

// Task 1: SensorTask (Priority 4, Periodic 20 ms)
static void SensorTask(void* pvParameters) {
  (void)pvParameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t periodTicks = pdMS_TO_TICKS(SENSOR_PERIOD_MS);

  bool lastStableBtn[NUM_PARKING_BAYS];
  bool lastRawBtn[NUM_PARKING_BAYS];
  uint8_t stableCount[NUM_PARKING_BAYS];

  for (int i = 0; i < NUM_PARKING_BAYS; i++) {
    bool raw = (digitalRead(BAY_BUTTON_PINS[i]) == LOW);
    lastStableBtn[i] = raw;
    lastRawBtn[i]    = raw;
    stableCount[i]   = 0;
  }

  for (;;) {
    vTaskDelayUntil(&lastWakeTime, periodTicks);

    // Preemption demonstration hook: if MonitorTask (Pri 1) is mid-computation,
    // SensorTask (Pri 4) has just preempted it!
    if (g_preemptDemoRunning && !g_preemptCaptured) {
      int64_t sStart = esp_timer_get_time();
      g_preemptSenStartUs = sStart;
      // Do brief real sensor work
      runCpuWorkload(1);
      int64_t sFinish = esp_timer_get_time();
      g_preemptSenFinishUs = sFinish;
      g_preemptCaptured = true;
      safePrint("[PREEMPT-DEMO] SensorTask (Pri %d) PREEMPTED MonitorTask (Pri %d) | start=%.3f ms | finish=%.3f ms\n",
                PRIO_SENSOR_TASK, PRIO_MONITOR_TASK, sStart / 1000.0, sFinish / 1000.0);
    }

    // 1. Poll physical push buttons (debounced falling edge -> toggle occupancy)
    for (uint8_t i = 0; i < NUM_PARKING_BAYS; i++) {
      bool rawPressed = (digitalRead(BAY_BUTTON_PINS[i]) == LOW);
      if (rawPressed == lastRawBtn[i]) {
        if (stableCount[i] < 2) {
          stableCount[i]++;
        }
      } else {
        stableCount[i] = 0;
        lastRawBtn[i] = rawPressed;
      }

      if (stableCount[i] >= 1 && rawPressed != lastStableBtn[i]) {
        lastStableBtn[i] = rawPressed;
        if (rawPressed) {
          // Button pressed -> toggle bay occupancy
          bool newOcc = false;
          if (xSemaphoreTake(g_stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            newOcc = !g_parkingState.bayOccupied[i];
            xSemaphoreGive(g_stateMutex);
          }

          OccupancyEvent evt;
          evt.jobId         = ++g_nextJobId;
          evt.bayIndex      = i;
          evt.occupied      = newOcc;
          evt.releaseTimeUs = esp_timer_get_time();
          evt.isSimulated   = false;

          if (xQueueSend(g_occupancyQueue, &evt, 0) != pdTRUE) {
            safePrint("[WARN] Occupancy queue full! Dropped Job #%lu\n", (unsigned long)evt.jobId);
          }
        }
      }
    }

    // 2. Check if an automated test injected a bay event for this 20 ms tick
    SimBayCmd simCmd;
    if (xQueueReceive(g_simCmdQueue, &simCmd, 0) == pdTRUE) {
      if (simCmd.bayIndex < NUM_PARKING_BAYS) {
        bool newOcc = simCmd.targetOccupied;
        if (!simCmd.hasTarget && xSemaphoreTake(g_stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
          newOcc = !g_parkingState.bayOccupied[simCmd.bayIndex];
          xSemaphoreGive(g_stateMutex);
        }

        OccupancyEvent evt;
        evt.jobId         = ++g_nextJobId;
        evt.bayIndex      = simCmd.bayIndex;
        evt.occupied      = newOcc;
        evt.releaseTimeUs = esp_timer_get_time();
        evt.isSimulated   = true;

        if (xQueueSend(g_occupancyQueue, &evt, 0) != pdTRUE) {
          safePrint("[WARN] Occupancy queue full! Dropped Sim Job #%lu\n", (unsigned long)evt.jobId);
        }
      }
    }
  }
}

// Task 2: ParkingTask (Priority 3, Event-Driven via FreeRTOS Queue)
static void ParkingTask(void* pvParameters) {
  (void)pvParameters;
  OccupancyEvent evt;

  for (;;) {
    if (xQueueReceive(g_occupancyQueue, &evt, portMAX_DELAY) == pdTRUE) {
      int64_t startUs = esp_timer_get_time();

      // Controlled CPU computation (only g_workloadUnits changes between Normal & Stress)
      uint32_t units = g_workloadUnits;
      runCpuWorkload(units);

      bool isCritical = false;
      uint8_t occCount = 0;
      uint8_t availCount = 0;
      bool fullNow = false;

      if (xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
        bool wasFull = g_parkingState.isFull;
        g_parkingState.bayOccupied[evt.bayIndex] = evt.occupied;

        occCount = 0;
        for (int i = 0; i < NUM_PARKING_BAYS; i++) {
          if (g_parkingState.bayOccupied[i]) {
            occCount++;
          }
        }
        availCount = NUM_PARKING_BAYS - occCount;
        fullNow    = (occCount == NUM_PARKING_BAYS);
        isCritical = (!wasFull && fullNow);

        g_parkingState.occupiedCount     = occCount;
        g_parkingState.availableCount    = availCount;
        g_parkingState.isFull            = fullNow;
        g_parkingState.lastJobId         = evt.jobId;
        g_parkingState.hasPendingDisplay = true;
        g_parkingState.pendingIsCritical = isCritical;
        g_parkingState.pendingJobId      = evt.jobId;
        g_parkingState.pendingReleaseUs  = evt.releaseTimeUs;
        g_parkingState.pendingStartUs    = startUs;

        xSemaphoreGive(g_stateMutex);
      }

      safePrint("[JOB #%lu] Bay %u -> %s | Occ=%u/%u | StartDelay=%.3f ms | WorkUnits=%lu\n",
                (unsigned long)evt.jobId,
                evt.bayIndex + 1,
                evt.occupied ? "OCCUPIED" : "VACANT",
                occCount,
                NUM_PARKING_BAYS,
                (startUs - evt.releaseTimeUs) / 1000.0,
                (unsigned long)units);
    }
  }
}

// Task 3: DisplayTask (Priority 2, Periodic 50 ms)
static void DisplayTask(void* pvParameters) {
  (void)pvParameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t periodTicks = pdMS_TO_TICKS(DISPLAY_PERIOD_MS);
  uint32_t cycleCount = 0;

  for (;;) {
    vTaskDelayUntil(&lastWakeTime, periodTicks);
    cycleCount++;

    ParkingState snap;
    bool printNow = false;

    if (xSemaphoreTake(g_stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      snap = g_parkingState;
      if (g_parkingState.hasPendingDisplay) {
        g_parkingState.hasPendingDisplay = false;
        printNow = true;
      }
      xSemaphoreGive(g_stateMutex);
    } else {
      continue;
    }

    // Update 4 bay indicator LEDs (ON = OCCUPIED, OFF = VACANT)
    for (int i = 0; i < NUM_PARKING_BAYS; i++) {
      digitalWrite(BAY_LED_PINS[i], snap.bayOccupied[i] ? HIGH : LOW);
    }

    // Print on pending state update, verbose mode, or every 20 cycles (1000 ms)
    bool periodicHeartbeat = (g_verboseDisplay || (cycleCount % 20 == 0 && !g_monitorQuiet));

    if (printNow || periodicHeartbeat) {
      const char* statusStr = snap.isFull ? "FULL" : "AVAILABLE";

      // Update 16x2 I2C LCD when state changes (or on first cycle)
      if (printNow || cycleCount == 1) {
        char line1[17];
        char line2[17];
        if (snap.isFull) {
          snprintf(line1, sizeof(line1), "PARKING: FULL   ");
        } else {
          snprintf(line1, sizeof(line1), "AVAILABLE: %u    ", snap.availableCount);
        }
        snprintf(line2, sizeof(line2), "BAYS: [%c %c %c %c] ",
                 snap.bayOccupied[0] ? '1' : '.',
                 snap.bayOccupied[1] ? '2' : '.',
                 snap.bayOccupied[2] ? '3' : '.',
                 snap.bayOccupied[3] ? '4' : '.');
        g_lcd.setCursor(0, 0);
        g_lcd.print(line1);
        g_lcd.setCursor(0, 1);
        g_lcd.print(line2);
      }

      safePrint("[DISPLAY T=%.3f ms] Status: %s (Occupied: %u, Available: %u) [Bays: %c %c %c %c]\n",
                esp_timer_get_time() / 1000.0,
                statusStr,
                snap.occupiedCount,
                snap.availableCount,
                snap.bayOccupied[0] ? '1' : '.',
                snap.bayOccupied[1] ? '2' : '.',
                snap.bayOccupied[2] ? '3' : '.',
                snap.bayOccupied[3] ? '4' : '.');

      if (printNow) {
        int64_t finishUs = esp_timer_get_time();
        double releaseMs    = snap.pendingReleaseUs / 1000.0;
        double startMs      = snap.pendingStartUs / 1000.0;
        double finishMs     = finishUs / 1000.0;
        double startDelayMs = (snap.pendingStartUs - snap.pendingReleaseUs) / 1000.0;
        double respTimeMs   = (finishUs - snap.pendingReleaseUs) / 1000.0;
        bool   missed       = (respTimeMs > CRITICAL_DEADLINE_MS);

        if (xSemaphoreTake(g_stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
          g_timingStats.jobsObserved++;
          g_timingStats.lastResponseTimeMs = respTimeMs;
          g_timingStats.lastStartDelayMs   = startDelayMs;
          if (respTimeMs > g_timingStats.maxResponseTimeMs) {
            g_timingStats.maxResponseTimeMs = respTimeMs;
          }
          if (snap.pendingIsCritical) {
            g_timingStats.criticalJobsObserved++;
            if (missed) {
              g_timingStats.deadlineMisses++;
            }
          }
          xSemaphoreGive(g_stateMutex);
        }

        safePrint("[TIMING Job #%lu%s] Rel=%.3f ms | Start=%.3f ms | Fin=%.3f ms | StartDelay=%.3f ms | Resp=%.3f ms | Deadline=%.1f ms | %s\n",
                  (unsigned long)snap.pendingJobId,
                  snap.pendingIsCritical ? " CRITICAL:FULL" : "",
                  releaseMs,
                  startMs,
                  finishMs,
                  startDelayMs,
                  respTimeMs,
                  CRITICAL_DEADLINE_MS,
                  snap.pendingIsCritical ? (missed ? "DEADLINE MISS" : "MET") : (missed ? "OVER 200ms" : "OK"));
      }
    }
  }
}

// Task 4: MonitorTask (Priority 1, Periodic 1000 ms)
static void MonitorTask(void* pvParameters) {
  (void)pvParameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t periodTicks = pdMS_TO_TICKS(MONITOR_PERIOD_MS);

  for (;;) {
    vTaskDelayUntil(&lastWakeTime, periodTicks);

    // Handle genuine preemption demonstration if requested
    if (g_preemptDemoRequested) {
      g_preemptDemoRequested = false;
      g_preemptCaptured      = false;
      g_preemptDemoRunning   = true;

      int64_t monStart = esp_timer_get_time();
      g_preemptMonStartUs = monStart;
      safePrint("\n[PREEMPT-DEMO] MonitorTask (Pri %d) START CPU work at %.3f ms (no vTaskDelay)\n",
                PRIO_MONITOR_TASK, monStart / 1000.0);

      // ~45 ms of continuous CPU arithmetic so SensorTask (20 ms period, Pri 4) is guaranteed to preempt
      runCpuWorkload(45);

      int64_t monFinish = esp_timer_get_time();
      g_preemptMonFinishUs = monFinish;
      g_preemptDemoRunning = false;

      safePrint("[PREEMPT-DEMO] MonitorTask (Pri %d) RESUMED and FINISHED at %.3f ms\n",
                PRIO_MONITOR_TASK, monFinish / 1000.0);

      if (g_preemptCaptured &&
          g_preemptMonStartUs < g_preemptSenStartUs &&
          g_preemptSenFinishUs < g_preemptMonFinishUs) {
        safePrint("[PREEMPT-DEMO] VERIFIED: MonStart(%.3f) < SenStart(%.3f) < SenFin(%.3f) < MonFin(%.3f)\n\n",
                  g_preemptMonStartUs / 1000.0,
                  g_preemptSenStartUs / 1000.0,
                  g_preemptSenFinishUs / 1000.0,
                  g_preemptMonFinishUs / 1000.0);
      } else {
        safePrint("[PREEMPT-DEMO] NOTE: Preemption window did not capture SensorTask tick; retry 'preempt'.\n\n");
      }
    }

    if (!g_monitorQuiet) {
      printSystemStatus();
    }
  }
}

// ============================================================================
// Public API
// ============================================================================

void initParkingSystem() {
  for (int i = 0; i < NUM_PARKING_BAYS; i++) {
    pinMode(BAY_BUTTON_PINS[i], INPUT_PULLUP);
    pinMode(BAY_LED_PINS[i], OUTPUT);
    digitalWrite(BAY_LED_PINS[i], LOW);
  }

  Wire.begin(LCD_SDA_PIN, LCD_SCL_PIN);
  g_lcd.init();
  g_lcd.backlight();
  g_lcd.setCursor(0, 0);
  g_lcd.print("SMART PARKING");
  g_lcd.setCursor(0, 1);
  g_lcd.print("INITIALIZING...");

  g_stateMutex     = xSemaphoreCreateMutex();
  g_occupancyQueue = xQueueCreate(16, sizeof(OccupancyEvent));
  g_simCmdQueue    = xQueueCreate(16, sizeof(SimBayCmd));

  resetParkingAndStats();
  calibrateCpuWorkload();

  xTaskCreate(SensorTask,  "SensorTask",  4096, NULL, PRIO_SENSOR_TASK,  &g_sensorTaskHandle);
  xTaskCreate(ParkingTask, "ParkingTask", 4096, NULL, PRIO_PARKING_TASK, &g_parkingTaskHandle);
  xTaskCreate(DisplayTask, "DisplayTask", 4096, NULL, PRIO_DISPLAY_TASK, &g_displayTaskHandle);
  xTaskCreate(MonitorTask, "MonitorTask", 4096, NULL, PRIO_MONITOR_TASK, &g_monitorTaskHandle);
}

void setWorkloadMode(WorkloadMode mode) {
  g_workloadMode = mode;
  if (mode == MODE_STRESS) {
    g_workloadUnits = STRESS_WORKLOAD_UNITS;
  } else {
    g_workloadUnits = NORMAL_WORKLOAD_UNITS;
  }
  safePrint("[MODE] Switched to %s (WorkUnits=%lu, Deadline=%.1f ms)\n",
            (mode == MODE_STRESS) ? "STRESS" : "NORMAL",
            (unsigned long)g_workloadUnits,
            CRITICAL_DEADLINE_MS);
}

WorkloadMode getWorkloadMode() {
  return g_workloadMode;
}

uint32_t getWorkloadUnits() {
  return g_workloadUnits;
}

void resetParkingAndStats() {
  if (xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
    memset(&g_parkingState, 0, sizeof(g_parkingState));
    g_parkingState.availableCount = NUM_PARKING_BAYS;
    memset(&g_timingStats, 0, sizeof(g_timingStats));
    xSemaphoreGive(g_stateMutex);
  }
  if (g_occupancyQueue) xQueueReset(g_occupancyQueue);
  if (g_simCmdQueue)    xQueueReset(g_simCmdQueue);
}

bool injectBayToggle(uint8_t bayIndex) {
  if (bayIndex >= NUM_PARKING_BAYS) return false;
  SimBayCmd cmd = { bayIndex, false, false };
  return (xQueueSend(g_simCmdQueue, &cmd, pdMS_TO_TICKS(10)) == pdTRUE);
}

void triggerSimulatedFullSequence(WorkloadMode mode) {
  resetParkingAndStats();
  setWorkloadMode(mode);
  safePrint("\n=== Starting Part 2 Automated %s Test (4 bays -> FULL) ===\n",
            (mode == MODE_STRESS) ? "STRESS" : "NORMAL");

  // Enqueue 4 bays becoming occupied one by one via SensorTask
  for (uint8_t b = 0; b < NUM_PARKING_BAYS; b++) {
    SimBayCmd cmd = { b, true, true };
    xQueueSend(g_simCmdQueue, &cmd, pdMS_TO_TICKS(10));
    vTaskDelay(pdMS_TO_TICKS(30));
  }

  // Wait for ParkingTask + DisplayTask to finish processing all 4 events (up to 2500 ms)
  TickType_t waitStart = xTaskGetTickCount();
  while ((xTaskGetTickCount() - waitStart) < pdMS_TO_TICKS(2500)) {
    uint32_t doneJobs = 0;
    if (xSemaphoreTake(g_stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      doneJobs = g_timingStats.jobsObserved;
      xSemaphoreGive(g_stateMutex);
    }
    if (doneJobs >= NUM_PARKING_BAYS) {
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(25));
  }
  printTimingSummary();
}

void triggerPreemptionDemo() {
  safePrint("[PREEMPT-DEMO] Scheduled on next MonitorTask (Pri 1) 1000 ms tick...\n");
  g_preemptDemoRequested = true;
}

void toggleVerboseDisplay() {
  g_verboseDisplay = !g_verboseDisplay;
  safePrint("[DISPLAY] Verbose 50ms logging: %s\n", g_verboseDisplay ? "ON" : "OFF");
}

void printTimingSummary() {
  TimingStats stats;
  if (xSemaphoreTake(g_stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    stats = g_timingStats;
    xSemaphoreGive(g_stateMutex);
  } else {
    return;
  }

  safePrint("\n--- Timing Verification Summary (%s, WorkUnits=%lu) ---\n",
            (g_workloadMode == MODE_STRESS) ? "STRESS" : "NORMAL",
            (unsigned long)g_workloadUnits);
  safePrint("  Jobs Observed          : %lu\n", (unsigned long)stats.jobsObserved);
  safePrint("  Critical (FULL) Jobs   : %lu\n", (unsigned long)stats.criticalJobsObserved);
  safePrint("  Deadline Misses (>200ms): %lu\n", (unsigned long)stats.deadlineMisses);
  safePrint("  Max Response Time      : %.3f ms\n", stats.maxResponseTimeMs);
  safePrint("  Last Start Delay       : %.3f ms\n", stats.lastStartDelayMs);
  safePrint("  Last Response Time     : %.3f ms\n", stats.lastResponseTimeMs);
  safePrint("-----------------------------------------------------------\n\n");
}

void printSystemStatus() {
  TimingStats stats;
  ParkingState state;
  if (xSemaphoreTake(g_stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    stats = g_timingStats;
    state = g_parkingState;
    xSemaphoreGive(g_stateMutex);
  } else {
    return;
  }

  UBaseType_t qWaiting = uxQueueMessagesWaiting(g_occupancyQueue);
  safePrint("[MONITOR T=%.1f ms] Mode=%s(u=%lu) | %s (%u/%u) | Jobs=%lu Crit=%lu Miss=%lu MaxResp=%.2fms | Q=%u | Heap=%luB\n",
            esp_timer_get_time() / 1000.0,
            (g_workloadMode == MODE_STRESS) ? "STRESS" : "NORMAL",
            (unsigned long)g_workloadUnits,
            state.isFull ? "FULL" : "AVAILABLE",
            state.occupiedCount,
            NUM_PARKING_BAYS,
            (unsigned long)stats.jobsObserved,
            (unsigned long)stats.criticalJobsObserved,
            (unsigned long)stats.deadlineMisses,
            stats.maxResponseTimeMs,
            (unsigned int)qWaiting,
            (unsigned long)esp_get_free_heap_size());
}
