#include <stdarg.h>
#include "config.h"
#include "parking_system.h"
#include "comm_experiment.h"

// ============================================================================
// Thread-Safe Serial Output Helper
// ============================================================================
SemaphoreHandle_t g_serialMutex = NULL;

void safePrint(const char* fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (g_serialMutex != NULL) {
    if (xSemaphoreTake(g_serialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      Serial.print(buf);
      xSemaphoreGive(g_serialMutex);
      return;
    }
  }
  Serial.print(buf);
}

static void printMenu() {
  safePrint("\n==================== SMART PARKING CONTROL (ESP32-C3) ====================\n");
  safePrint("Hardware: 4 Push Buttons on GPIO 4, 5, 6, 7 (Press to toggle Bay 1-4)\n");
  safePrint("Tasks   : SensorTask(Pri 4,20ms) | ParkingTask(Pri 3,Queue) |\n");
  safePrint("          DisplayTask(Pri 2,50ms)| MonitorTask(Pri 1,1000ms)\n");
  safePrint("--------------------------------------------------------------------------\n");
  safePrint("Serial Commands:\n");
  safePrint("  normal       - Set NORMAL workload (WorkUnits=%d) for manual buttons\n", NORMAL_WORKLOAD_UNITS);
  safePrint("  stress       - Set STRESS workload (WorkUnits=%d) for manual buttons\n", STRESS_WORKLOAD_UNITS);
  safePrint("  test normal  - Reset & run automated 4-bay NORMAL test\n");
  safePrint("  test stress  - Reset & run automated 4-bay STRESS test\n");
  safePrint("  preempt      - Demonstrate genuine preemption (Pri 4 over Pri 1)\n");
  safePrint("  comm fifo    - Part 3: Run communication test with FIFO policy\n");
  safePrint("  comm urgent  - Part 3: Run communication test with URGENT-FIRST policy\n");
  safePrint("  comm compare - Part 3: Run FIFO vs URGENT-FIRST comparison\n");
  safePrint("  bay 1..4     - Toggle Bay 1..4 via Serial (same SensorTask pipeline)\n");
  safePrint("  stats        - Print Part 2 timing & deadline summary\n");
  safePrint("  reset        - Reset all parking bays to VACANT & clear stats\n");
  safePrint("  verbose      - Toggle 50 ms DisplayTask continuous logging\n");
  safePrint("  help         - Show this command menu\n");
  safePrint("==========================================================================\n\n");
}

static void handleSerialCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "help" || cmd == "?") {
    printMenu();
  } else if (cmd == "normal") {
    setWorkloadMode(MODE_NORMAL);
  } else if (cmd == "stress") {
    setWorkloadMode(MODE_STRESS);
  } else if (cmd == "test normal") {
    triggerSimulatedFullSequence(MODE_NORMAL);
  } else if (cmd == "test stress") {
    triggerSimulatedFullSequence(MODE_STRESS);
  } else if (cmd == "preempt") {
    triggerPreemptionDemo();
  } else if (cmd == "comm fifo") {
    runCommExperiment(POLICY_FIFO);
  } else if (cmd == "comm urgent") {
    runCommExperiment(POLICY_URGENT_FIRST);
  } else if (cmd == "comm compare") {
    runCommComparison();
  } else if (cmd == "stats") {
    printTimingSummary();
  } else if (cmd == "reset") {
    resetParkingAndStats();
    safePrint("[RESET] All 4 bays set to VACANT and timing stats cleared.\n");
  } else if (cmd == "verbose") {
    toggleVerboseDisplay();
  } else if (cmd.startsWith("bay ")) {
    int bayNum = cmd.substring(4).toInt();
    if (bayNum >= 1 && bayNum <= NUM_PARKING_BAYS) {
      injectBayToggle((uint8_t)(bayNum - 1));
    } else {
      safePrint("[ERR] Invalid bay number. Use 'bay 1' .. 'bay 4'.\n");
    }
  } else {
    safePrint("[ERR] Unknown command '%s'. Type 'help' for available commands.\n", cmd.c_str());
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  g_serialMutex = xSemaphoreCreateMutex();

  initParkingSystem();
  initCommExperiment();

  printMenu();
}

void loop() {
  static String inputLine = "";

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputLine.length() > 0) {
        handleSerialCommand(inputLine);
        inputLine = "";
      }
    } else {
      inputLine += c;
    }
  }

  vTaskDelay(pdMS_TO_TICKS(20));
}
