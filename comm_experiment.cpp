#include "comm_experiment.h"

// ============================================================================
// Internal Link Queue & Synchronization (supports FIFO & URGENT-FIRST)
// ============================================================================
#define COMM_QUEUE_CAP 16

static CommMessage       g_linkQueue[COMM_QUEUE_CAP];
static int               g_linkQueueCount = 0;
static SemaphoreHandle_t g_linkQueueMutex = NULL;
static SemaphoreHandle_t g_linkItemSem    = NULL;
static QueueHandle_t     g_commRxQueue    = NULL;
static SemaphoreHandle_t g_expDoneSem     = NULL;

static volatile CommPolicy g_activePolicy   = POLICY_FIFO;
static volatile int64_t    g_expStartUs     = 0;
static uint32_t            g_nextMsgId      = 0;
static CommReport          g_currentReport;

// Record events in RAM during the 30ms run to avoid Serial.print() probe delay
static CommMessage g_genLog[COMM_WORKLOAD_COUNT];
static CommMessage g_rxLog[COMM_WORKLOAD_COUNT];

static const char* policyName(CommPolicy p) {
  return (p == POLICY_URGENT_FIRST) ? "URGENT-FIRST" : "FIFO";
}

static const char* msgTypeName(CommMsgType t) {
  return (t == COMM_URGENT) ? "URGENT" : "ROUTINE";
}

static void waitUntilUs(int64_t targetUs) {
  while (true) {
    int64_t nowUs = esp_timer_get_time();
    int64_t remUs = targetUs - nowUs;
    if (remUs <= 0) break;
    if (remUs >= 2000) {
      vTaskDelay(pdMS_TO_TICKS(1));
    } else {
      delayMicroseconds((uint32_t)remUs);
      break;
    }
  }
}

static bool enqueueLinkMessage(const CommMessage& msg) {
  bool ok = false;
  if (xSemaphoreTake(g_linkQueueMutex, portMAX_DELAY) == pdTRUE) {
    if (g_linkQueueCount < COMM_QUEUE_CAP) {
      g_linkQueue[g_linkQueueCount++] = msg;
      ok = true;
    }
    xSemaphoreGive(g_linkQueueMutex);
  }
  if (ok) {
    xSemaphoreGive(g_linkItemSem);
  }
  return ok;
}

static bool dequeueLinkMessage(CommPolicy policy, CommMessage* outMsg) {
  bool found = false;
  if (xSemaphoreTake(g_linkQueueMutex, portMAX_DELAY) == pdTRUE) {
    if (g_linkQueueCount > 0) {
      int pickIdx = 0; // FIFO default: earliest arrival at index 0

      if (policy == POLICY_URGENT_FIRST) {
        // Select first (earliest-arrived) URGENT message if any exists
        for (int i = 0; i < g_linkQueueCount; i++) {
          if (g_linkQueue[i].type == COMM_URGENT) {
            pickIdx = i;
            break;
          }
        }
      }

      *outMsg = g_linkQueue[pickIdx];
      // Shift remaining items to preserve arrival order within each class
      for (int i = pickIdx; i < g_linkQueueCount - 1; i++) {
        g_linkQueue[i] = g_linkQueue[i + 1];
      }
      g_linkQueueCount--;
      found = true;
    }
    xSemaphoreGive(g_linkQueueMutex);
  }
  return found;
}

// ============================================================================
// Part 3 Tasks: Sender, Simulated Link, Receiver
// ============================================================================

static void CommSenderTask(void* pvParameters) {
  (void)pvParameters;

  const CommMsgType workloadTypes[COMM_WORKLOAD_COUNT] = {
    COMM_ROUTINE, // 0 ms
    COMM_ROUTINE, // 2 ms
    COMM_URGENT   // 4 ms
  };
  const int64_t workloadOffsetsUs[COMM_WORKLOAD_COUNT] = { 0, 2000, 4000 };

  g_expStartUs = esp_timer_get_time();

  for (int i = 0; i < COMM_WORKLOAD_COUNT; i++) {
    if (i > 0) {
      waitUntilUs(g_expStartUs + workloadOffsetsUs[i]);
    }

    CommMessage msg;
    msg.msgId            = ++g_nextMsgId;
    msg.type             = workloadTypes[i];
    msg.genTimeUs        = esp_timer_get_time();
    msg.txStartTimeUs    = 0;
    msg.rxCompleteTimeUs = 0;

    g_genLog[i] = msg;
    g_currentReport.totalSent++;

    enqueueLinkMessage(msg);
  }

  vTaskDelete(NULL);
}

static void CommLinkTask(void* pvParameters) {
  (void)pvParameters;
  int delivered = 0;

  while (delivered < COMM_WORKLOAD_COUNT) {
    if (xSemaphoreTake(g_linkItemSem, pdMS_TO_TICKS(500)) == pdTRUE) {
      CommMessage msg;
      if (dequeueLinkMessage(g_activePolicy, &msg)) {
        // Non-preemptive transmission: once started, transmit for fixed 10 ms
        msg.txStartTimeUs = esp_timer_get_time();
        waitUntilUs(msg.txStartTimeUs + ((int64_t)COMM_TX_DELAY_MS * 1000LL));
        msg.rxCompleteTimeUs = esp_timer_get_time();
        xQueueSend(g_commRxQueue, &msg, portMAX_DELAY);
        delivered++;
      }
    }
  }

  vTaskDelete(NULL);
}

static void CommReceiverTask(void* pvParameters) {
  (void)pvParameters;
  CommMessage msg;
  int count = 0;

  while (count < COMM_WORKLOAD_COUNT) {
    if (xQueueReceive(g_commRxQueue, &msg, pdMS_TO_TICKS(500)) == pdTRUE) {

      double respMs = (msg.rxCompleteTimeUs - msg.genTimeUs) / 1000.0;
      bool urgentMiss = (msg.type == COMM_URGENT && respMs > COMM_URGENT_DEADLINE_MS);

      g_rxLog[count] = msg;
      g_currentReport.deliveryOrder[count]   = msg.msgId;
      g_currentReport.responseTimesMs[count] = respMs;
      g_currentReport.msgTypes[count]        = msg.type;
      g_currentReport.totalDelivered++;
      if (urgentMiss) {
        g_currentReport.urgentMisses++;
      }
      count++;
    }
  }

  g_currentReport.completed = true;
  xSemaphoreGive(g_expDoneSem);
  vTaskDelete(NULL);
}

// ============================================================================
// Public API
// ============================================================================

void initCommExperiment() {
  g_linkQueueMutex = xSemaphoreCreateMutex();
  g_linkItemSem    = xSemaphoreCreateCounting(COMM_QUEUE_CAP, 0);
  g_commRxQueue    = xQueueCreate(COMM_QUEUE_CAP, sizeof(CommMessage));
  g_expDoneSem     = xSemaphoreCreateBinary();
}

static void resetCommState(CommPolicy policy) {
  g_activePolicy = policy;
  g_nextMsgId    = 0;

  if (xSemaphoreTake(g_linkQueueMutex, portMAX_DELAY) == pdTRUE) {
    g_linkQueueCount = 0;
    xSemaphoreGive(g_linkQueueMutex);
  }
  while (xSemaphoreTake(g_linkItemSem, 0) == pdTRUE) {}
  xQueueReset(g_commRxQueue);
  xSemaphoreTake(g_expDoneSem, 0);

  memset(&g_currentReport, 0, sizeof(g_currentReport));
  memset(g_genLog, 0, sizeof(g_genLog));
  memset(g_rxLog, 0, sizeof(g_rxLog));
  g_currentReport.policy = policy;
}

CommReport runCommExperiment(CommPolicy policy) {
  resetCommState(policy);

  safePrint("\n====================================================================\n");
  safePrint("Part 3 Communication Experiment | Policy: %s | TxDelay=%dms | UrgentDeadline=%.1fms\n",
            policyName(policy), COMM_TX_DELAY_MS, COMM_URGENT_DEADLINE_MS);
  safePrint("Workload: Msg1=ROUTINE@0ms, Msg2=ROUTINE@2ms, Msg3=URGENT@4ms\n");
  safePrint("====================================================================\n");

  xTaskCreate(CommReceiverTask, "CommRx",   3072, NULL, PRIO_COMM_RECEIVER, NULL);
  xTaskCreate(CommLinkTask,     "CommLink", 3072, NULL, PRIO_COMM_LINK,     NULL);
  xTaskCreate(CommSenderTask,   "CommTx",   3072, NULL, PRIO_COMM_SENDER,   NULL);

  // Wait for Receiver to finish all 3 messages
  xSemaphoreTake(g_expDoneSem, pdMS_TO_TICKS(2000));

  // Print recorded generation and delivery traces after the 30 ms run
  for (uint32_t i = 0; i < g_currentReport.totalSent; i++) {
    safePrint("[COMM-GEN ] Msg #%lu (%s) generated at +%.3f ms\n",
              (unsigned long)g_genLog[i].msgId,
              msgTypeName(g_genLog[i].type),
              (g_genLog[i].genTimeUs - g_expStartUs) / 1000.0);
  }
  for (uint32_t i = 0; i < g_currentReport.totalDelivered; i++) {
    const CommMessage& m = g_rxLog[i];
    double respMs = g_currentReport.responseTimesMs[i];
    bool urgentMiss = (m.type == COMM_URGENT && respMs > COMM_URGENT_DEADLINE_MS);
    safePrint("[COMM-RX  ] Msg #%lu (%s) | Gen=+%.3f ms | TxStart=+%.3f ms | RxDone=+%.3f ms | E2E=%.3f ms%s\n",
              (unsigned long)m.msgId,
              msgTypeName(m.type),
              (m.genTimeUs - g_expStartUs) / 1000.0,
              (m.txStartTimeUs - g_expStartUs) / 1000.0,
              (m.rxCompleteTimeUs - g_expStartUs) / 1000.0,
              respMs,
              (m.type == COMM_URGENT) ? (urgentMiss ? " [URGENT DEADLINE MISS >20ms]" : " [URGENT MET <=20ms]") : "");
  }

  safePrint("--- %s Summary ---\n", policyName(policy));
  safePrint("  Generation Order : #1 (ROUTINE), #2 (ROUTINE), #3 (URGENT)\n");
  safePrint("  Delivery Order   : ");
  for (uint32_t i = 0; i < g_currentReport.totalDelivered; i++) {
    safePrint("#%lu (%s)%s",
              (unsigned long)g_currentReport.deliveryOrder[i],
              msgTypeName(g_currentReport.msgTypes[i]),
              (i + 1 < g_currentReport.totalDelivered) ? " -> " : "\n");
  }
  safePrint("  Urgent Misses    : %lu\n", (unsigned long)g_currentReport.urgentMisses);
  safePrint("--------------------------------------------------------------------\n");

  return g_currentReport;
}

void runCommComparison() {
  CommReport fifoRep   = runCommExperiment(POLICY_FIFO);
  vTaskDelay(pdMS_TO_TICKS(50));
  CommReport urgentRep = runCommExperiment(POLICY_URGENT_FIRST);

  double fifoUrgentMs = 0.0;
  double ufUrgentMs   = 0.0;
  for (uint32_t i = 0; i < fifoRep.totalDelivered; i++) {
    if (fifoRep.msgTypes[i] == COMM_URGENT) fifoUrgentMs = fifoRep.responseTimesMs[i];
  }
  for (uint32_t i = 0; i < urgentRep.totalDelivered; i++) {
    if (urgentRep.msgTypes[i] == COMM_URGENT) ufUrgentMs = urgentRep.responseTimesMs[i];
  }

  safePrint("\n==================== FIFO vs URGENT-FIRST COMPARISON ====================\n");
  safePrint("Policy        | Delivery Order | Urgent E2E (ms) | Urgent Deadline Misses\n");
  safePrint("--------------+----------------+-----------------+-----------------------\n");
  safePrint("FIFO          | #%lu -> #%lu -> #%lu | %15.3f | %lu\n",
            (unsigned long)fifoRep.deliveryOrder[0],
            (unsigned long)fifoRep.deliveryOrder[1],
            (unsigned long)fifoRep.deliveryOrder[2],
            fifoUrgentMs,
            (unsigned long)fifoRep.urgentMisses);
  safePrint("URGENT-FIRST  | #%lu -> #%lu -> #%lu | %15.3f | %lu\n",
            (unsigned long)urgentRep.deliveryOrder[0],
            (unsigned long)urgentRep.deliveryOrder[1],
            (unsigned long)urgentRep.deliveryOrder[2],
            ufUrgentMs,
            (unsigned long)urgentRep.urgentMisses);
  safePrint("=========================================================================\n\n");
}
