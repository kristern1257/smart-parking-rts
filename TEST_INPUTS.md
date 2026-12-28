# Test Inputs

Every experiment is driven from the Serial Monitor (115200 baud). Inputs are deterministic — the automated sequences and the Part 3 message set are fixed in code, so re-running reproduces the same ordering.

## Part 2 — Preemption (report 2.2)

- **Command:** `preempt`
- **What happens:** On its next 1000 ms tick, MonitorTask (Pri 1) runs ~45 ms of pure CPU work (`runCpuWorkload(45)`, no `vTaskDelay`). SensorTask (Pri 4) becomes ready at its next 20 ms tick and preempts it, runs ~1 ms, then blocks; MonitorTask resumes and finishes.
- **Expected:** order `MonStart < SenStart < SenFin < MonFin` (the `[PREEMPT-DEMO] VERIFIED` line).

## Part 2 — Normal and Stress (report 2.3, 2.4)

- **Commands:** `test normal` then `test stress`
- **Injected input:** `triggerSimulatedFullSequence()` enqueues bays 1 → 2 → 3 → 4 as OCCUPIED, one per `SimBayCmd`, 30 ms apart, then waits up to 2500 ms for all 4 display completions.
- **Only variable changed:** `g_workloadUnits` = 5 (normal) vs 220 (stress). Deadline (200 ms), Sensor period (20 ms), Display period (50 ms), fill sequence and simulator settings are held fixed.
- **Manual trials:** additionally press the 4 bay buttons (or `bay 1`..`bay 4`) to fill the lot by hand for the "manual normal" column; repeat for 3 trials.
- **Deadline rule:** only the FULL (critical) job counts as a deadline miss; other jobs over 200 ms print `OVER 200ms` but are not counted.

## Part 3 — Communication policies (report 3.1, 3.2)

- **Command:** `comm compare` (runs `comm fifo` then `comm urgent` back to back)
- **Fixed message workload** (hardcoded in `comm_experiment.cpp`):
  | Msg | Type | Generated at |
  |---|---|---|
  | #1 | ROUTINE | 0 ms |
  | #2 | ROUTINE | 2 ms |
  | #3 | URGENT | 4 ms |
- **Link:** fixed 10 ms transmission per message (non-preemptive); urgent end-to-end deadline 20 ms.
- **Note on timing:** the sender busy-waits with `delayMicroseconds()` to hit the 2 ms and 4 ms release times, so it holds the CPU until ~4 ms and the link starts with all three messages already waiting (this is why URGENT-FIRST sends #3 first). This is discussed as a design limitation in report 3.3.
