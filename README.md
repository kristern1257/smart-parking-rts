# Smart Parking Control — Real-Time Systems (WIF3008)

Reproducibility package for the Group 2 technical report.
**Platform:** Wokwi Simulator — ESP32-C3 (`board-esp32-c3-devkitm-1`), Arduino framework + FreeRTOS.

## Runnable link (open in browser, no install)

**Wokwi project:** https://wokwi.com/projects/484572835744544769

Press the green ▶ button to build and run, then open the **Serial Monitor** (115200 baud) and type the commands below. The whole project (source + wiring + library list) is mirrored in this repository so it can be rebuilt or re-imported.

## Group 2

| Name | Matric No. |
|---|---|
| Kristern Lim Yu Xi | 23004990 |
| Lei Wing Teng | 23004953 |
| Denise Koh Wei Sin | 23004977 |
| Ngo Kar Moon | 22100721 |
| Chean Shie Zhen | 23005032 |

## Hardware / pin map (see `diagram.json`)

| Component | ESP32-C3 pin(s) |
|---|---|
| Bay buttons 1–4 (`INPUT_PULLUP`, active LOW) | GPIO 4, 5, 6, 7 |
| Bay LEDs 1–4 | GPIO 0, 1, 3, 10 |
| 16×2 I²C LCD (addr `0x27`) | SDA = GPIO 8, SCL = GPIO 9 |
| Serial Monitor | USB-UART, 115200 baud |

## Task set (preemptive fixed-priority FreeRTOS, single core)

| Task | Type / period | Priority | Deadline | Role |
|---|---|---|---|---|
| SensorTask | periodic, 20 ms | 4 (highest) | 20 ms | Debounce buttons, stamp `releaseTimeUs`+`jobId`, send event to queue |
| ParkingTask | event-driven (queue) | 3 | 200 ms E2E | CPU workload, update bay state, detect FULL |
| DisplayTask | periodic, 50 ms | 2 | 50 ms / 200 ms E2E | Update LCD + LEDs + Serial, stamp finish time |
| MonitorTask | periodic, 1000 ms | 1 (lowest) | 1000 ms (soft) | Log heap, queue depth, job/miss counts; preemption demo |

Priorities, periods, deadlines and workload units are all defined in `config.h`.

## How to build and run

1. Open the Wokwi link above (or import this folder: `sketch.ino` + `diagram.json` + `libraries.txt` must sit at the project root).
2. Click ▶ to start the simulation.
3. Open the Serial Monitor at **115200 baud**.
4. Type a command and press Enter.

## Serial command reference

| Command | Purpose |
|---|---|
| `help` | Show the command menu |
| `normal` / `stress` | Set manual-button workload (WorkUnits = 5 / 220) |
| `test normal` | Automated 4-bay → FULL sequence at WorkUnits = 5 |
| `test stress` | Automated 4-bay → FULL sequence at WorkUnits = 220 |
| `preempt` | Pri-4 SensorTask preempts a ~45 ms Pri-1 MonitorTask loop |
| `comm fifo` | Part 3 link test, FIFO policy |
| `comm urgent` | Part 3 link test, URGENT-FIRST policy |
| `comm compare` | Part 3 FIFO vs URGENT-FIRST, back to back |
| `bay 1..4` | Toggle a bay from Serial (same pipeline as a button) |
| `stats` | Print timing & deadline summary |
| `reset` | Reset bays to VACANT and clear stats |
| `verbose` | Toggle 50 ms DisplayTask logging |

## Test inputs → report section (see `TEST_INPUTS.md` for full detail)

| Report section | Command | Captured log |
|---|---|---|
| 2.2 Preemption trace | `preempt` | `logs/preempt.txt` |
| 2.3 / 2.4 Normal test | `test normal` | `logs/test_normal.txt` |
| 2.3 / 2.4 Stress test | `test stress` | `logs/test_stress.txt` |
| 3.2 Communication comparison | `comm compare` | `logs/comm_compare.txt` |

The only parameter changed between Normal and Stress is `g_workloadUnits` (5 → 220); everything else is held fixed.

## Repository layout

```
smart-parking-rts/
├── sketch.ino              # Serial CLI, setup()/loop()
├── config.h                # pins, priorities, periods, deadlines, workload units, data structures
├── parking_system.cpp/.h   # Part 1 & 2: Sensor/Parking/Display/Monitor tasks, timing instrumentation
├── comm_experiment.cpp/.h  # Part 3: sender / link / receiver, FIFO & URGENT-FIRST policies
├── diagram.json            # Wokwi wiring (ESP32-C3, 4 buttons, 4 LEDs, I²C LCD)
├── libraries.txt           # Wokwi library list (LiquidCrystal I2C)
├── wokwi-project.txt        # Wokwi export marker (links to the runnable project)
├── logs/                   # raw Serial Monitor captures from our own runs
└── TEST_INPUTS.md          # exact inputs for each experiment
```

## Submitted version

Commit hash of the submitted version: `__________________________`
(run `git rev-parse HEAD` after the final commit and paste it here **and** into the report's Reproducibility line and AI-use table). Do not push further code changes after recording this hash.
