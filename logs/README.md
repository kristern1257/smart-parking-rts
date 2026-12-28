# Raw logs

Each `.txt` here must contain the **full Serial Monitor output (115200 baud) from one of our own Wokwi runs**. The files are currently templates: run the simulation, copy the whole Serial dump (including the boot `[CAL]` line), and replace the placeholder block in each file.

| File | Command run | Status |
|---|---|---|
| `preempt.txt` | `preempt` | filled (our own capture) |
| `test_normal.txt` | `test normal` | filled (3 runs, our own captures) |
| `test_stress.txt` | `test stress` | filled (3 runs, our own captures) |
| `comm_compare.txt` | `comm fifo` / `comm urgent` / `comm compare` | filled (our own capture, post timestamp-fix) |

