#ifndef COMM_EXPERIMENT_H
#define COMM_EXPERIMENT_H

#include "config.h"

// Initialize Part 3 communication experiment queues/mutexes
void initCommExperiment();

// Run a single communication experiment with the given policy (FIFO or URGENT-FIRST)
CommReport runCommExperiment(CommPolicy policy);

// Reset and run both FIFO and URGENT-FIRST back-to-back, then print comparison
void runCommComparison();

#endif // COMM_EXPERIMENT_H
