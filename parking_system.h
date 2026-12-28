#ifndef PARKING_SYSTEM_H
#define PARKING_SYSTEM_H

#include "config.h"

// Initialize hardware pins, calibration, queues, mutexes, and Part 1/2 tasks
void initParkingSystem();

// Mode & test controls (called from Serial CLI)
void setWorkloadMode(WorkloadMode mode);
WorkloadMode getWorkloadMode();
uint32_t getWorkloadUnits();

void resetParkingAndStats();
void triggerSimulatedFullSequence(WorkloadMode mode);
void triggerPreemptionDemo();
void toggleVerboseDisplay();
void printTimingSummary();
void printSystemStatus();

// Inject a simulated bay toggle (for automated testing without mouse clicks)
bool injectBayToggle(uint8_t bayIndex);

#endif // PARKING_SYSTEM_H
