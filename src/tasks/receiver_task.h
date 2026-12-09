#pragma once
// Fake GPS receiver task. It runs the receiver model once per navigation
// epoch (aligned to UTC), keeps the latest ReceiverState and sends NavTick.
#include <Arduino.h>

#include "receiver_model.h"
#include "receiver_state.h"

namespace receiver {

void start();

// Copy of the latest state (thread safe).
void copy_state(ReceiverState &out);

Mode mode();
Phase phase();
float acquire_progress();

// Navigation period. The output task changes it when the host sends
// UBX CFG-RATE or the user changes the rate.
void set_nav_period_ms(uint16_t ms);
uint16_t nav_period_ms();

}  // namespace receiver
