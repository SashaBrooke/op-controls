#ifndef SOFTWARE_CONFIGURATION_H
#define SOFTWARE_CONFIGURATION_H

#define CONTROLS_FREQ 1000    // Hz (default control loop frequency)
#define MIN_CONTROLS_DT 0.0f  // s (exclusive lower bound)
#define MAX_CONTROLS_DT 0.05f // s (50 ms stall/debugger pause guard)

#define MAX_TX_RETRIES 20

#endif // SOFTWARE_CONFIGURATION_H
