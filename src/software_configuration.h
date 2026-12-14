#ifndef SOFTWARE_CONFIGURATION_H
#define SOFTWARE_CONFIGURATION_H

#define CONTROLS_FREQ 1000    // Hz (default control loop frequency)
#define MIN_CONTROLS_DT 0.0f  // s (exclusive lower bound)
#define MAX_CONTROLS_DT 0.05f // s (50 ms stall/debugger pause guard)

#define MAX_TX_RETRIES 20

// Health manager supervision
#define HEALTH_MANAGER_PERIOD_MS      10      // Longest it sleeps between heartbeats
#define HEALTH_HEARTBEAT_TIMEOUT_US   100000  // Control task faults beyond this
#define HEALTH_REPORT_PERIOD_MS       1000    // Report repeats even without changes

// Host link supervision (stepped every HEALTH_MANAGER_PERIOD_MS)
#define LINK_DOWN_WARNING_US          50000   // COMMS_LINK_DOWN warning beyond this
#define LINK_LOST_FAULT_US            100000  // COMMS_LINK_LOST fault (disarms) beyond this

// Control task supervision
#define MOTOR_WATCHDOG_PERIOD_MS      10      // Timer interrupt check period
#define CONTROL_STALL_TIMEOUT_US      50000   // PWM zeroed and fault raised beyond this
#define HARDWARE_WATCHDOG_TIMEOUT_MS  100     // Chip resets beyond this
#define FLASH_WATCHDOG_TIMEOUT_MS     1000    // While saving: must exceed a sector erase and write

#endif // SOFTWARE_CONFIGURATION_H
