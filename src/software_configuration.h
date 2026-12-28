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

// Homing (degrees, seconds). Speeds and settle values need bench tuning.
// Speed and acceleration are defaults: tunable per axis with MotionSetCommand
#define HOMING_TIMEOUT_US              30000000 // HOMING_FAILED warning beyond this
#define HOMING_SEEK_SPEED_DEG_S        45.0f    // Seeking and clearing switches, and to the middle
#define HOMING_ACCEL_DEG_S2            90.0f
#define HOMING_MAX_LEAD_DEG            10.0f    // Target never further than this ahead of the axis
#define HOMING_MAX_CLEAR_DEG           30.0f    // A switch still pressed after this far has failed
#define HOMING_SOFT_LIMIT_OFFSET_DEG   5.0f     // Soft limits sit this far inside the switches
#define HOMING_MIN_ROM_DEG             20.0f    // Switches closer than this fail homing
#define HOMING_FULL_TURN_MARGIN_DEG    10.0f    // Seeking lower beyond 360 + this means continuous
#define HOMING_SETTLE_TOL_DEG          3.5f     // As on main (40 counts), which was tested on hardware
#define HOMING_SETTLE_TIME_US          500000   // Every homing axis settled together for this long before finishing
#define HOMING_STOP_HOLD_US            200000   // Holds the angle where a switch tripped this long
#define HOMING_RELEASE_DEBOUNCE_US     20000    // Switch released for this long counts as clear

// Limit switches
#define LIMIT_RELEASE_DEBOUNCE_US      20000    // In FREE, a limit fault clears once released this long

// Armed motion defaults (degrees, seconds). Tunable per axis with MotionSetCommand
#define MOTION_MAX_SPEED_DEG_S         350.0f
#define MOTION_MAX_ACCEL_DEG_S2        1050.0f

// Target tracking
#define TRACKING_TARGET_TIMEOUT_US     250000   // A target with no update for this long stops moving

#endif // SOFTWARE_CONFIGURATION_H
