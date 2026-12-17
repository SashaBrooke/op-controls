#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "task_manager.h"
#include "health/motor_watchdog.h"
#include "controls/control_types.h"
#include "comms/packet.h"
#include "tasks/comms_service_task.h"
#include "tasks/control_task.h"
#include "tasks/health_manager_task.h"
#include "tasks/comm_rx_task.h"
#include "tasks/comm_process_task.h"
#include "tasks/comm_tx_task.h"
#include "tasks/stream_task.h"
#include "tasks/sync_task.h"
#include "tasks/gimbal_state_sync_task.h"
#include "tasks/control_mailbox.h"

static SemaphoreHandle_t gimbalMutex    = NULL;
static QueueHandle_t rxQueue            = NULL;
static QueueHandle_t txQueue            = NULL;
static QueueHandle_t controlCmdQueue    = NULL;
static QueueHandle_t controlOutputQueue = NULL;
static QueueHandle_t faultQueue         = NULL;
static QueueHandle_t homingEventQueue   = NULL;

static task_context_t ctx = {0};

/* Create RTOS queues, synchronization primitives, and tasks */
void task_manager_init(gimbal_t *gimbal) {
    // Setup RX/TX queues
    rxQueue = xQueueCreate(RX_QUEUE_LEN, sizeof(raw_pb_frame_t));
    txQueue = xQueueCreate(TX_QUEUE_LEN, sizeof(wire_frame_t));

    // Setup single-depth overwrite mailboxes for lock-free Core 0 <-> Core 1 handoff
    controlCmdQueue    = xQueueCreate(1, sizeof(control_input_t));
    controlOutputQueue = xQueueCreate(1, sizeof(control_output_t));

    // Setup fault event queue for health manager task
    faultQueue = xQueueCreate(FAULT_QUEUE_LEN, sizeof(fault_event_t));

    motor_watchdog_report_to(faultQueue);

    // Homing phase changes from the control task, applied to the state on Core 0
    homingEventQueue = xQueueCreate(HOMING_EVENT_QUEUE_LEN, sizeof(homing_event_t));

    // A warning, so it does not block arming. Stays set until the next boot
    if (motor_watchdog_caused_reboot()) {
        fault_event_t reboot = {
            .source       = FAULT_SOURCE_BOOT,
            .warning_mask = warning_bit_mask(opcomms_intcomm_WarningBit_WATCHDOG_REBOOT),
        };
        xQueueSend(faultQueue, &reboot, 0);
    }

    gimbalMutex = xSemaphoreCreateMutex();

    // Setup task context
    ctx.gimbal             = gimbal;
    ctx.gimbalMutex        = gimbalMutex;
    ctx.rxQueue            = rxQueue;
    ctx.txQueue            = txQueue;
    ctx.controlCmdQueue    = controlCmdQueue;
    ctx.controlOutputQueue = controlOutputQueue;
    ctx.faultQueue         = faultQueue;
    ctx.homingEventQueue   = homingEventQueue;

    // Setup initial mailbox states before starting tasks
    control_input_t init_in = {0};
    control_mailbox_build(&gimbal->state, &init_in);
    xQueueOverwrite(controlCmdQueue, &init_in);

    control_output_t init_out = {0};
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        init_out.axes[i] = (axis_control_output_t){
            .measured_raw = gimbal->state.axes[i].position,
            .setpoint_raw = gimbal->state.axes[i].position_setpoint,
        };
    }
    xQueueOverwrite(controlOutputQueue, &init_out);

    // Create tasks/handles
    TaskHandle_t hSyncTask      = NULL;
    TaskHandle_t hControlTask   = NULL;
    TaskHandle_t hHealthManTask = NULL;
    TaskHandle_t hCommsSvcTask  = NULL;
    TaskHandle_t hRxTask        = NULL;
    TaskHandle_t hProcessTask   = NULL;
    TaskHandle_t hStreamTask    = NULL;
    TaskHandle_t hTxTask        = NULL;
    TaskHandle_t hStateSyncTask = NULL;

    // Core 0 to handle comms
    xTaskCreate(comms_service_task,  "comms-svc",  STACK_SIZE_COMMS_SERVICE,  NULL, PRIORITY_COMMS_SERVICE,  &hCommsSvcTask);
    xTaskCreate(comm_rx_task,        "rx-comms",   STACK_SIZE_COMMS_RX,       &ctx, PRIORITY_COMMS_RX,       &hRxTask);
    xTaskCreate(comm_process_task,   "comms-proc", STACK_SIZE_COMMS_PROCESS,  &ctx, PRIORITY_COMMS_PROCESS,  &hProcessTask);
    xTaskCreate(health_manager_task, "health",     STACK_SIZE_HEALTH_MANAGER, &ctx, PRIORITY_HEALTH_MANAGER, &hHealthManTask);
    xTaskCreate(stream_task,         "stream",     STACK_SIZE_STREAM,         &ctx, PRIORITY_STREAM,         &hStreamTask);
    xTaskCreate(comm_tx_task,        "tx-comms",   STACK_SIZE_COMMS_TX,       &ctx, PRIORITY_COMMS_TX,       &hTxTask);
    xTaskCreate(gimbal_state_sync_task, "state-sync", STACK_SIZE_STATE_SYNC, &ctx, PRIORITY_STATE_SYNC,    &hStateSyncTask);

    vTaskCoreAffinitySet(hCommsSvcTask,  CORE_0_MASK);
    vTaskCoreAffinitySet(hRxTask,        CORE_0_MASK);
    vTaskCoreAffinitySet(hProcessTask,   CORE_0_MASK);
    vTaskCoreAffinitySet(hHealthManTask, CORE_0_MASK);
    vTaskCoreAffinitySet(hStreamTask,    CORE_0_MASK);
    vTaskCoreAffinitySet(hTxTask,        CORE_0_MASK);
    vTaskCoreAffinitySet(hStateSyncTask, CORE_0_MASK);

    // Core 1 to handle real-time control loop
    xTaskCreate(sync_task,    "sync",     STACK_SIZE_SYNC,     &ctx, PRIORITY_SYNC,     &hSyncTask);
    xTaskCreate(control_task, "controls", STACK_SIZE_CONTROLS, &ctx, PRIORITY_CONTROLS, &hControlTask);

    vTaskCoreAffinitySet(hSyncTask,    CORE_1_MASK);
    vTaskCoreAffinitySet(hControlTask, CORE_1_MASK);
}
