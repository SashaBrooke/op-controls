#include <stdint.h>

#include "tasks/comms_service_task.h"
#include "comms/transport.h"

void comms_service_task(void *pvParameters) {
    (void)pvParameters;

    comms_transport_init();

    for (;;) {
        comms_transport_service(UINT32_MAX); // Sleeps until there is work
    }
}
