#ifndef MOCK_PICO_STDLIB_H
#define MOCK_PICO_STDLIB_H

#include <stdbool.h>
#include <stdint.h>

// Defined by the test that needs it
bool gpio_get(unsigned int gpio);

#endif // MOCK_PICO_STDLIB_H
