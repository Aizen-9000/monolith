#ifndef PICO_PROFILE_H
#define PICO_PROFILE_H

#include "stepper_core.h"

#include <stdbool.h>
#include <stddef.h>

bool profile_try_handle(stepper_core_t *core, const char *line, char *reply,
                        size_t reply_size);

#endif
