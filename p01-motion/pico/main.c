#include "hal_rp2040.h"
#include "profile.h"
#include "stepper_core.h"

#include <pico/stdio.h>
#include <pico/stdlib.h>
#include <stdio.h>

int main(void)
{
    stepper_core_t core;
    char line[66];
    char reply[256];
    size_t len = 0U;

    hal_rp2040_init();
    stdio_init_all();
    stepper_core_init(&core);

    for (;;) {
        int ch = getchar_timeout_us(0U);

        if (ch == PICO_ERROR_TIMEOUT) {
            tight_loop_contents();
            continue;
        }
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            line[len] = '\0';
            if (!profile_try_handle(&core, line, reply, sizeof(reply))) {
                stepper_core_command(&core, line, reply, sizeof(reply));
            }
            printf("%s\n", reply);
            fflush(stdout);
            len = 0U;
            continue;
        }
        if (len < 65U) {
            line[len] = (char)ch;
            len++;
        }
    }
}
