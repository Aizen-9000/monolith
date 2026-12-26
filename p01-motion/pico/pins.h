#ifndef PICO_PINS_H
#define PICO_PINS_H

#define PIN_STEP 2U
#define PIN_DIR 3U
#define PIN_ENABLE 4U
#define PIN_LIMIT_A 5U
#define PIN_LIMIT_B 6U
#define PIN_MS1 7U
#define PIN_MS2 8U
#define PIN_MS3 9U
#define PIN_ENABLE_ACTIVE_LOW 1

/*
 * PIN_ENABLE is actively driven inactive at boot before its direction is set.
 * Fit an external pull-up to ENABLE (the inactive level for an active-low
 * driver) so the driver stays disabled even while the RP2040 is in reset.
 */

#endif
