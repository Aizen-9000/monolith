# Host build

`make` is not installed on this machine, so these commands build the host
directly. Run them from the `p12-gantry-sim/` project root. The build compiles
the unchanged p01 sources at their sibling paths; there are no local copies.

```sh
gcc -std=c99 -Wall -Wextra -Wpedantic -Wconversion -O2 \
  -I../p01-motion/include -Ihost \
  host/host_main.c \
  ../p01-motion/src/stepper_core.c \
  ../p01-motion/src/mock_hal.c \
  -o host/gantry_host.exe
```

The output binary is `host/gantry_host.exe`.
