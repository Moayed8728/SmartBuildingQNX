# QNX SDP 8.0 C++ compiler compatibility fix (2026-12-08)

## Observed failure

The user's native QNX build reported 32 errors / 6 warnings, including
`CLOCK_MONOTONIC`, `clock_gettime`, `timer_create`, `nanosleep`,
`pthread_condattr_setclock`, `fork`, `sigaction`, `inet_pton`, and
`SIGEV_PULSE_INIT` being unavailable.

## Changes

- `Makefile`: QNX compilation uses `-std=gnu++17 -D_POSIX_C_SOURCE=200809L -D_QNX_SOURCE`, enabling POSIX APIs and QNX vendor extensions. Host builds continue to define `_GNU_SOURCE`. These feature macros must be set **before system headers are included**, so command-line flags are used instead of declarations deep inside source files.
- `src/common/sb_os.cpp` and `src/common/sb_proto.cpp`: explicitly include `<signal.h>` for pulse event definitions.
- `src/broker/ipc_security_broker.cpp`: qualify `::sigaction` and compare the QNX message length with a correctly signed size.

## Verification

The updated project passes the Linux/POSIX preflight build and 21 paper-model tests. **Native QNX compilation has not been reverified** in this environment (the QNX SDK is on the user's Windows computer). Build in Momentics and share the new build console if any error remains. Do not mark QNX native build as passing until Momentics reports 0 errors.

## Retest

1. Replace files in the existing project or import the new project ZIP.
2. Clean and rebuild with the QNX `x86_64-debug` configuration.
3. Confirm the compiler command includes `-D_POSIX_C_SOURCE=200809L -D_QNX_SOURCE`.
4. Only after a clean QNX build, run `resolved 12` and then faulty modes.
