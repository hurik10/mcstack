# Phase 0 design note

## Requirements
- The project shall build from a clean clone with one configure and one build command.
- The core library shall not depend on the app or on the tests.
- Every core function shall have unit tests that run with `ctest`.

## Structure
- `core/`  library `mcstack::core` (headers in `include/mcstack/`, sources in `src/`)
- `app/`   executable that uses the library
- `tests/` GoogleTest executable, fetched by CMake

## First function
`saturate(value, lower, upper)`: limits a value to a range. Used later for torque and
integrator limits in the PID controller.

## Open questions
- 
