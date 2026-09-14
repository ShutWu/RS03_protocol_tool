# Repository Guidelines

## Project Structure & Module Organization

This Qt5/C++17 utility configures RobStride RS03/RS04 motors over USBCAN2 without ROS2. Application code lives in `src/`. UI behavior is split between `MainWindow.*` and `ParameterWindow.*`; CAN access belongs in `CanAdapter.*` and worker-thread orchestration in `CanWorker.*`; protocol encoding and parameters belong in `RS03Protocol.*` and `RS03Parameter.*`; model selection and robot-YAML parsing belong in `MotorModel.*` and `RobotConfig.*`. Vendor interfaces and binaries are under `include/` and `lib/x86_64/`. Runtime communication defaults are in `config/can_config.json`, robot definitions are in `config/robots/`, and hardware documentation is in `docs/`. Treat `build/` as generated output.

## Build, Test, and Development Commands

- `./build.sh` configures a Release build and compiles it in `build/`.
- `cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug` creates a debug build.
- `cmake --build build -j"$(nproc)"` rebuilds after source changes.
- `./build/rs03_protocol_tool [config/path.json] [robot/path.yaml]` runs the application; both arguments are optional.
- `cmake --install build --prefix <dir>` stages the executable, vendor library, and configuration.

Install prerequisites with `sudo apt install build-essential cmake qtbase5-dev`. There is no automated test target. At minimum, ensure a clean build. Perform hardware checks with the motor unloaded or safely supported and no other program using the CAN adapter.

## Coding Style & Naming Conventions

Follow the existing C++ style: four-space indentation, braces on separate lines, and small anonymous-namespace helpers. Use `PascalCase` for classes and free helpers, `camelCase` for methods and locals, and a trailing underscore for data members (for example, `workerThread_`). Keep declarations and definitions in `.h`/`.cpp` pairs. CMake enforces C++17 and `-Wall -Wextra -Wpedantic`; no formatter is configured.

## Testing Guidelines

When adding testable protocol logic, introduce focused tests for frame IDs, byte order, bounds, retries, and malformed replies, and register them with CTest. Name test files after the component, such as `tests/RS03ProtocolTest.cpp`. Never make live-motor tests part of an unattended default test suite. Document the adapter, firmware/protocol mode, and safety setup used for manual verification.

## Commit & Pull Request Guidelines

History favors short, outcome-focused subjects, including release tags such as `v1.7` and concise Chinese descriptions. Keep each commit scoped to one change and use an imperative summary. Pull requests should explain behavior and safety impact, identify tested protocol modes, list build/manual verification steps, and note configuration changes. Link relevant issues and include screenshots for visible UI changes; do not commit generated `build/` artifacts.
