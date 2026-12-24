# AgIsoImplementBase

A base for ISOBUS implements on [AgIsoStack++](https://github.com/Open-Agriculture/AgIsoStack-plus-plus). You write the machine, the base does what every implement has to do on the bus.

> ⚠️ **Early version.** It is tested on a virtual bus on a PC. It has not run on an ECU or on a machine yet, and it is not AEF certified. The base prepares for a conformance test, but every machine has to pass it on its own.

## What you write

One class, made from [`agiso::Implement`](include/agiso_implement/implement.hpp). The comments there say what is mandatory.

| | Functions |
|---|---|
| **Mandatory** | `identity()`, `capabilities()`, `enter_safe_state()`, `tick()` |
| With a Task Controller | `geometry()`: connector, offsets, sections and their widths, section control, work switch |
| With a Virtual Terminal | `object_pool()`, `on_vt_event()`, `on_vt_connected()` |
| For your own values in the TC | `extend_ddop()`, `tc_read()`, `tc_write()` |

What is missing does not compile, or `start()` refuses it and says what it is.

## What the base does

- **Address and NAME**, and it tells you the address so you can save it
- **Diagnostics:** ECU, software and product identification, certification, functionalities, DM1, DM2, DM3
- **Device description (DDOP)** from the geometry, with a structure label that changes with it
- **Section control:** the operator, the work switch and the TC decided into one `in.sections`
- **Area counter**
- **Tractor speed**
- **Safe state** when the VT, the tractor or the address is lost, and with the *Stop all implement operations* button

`tick()` gets everything in one struct. A simple machine only copies `in.sections` to its valves.

## Two rules

1. **Nothing moves unless `in.operating` is true.** It is off after the start and goes off with every reason for the safe state.
2. **Only the operator switches it on**, with `request_operation(true)` from a key. A connection that comes back, a released stop button or the TC never does.

## Start a new machine

Copy [`template/`](template), and go through every `CHANGE:` in it. The template has four sections, a work switch and a rate.

```
cmake -S . -B build
cmake --build build --config Release --parallel
ctest --test-dir build -C Release -j 8
```

`TemplateMachine 127.0.0.1:30002` runs it on a CANlink hub or adapter. After a change in `template/tools/make_pool.py` run it to make the screen again.

On an ECU, call `ImplementRuntime::update()` from one task, every 50 ms or more often, after `CANHardwareInterface::start()`.

## Requirements and tests

[docs/CHECKLIST.md](docs/CHECKLIST.md) lists what the standard wants, where it is done and which test proves it, and also what is **not** done yet.

## License

MIT, see [LICENSE](LICENSE).
