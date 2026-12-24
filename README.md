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
| With a joystick (AUX-N) | `on_aux_event()`, `load_aux_assignments()`, `save_aux_assignments()` |
| With your own speed sensor, or order of the speed sources | `own_speed()`, `speed_order()` |
| With more than one language | `languages()`, `translate()` |

What is missing does not compile, or `start()` refuses it and says what it is.

## What the base does

- **Address and NAME**, and it tells you the address so you can save it
- **Diagnostics:** ECU, software and product identification, certification, functionalities, DM1, DM2, DM3
- **Device description (DDOP)** from the geometry, with a structure label that changes with it
- **Section control:** the operator, the work switch and the TC decided into one `in.sections`
- **Area counter**
- **Speed, direction and distance** with their source, from the tractor or from your own sensor
- **Simulated speed** to test a real machine on the spot, `simulate_speed()`
- **Languages:** the pool and the device description follow the VT, as many languages as you have
- **AUX-N:** the assignments, and a clear "it was activated just now"
- **Safe state** when the VT, the tractor or the address is lost, and with the *Stop all implement operations* button. An error in a mask stops the machine too

`tick()` gets everything in one struct. A simple machine only copies `in.sections` to its valves.

## Two rules

1. **Nothing moves unless `in.operating` or `in.service` is true.** The first is for work, the second for a calibration or test run on the standing machine. Both are off after the start and go off with every reason for the safe state.
2. **Only the operator switches it on**, with `request_operation(true)` or `begin_service()` from a key, or by lowering a machine with a ground drive. A connection that comes back, a released stop button or the TC never does.

## Try it without a machine

The template is also a virtual implement, 12 m wide with four sections. For Windows it is in the [releases](https://github.com/gunicsba/AgIsoImplementBase/releases).

1. Start a CANlink hub, and a terminal such as AgIsoVirtualTerminal on the same bus.
2. Start `TemplateMachine.exe --speed 10`, or `demo.bat` from the zip.
3. Press START on the terminal. The program prints when a section opens or closes.

| Option | |
|---|---|
| `127.0.0.1:30002` | The hub or adapter |
| `--speed 10` | Works on the spot as if it moved at 10 km/h, also with a standing tractor on the bus. Ends when the tractor moves. Without it START needs a tractor speed, as on a real machine |
| `--id 2` | For a second machine on the same bus |

Keys: `W` lifts and lowers the machine, `S` switches the simulated speed on and off, `+` and `-` change it, `Q` quits.

## Start a new machine

Copy [`template/`](template), and go through every `CHANGE:` in it. The template has four sections, a work switch and a rate.

```
cmake -S . -B build
cmake --build build --config Release --parallel
ctest --test-dir build -C Release -j 8
```

After a change in `template/tools/make_pool.py` run it to make the screen again.

On an ECU, call `ImplementRuntime::update()` from one task, every 50 ms or more often, after `CANHardwareInterface::start()`.

## AgOpenGPS

[`agopengps.hpp`](include/agiso_implement/agopengps.hpp) reads the speed and the sections from the UDP packets of AgOpenGPS. It is optional and off by default, and nothing in the base needs it.

## A newer version of the base

[CHANGES.md](CHANGES.md) tells what to change in a machine, step by step. It is written so that an AI agent can follow it.

## Requirements and tests

[docs/CHECKLIST.md](docs/CHECKLIST.md) lists what the standard wants, where it is done and which test proves it, and also what is **not** done yet.

## License

MIT, see [LICENSE](LICENSE).
