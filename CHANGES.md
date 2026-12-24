# Changes, for the machines built on this base

This list is written for the AI agent (or the person) that moves a machine to a newer version of the base. The newest version is on top.

## How to use it

1. Find the version the machine uses now: search it for `AgIsoImplementBase` in `CMakeLists.txt` and `platformio.ini`. The commits are in the headings below.
2. Go through **every** version between that one and the new one, from the older to the newer.
3. **Must change** first, all of it, until the machine builds. Then read **Behaves differently**, because the compiler does not find those. **Can change** is optional: ask the owner before you replace working code of the machine with it.
4. Pin the new commit **everywhere** the old one was. A PC build and a firmware build often pin it separately, and the AgIsoStack++ version has to be the one in the `CMakeLists.txt` of this base.
5. Do the checks at the end, and tell the owner which ones you could not do.

Rules that hold in every version, also when a build error seems to ask for something else:

- Drive outputs only while `Inputs::operating` or `Inputs::service` is true.
- Call `request_operation(true)` and `begin_service()` only from something the operator has just done. Never from a reconnect, a TC value, a timer or a repeated "still held" message. With `Capabilities::groundDrive` the base does it itself when the machine is lowered.
- Do not weaken `enter_safe_state()` to make a test pass.
- Do not switch on a capability that the machine has not finished.
- The comments in `include/agiso_implement/implement.hpp` are the reference. If this list says something else, they are right.

## 0.3.0

From 0.2.0, commit `3d4d0f9c40abff7b509e4d93b58c0a4788728bdf`. The AgIsoStack++ version is the same.

### Must change

| Search for | Do |
|---|---|
| `switch` over `agiso::SpeedSource` | Add `SpeedSource::Simulated`. |

### Behaves differently

- **A gap in the speed messages of up to 1.2 s keeps the last speed,** so 2 messages per second are enough, even if one gets lost. In 0.2.0 `in.speed_kmh` was empty after 300 ms, so the metering could stutter. `TractorLost` still comes 1.5 s after the last speed. If the machine filters such gaps itself, that can go.

### Can change

**An order of the speed sources.** Return it from `speed_order()`, best with a setting for the operator, for example `{ Own, Ground, Gps, Wheel }`. The first one with a valid speed is used. Return the sensor of the machine or AgOpenGPS from `own_speed()`. An override of `choose_speed()` that only tries the sources one after the other can go, but it still works.

**Simulated speed, to test a machine on the spot.** `runtime.simulate_speed(10.0f)` makes the machine work as if it moved at 10 km/h, whatever speed is on the bus. `simulate_speed(std::nullopt)` switches it off.

- Offer it in the service menu, the web page or the PC program of the machine, with an input for the speed. It returns false while the machine moves or operates, tell that to the operator.
- The outputs work for real: seed, liquid or potatoes come out. Say so next to the key.
- Show it on the main screen while `in.speedSource == agiso::SpeedSource::Simulated`.
- Take the speed from `in.speed_kmh` and `in.distance_m` everywhere. A part that reads the bus or a sensor by itself does not see the simulation.
- Do not save it and do not switch it on at the start. It ends by itself above 1 km/h of real speed, and switches `operating` off.
- The area counter of the base stands meanwhile. If the machine has counters of its own, do the same with them.
- A simulation that the machine already has can be replaced with this one.

`template/main_pc.cpp` has it as an option and as keys, and there is an exe of the template in the releases.

## 0.2.0

From 0.1.0, commit `9be1820303571cc7cd0953d025d4ff249555f408`. The AgIsoStack++ version is the same, `7518c62923f8c50c0eab045ce35b8e454d04ac15`.

### Must change

| Search for | Do |
|---|---|
| `object_pool() const` | Change to `object_pool(const std::string &language) const`. With one language, ignore the argument. |
| `extend_ddop(` with one argument | Add a second one, `const std::string &language`. With one language, ignore it. |
| `in.sectionsAutomatic` | Use `in.sectionSource != agiso::SectionSource::Operator`. |
| `switch` over `agiso::SafeReason` | Add `SafeReason::ScreenError`. The outputs go to the same safe state as with the others. |
| `#include` of `implement_runtime.hpp` that was also used for `isobus::SpeedMessagesInterface` | Include `isobus/isobus/isobus_speed_distance_messages.hpp` yourself, or better, see *Speed source* below. |

Every override needs the `override` keyword. Without it a function with the old arguments still compiles, but is never called.

### Behaves differently

- **A speed that is an error or not available is now no speed.** In 0.1.0 it was 0 km/h, because the stack gives 0 for it. `in.speed_kmh` is empty then, and after 1.5 s the machine goes to the safe state with `TractorLost`, if `safeStateWithoutTractorSpeed` is on. Check every `speed_kmh.value_or(0)`: "no speed" must not mean "standing still" where that allows a movement.
- **An error in a mask stops the machine.** The VT reports it when it can't show a mask, so STOP may not be visible. `enter_safe_state(SafeReason::ScreenError)` runs once, and the operator can start the machine again.
- **More than one sender of the same speed:** the base stays with the first one until it is silent for 300 ms.

### Can change

Each one replaces code that machines had to write for themselves. The first column tells how to find that code.

| If the machine has | The base now has |
|---|---|
| its own distance counter, or speed × time | `in.distance_m`, since the previous `tick()`. Always positive, and right over the overflow and the restart of the counter. Add it up, do not use it as a speed: it comes in steps of about 100 ms. |
| a check for driving backwards | `in.direction`. It can be `Unknown`: not every tractor sends it. Decide with the owner what the machine does then. |
| its own `SpeedMessagesInterface` to show the source | `in.speedSource`, and `in.speeds` with every speed on the bus. The interface of the stack gives 0 for a speed that is not available, so a check like `get_machine_speed() <= 0xFAFF` never finds a broken one. |
| its own wheel sensor, GPS or AgOpenGPS speed | `choose_speed()`. Return `SpeedSource::Own`, with `distance_m` if the sensor counts pulses. |
| a listener on `get_vt_change_active_mask_event_dispatcher()` | Remove it. The safe state comes from the base, and `on_vt_screen_error()` tells the objects, from the thread of `update()`. |
| a comparison with `get_active_working_set_master_address()` | `in.screenShown`. |
| a motor that turns on a standing machine: calibration, test run, filling, folding | `begin_service()` and `in.service`, see below. |
| `CONFIG_COMPILER_CXX_RTTI=y` because of the base | Not needed by the base. Remove it only if nothing else in the firmware uses `dynamic_cast` or `typeid`. |
| more than one language | `languages()`, `translate()` and the `language` arguments. As many as you like. Each needs its own `ObjectPool::version`, and the same object ids. A change waits until the machine stands. |
| its own scaling of the object pool | `ObjectPool::ownScaling` and `read_object_pool()`. This is the only function called from the CAN thread. |
| a joystick (AUX-N) | `Capabilities::auxFunctions`, `on_aux_event()`, `load_aux_assignments()`, `save_aux_assignments()`. Start or toggle with `event.activated`, never with `value1`. |
| sections switched by AgOpenGPS over the network | `external_sections()`, and `request_automatic_sections(true, SectionSource::External)`. |
| AgOpenGPS packets over UDP | `agiso_implement/agopengps.hpp`. It is **off** until `set_enabled(true)`, so make it a setting of the machine. Nothing in the base uses it. Keep it in one place, because it will go away one day. |
| a ground drive: no motor, but clutches or section valves | `Capabilities::groundDrive`. Lowering the machine switches `operating` on, so remove any START key or "always on" code for this drive. `in.sections` drives the clutches. After the safe state the operator lifts the machine for at least 0.5 s and lowers it again. If the drive is a setting of the machine, return it from `capabilities()` and restart the runtime when it changes. |
| no outputs at all, it only reports | `Capabilities::documentationOnly`. Sections and area follow the work switch, `operating` and `service` are never on. |
| a hitch hook, clevis, Piton and so on, or a steering drawbar | More `Connector` values, and `Geometry::pivotX_mm`. |

#### Movement on a standing machine

There are two modes:

- `Service::WhileHeld`: the operator holds a key. Call `begin_service()` for the press and `hold_service()` for every "still held". It ends 300 ms after the last one.
- `Service::WhileScreenShown`: it runs until `end_service()`. It ends by itself when the VT shows another machine, because STOP is not within reach then.

```cpp
void Machine::on_vt_event(const agiso::VtEvent &event)
{
	using Action = agiso::VtEvent::Action;
	if (KEY_FILL == event.key)
	{
		if (Action::ButtonPressedOrLatched == event.action)
			runtime->begin_service(agiso::Service::WhileHeld);
		else if (Action::ButtonStillHeld == event.action)
			runtime->hold_service();
		else
			runtime->end_service();
	}
}

void Machine::tick(const agiso::Inputs &in)
{
	motor.set(in.service ? FILL_SPEED : (in.operating ? work_speed(in) : 0));
}
```

`begin_service()` returns false while the machine is operating or moves faster than 0.5 km/h, with the stop button pressed, and with `documentationOnly`. Every reason for the safe state ends it. **An unknown speed does not stop it**, so if the machine needs to know that it stands, check `in.speed_kmh.has_value()` too.

If the machine used `request_operation(true)` for its calibration, move it to `begin_service()`, and check that nothing else in the calibration waits for `in.operating`.

### Check it

- [ ] The machine builds without a new warning, on the PC and for the ECU
- [ ] The old commit is not in any file any more
- [ ] Its own tests pass
- [ ] It connects to a VT, and START and STOP work
- [ ] With the VT unplugged while working, the outputs switch off, and stay off when it is back
- [ ] If the service movement was changed: it stops when the key is released, when the VT shows another machine, and with the stop button

## 0.1.0

Commit `9be1820303571cc7cd0953d025d4ff249555f408`. The first version.
