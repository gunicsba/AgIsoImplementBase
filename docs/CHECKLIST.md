# Checklist

The sources are the ISO 11783 parts. **The AEF guidelines have not been gone through yet**, so this list is not complete for a conformance test.

## Done by the base

| Requirement | Source | Test |
|---|---|---|
| The ECU can change its address | ISO 11783-5:2019, 4.2 | – (in the stack) |
| ECU identification, software identification, certification, diagnostic protocol, functionalities, product identification on request | ISO 11783-12:2019, 6.2, 6.5, Annex B | `diagnostics` |
| Active and previously active faults, DM1 and DM2 | ISO 11783-12:2019, B.6, B.7 | `faults` |
| Clearing previously active faults, DM3 | ISO 11783-12:2019, B.8 | – (in the stack) |
| Safe state when the VT Status is missing for 3 s | ISO 11783-6:2018, 4.6.9 | `vt_loss` |
| New connection to a TC that was silent for 6 s | ISO 11783-10:2015, 6.6.3 | `tc_sections` |
| Safe state when the communication with the tractor is lost, no unexpected start | ISO 11783-9:2012, 4.7 | `tractor_loss`, `vt_loss`, `stop_button` |
| *Stop all implement operations* | PGN 0xFD02 | `stop_button` |
| With a ground drive only a new lowering starts the work again after the safe state | Our choice, from ISO 11783-9:2012, 4.7 | `ground_drive` |
| The simulated speed is off after the start, and ends when the machine moves | Our choice | `simulation` |
| Stop after an error in a mask | Our choice, the message is in ISO 11783-6:2018, H.14, H.16 | `screen` |
| A held key counts as released after 300 ms | ISO 11783-6:2018, H.2, J.7.9 | `service` |
| A speed that is an error or not available is not 0 km/h | Our choice | `distance` |
| Auxiliary functions: assignments, activation from the counter in value 2 | ISO 11783-6:2018, J.7, Table J.5 | `auxiliary` |
| Language of the operator, in the object pool and the device description | Our choice, the language comes from the VT | `languages` |

The 1.5 s until a missing speed means a lost tractor is our choice, the standard gives no number for it.

## Your part, the base can't check it

- [ ] `enter_safe_state()` really makes the machine safe, also when the hydraulics or a sensor is faulty
- [ ] The outputs are safe while the ECU boots, resets, or has no power
- [ ] A watchdog restarts the ECU when `update()` stops being called
- [ ] The identity number is different on every unit, and the manufacturer code is your own
- [ ] The home screen shows that the machine obeys *Stop all implement operations*
- [ ] A movement on the standing machine uses `begin_service()`, and is safe when the speed is unknown
- [ ] Faults of the machine are reported with `set_fault()`
- [ ] The saved address comes back as `Identity::preferredAddress`

## Not done yet

- Storing settings and area. The AUX-N assignments are handed to the machine, which has to store them
- Moving to another VT or TC (ISO 11783-6, 4.6 and ISO 11783-10, 6.7.1)
- Asking the tractor to keep the power on after the key is switched off
- Units: the device description is always metric
- More than one boom, and sections that report another state than the commanded one
- The generations in the functionalities message are all 1, as in the examples of the stack
- A build for an ECU in the CI. The sources are only checked without RTTI, as ESP-IDF builds them by default
