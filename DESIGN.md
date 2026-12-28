# Firmware design

## Startup and scheduling

Renode's `sim.resc` loads the ELF into the simulated STM32F407 and points the vector table at flash. The reset handler in `src/ecu.c` copies initialized data, clears BSS, creates the ECU task and starts FreeRTOS. The task initializes network memory and EcuM, enables communication and wakes LIN. It repeatedly calls the fast basic-software service. A millisecond tick drives the 10 ms basic-software and gateway calls.

## Bus routes

| Input | Processing | Output |
| --- | --- | --- |
| CAN1, 0x701 | CanTp and PduR deliver a complete request to Reverse | Reversed payload on CAN2, 0x801 |
| CAN1, 0x7E0 or functional 0x7DF | CanTp and DCM dispatch diagnostic callbacks | UDS response on CAN1, 0x7E8 when applicable |
| CAN3, 0x501 | CanTp, PduR and the LIN gateway forward a diagnostic request to slave NAD 5 | LIN request frame 0x3C, response poll 0x3D, reply on CAN3, 0x509 |

The reverse service owns one 4,095-byte buffer. It accepts one reception at a time, reverses the bytes after successful completion and serves response chunks until transmit confirmation. The host tests compile this C implementation and substitute the PduR transmit function at the link boundary.

The gateway has a 1,024-byte request limit. It switches LIN schedules after the request finishes, and flashes PD13 for 100 ms per forwarded request. Renode adds CAN3 to the STM32F407 platform. The bridge supplies the LIN slave and reports LED changes. These platform extensions matter when interpreting simulator results.

The GoogleTest target is a host-side unit test for the Reverse service only. It checks reception ownership and size limits, chunked payload handling, retries, and recovery after rejected chunks or transmit failures. ECU scheduling, gateway behavior, and peripheral integration are exercised by `verify.py` in Renode instead.

## Persistence and configuration

The diagnostic serial-number write goes through NvM to Fee and the simulated flash interface. The bridge mirrors backing memory to a host file, which allows a new emulator process to recover the serial number. Integration restart tests select their own temporary persistence file.

Edit JSON in `config/` to change protocol routing and diagnostic definitions. The generators emit C tables under `config/GEN/`. Board-specific code in `src/` connects AutoAS to controller registers and simulated storage. The build links this code with AutoAS, FreeRTOS, lwIP and Mbed TLS. The dependency revisions and local AutoAS delta live in `scripts/`; the numbered patches at the repository root document earlier firmware changes.
