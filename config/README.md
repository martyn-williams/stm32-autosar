# STM32F4 simulation configuration

These defaults are for the Renode STM32F407 simulation only. The COM networks
have no PDUs, and the CanNm, LIN, J1939Tp, DEM, and XCP route/service tables
remain inactive unless their matching hardware and PDU routes are configured.
Their timing and sizing defaults make the generated module configuration
explicit without creating bus traffic.

## UDS

DCM runs on bus0: physical requests on `0x7E0`, functional requests on `0x7DF`
(single frame only), responses on `0x7E8`. The application callbacks are in
`src/Uds.c`.

| Service | Function | Sessions |
| --- | --- | --- |
| `0x10` | Session control: default `01`, programming `02`, extended `03` | all |
| `0x3E` | Tester present | all |
| `0x22 F189` | Read version number | all |
| `0x22 F18C` | Read serial number | all |
| `0x2E F18C` | Set serial number: 16 printable ASCII bytes, stored through NvM | extended |
| `0x35/36/37` | Upload from the firmware image in flash (format `00`) | programming, extended |

SecurityAccess is not configured, so these services are not access protected.

## can3 to lin1 gateway

UDS requests on `0x501` on can3 are forwarded to the LIN slave with NAD 5 on lin1
and its responses come back on `0x509` (also the ID of the gateway's flow control).
Requests and responses can have up to 1024 bytes.

| Schedule table | Frame | Used |
| --- | --- | --- |
| `UDS_REQ` | `0x3C`, master request | from a complete request on can3 until its last frame is on LIN |
| `UDS_RESP` | `0x3D`, slave response | afterwards, until the next request |

No schedule runs before the first request. The gateway sends no response-pending of
its own, so a tester has to allow for the LIN time: 20 ms per frame of 6 data bytes,
in each direction. `src/LinGw.c` does the switching and `src/Lin_Stm32.c` is the LIN
driver on USART2 at 19200 baud.

Every forwarded request flashes the LED on PD13 (`Dio` channel 1) for 100 ms. Renode has
no LED to look at, so `bridge.py` prints each change of that pin in the terminal of
`./simulate.command`.

Simulation only: the STM32F407 has no third CAN controller, so `sim.resc` adds one at
the address of CAN3 on the STM32F413. The slave is simulated in `bridge.py`, and
`bridge.py` also shows lin1 as a bus, with an empty `0x3D` frame for a poll that nobody
answers. Renode's UART has no LIN break, so frames start at the sync byte there.

The CSM AES key is a public test vector used only to initialize the crypto
primitive. It is not a secret and must never be reused in production. The
SecOC freshness provider is likewise a dummy simulation value and is not
connected to any secured PDU.

The flash defaults map the simulated Fee banks into Renode external memory
starting at `0x60000000`; they are not physical STM32F4 flash settings.
`bridge.py` mirrors that memory to `nvm.bin` next to `sim.resc`, which is what
keeps the serial number across Renode restarts. Delete the file for blank NV
memory. `STM_AUTOSAR_NVM_FILE` selects a different file.
