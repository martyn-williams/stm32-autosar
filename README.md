# STM32 AUTOSAR ECU simulation

Run an AutoAS-based STM32F407 firmware image in Renode to exercise ISO-TP payload reversal, UDS diagnostics, persistent serial-number storage, and a CAN-to-LIN gateway. The host bridge exposes the simulated buses through socketcand on loopback.

## Build the firmware

Use Python 3.9 or newer, Git, and an Arm bare-metal GCC toolchain with newlib-nano. The verified toolchain is xPack Arm GNU GCC 15.2.1. Put `arm-none-eabi-gcc` on PATH or set `ARM_CC` to its executable path.

```sh
./scripts/dependencies.sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
./build.sh
```

The dependency script checks out pinned source revisions and applies the project's AutoAS changes. The build regenerates configuration from `config/*.json` and links `build/reverse.elf` using `stm32.ld`. Set `PYTHON` to use a separate Python environment.

## Run the simulation

With Renode installed, run `./simulate.command` in a terminal. The launcher accepts a `RENODE` executable path and also supports the original sibling macOS app layout. From a second terminal, run the integration suite.

```sh
python3 verify.py
```

The suite exercises CAN and LIN traffic, diagnostic sessions, flash upload, the activity LED, and serial-number persistence across restarts. Add `--full-upload` for a byte-for-byte transfer of the entire image. The bridge listens on port 29537 by default. Set `STM_AUTOSAR_BRIDGE_PORT` in both terminals to change it. Restart tests use the next port. Set `STM_AUTOSAR_NVM_FILE` to choose a persistence file. On macOS, `SavvyCAN.command` initializes a local viewer profile. Set `SAVVYCAN` to the viewer executable if installed elsewhere.

## Host tests and static analysis

After dependency setup and configuration generation, run Google Test with a host C/C++ compiler and CMake 3.20 or newer. CMake uses an installed Google Test package or fetches the pinned upstream revision.

```sh
cmake -S tests -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

These host tests cover the Reverse service's reception-size limits, state transitions, chunked reversal, retry handling, and invalid chunk rejection. They do not replace the Renode integration suite.

Use Cppcheck with its MISRA C:2012 add-on to analyze every project C translation unit in `src/` with the firmware defines and include paths. The scan includes referenced headers, uses a 32-bit platform model and returns a nonzero exit code on findings. Set `MISRA_ADDON` if your distribution requires the path to `misra.py`.

```sh
.venv/bin/python -m pip install cppcheck==1.5.3
PATH="$PWD/.venv/bin:$PATH" ./scripts/misra.sh --xml --xml-version=2 2>build/misra.xml
```

The Python package above supplies Cppcheck 2.22.0. Automated rule coverage is partial. The initial scan reported findings and an unresolved array size in `src/Uds.c`. A compliance assessment requires reviewing diagnostics, deviations and rules outside the tool's coverage.

See [firmware design](DESIGN.md) for task timing and data flow, and [simulation configuration](config/README.md) for service IDs, addressing and schedule tables.
