# Apollo 11 Mission Control

## AI Notice

This project used Generative LLMs in the following ways:

Assistance in cross checking assembler mnemonics, generating documentation and formatting code.

## Build

Install SDL3 (3.2 or newer), CMake 3.21+, and a C++20 compiler with `std::format`
support. From the directory containing `native/`, with SDL3 discoverable:

```powershell
cmake -S native -B build -A x64
cmake --build build --config Release --parallel
.\build\Release\ApolloConsole.exe
```

If using vcpkg, add `-DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake`
to the first command (adjust the path). Install `sdl3:x64-windows` using vcpkg.
Keep the generated `data` directory beside the executable. For single-config
Linux builds, omit `-A x64` and use `./build/ApolloConsole`.

To compile the flight libraries and data utilities without the SDL3 SDK:

```sh
cmake -S native -B build-headless -DAPOLLO_BUILD_GUI=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-headless --parallel
```

## Command centre

Type commands in the SDL3 prompt and press Enter. `help` and `help-more` show
controls. The DSKY is driven by real flight-computer outputs in either mode.
The right-hand panel shows the experimental spacecraft state, live altitude
history, fuel, thrust, pitch, PIPA counts and the idealized range measurement.
Alarm words and downlink/jet-channel values are raw AGC telemetry (octal).

### Demonstration: P12 powered ascent

```
mission p12 rope
sim ascent
telemetry ascent.csv
run
```

At the V99N74 engine-enable prompt, issue `pro` (PRO is not auto-accepted).
The stored liftoff computer begins around a minute before ignition. With
`speed 1`, the engine-enable prompt appears around 56 simulated seconds.
The console can pause and step by one centisecond. `speed 10` is useful for
fast-forwarding, but pause around prompts to avoid missing them. `telemetry off`
closes the CSV. To compare, use `mission p12 native` and the same sequence.
This is a synthetic plant demonstration, **not** a historical lunar ascent.
The P12 state snapshot provides computer data, not a reconstructed spacecraft.

### Other controls

| Command | Action |
|---|---|
| `mission p63 rope` / `mission p63 native` | Load built-in PDI AGC snapshot; paused, plant disconnected |
| `sim descent` | Attach synthetic descent plant (15 km altitude, -15 m/s radial, 1680 m/s tangential) |
| `sim ascent` | Attach synthetic ascent plant (surface, zero velocity) |
| `sim ascent 100 0 0` | Specify altitude in m, radial and tangential velocity in m/s |
| `sim pitch 30` | Set ideal pitch in degrees relative to local outward vertical (positive toward prograde tangent) |
| `sim align 1 0 0 0 1 0 0 0 1` | Set the three orthonormal right-handed PIPA axes in plant coordinates |
| `sim throttle 0.5` | Manual DPS throttle fraction; APS remains fixed thrust |
| `sim auto on` | Experimental DPS DINC throttle-output adapter |
| `sim radar on` | Experimental ideal boresight LRALT feedback, rope mode only |
| `sim radar off` | Disable modeled LRALT feedback; mark range data unavailable |
| `sim off` | Disconnect plant; AGC continues independently |
| `telemetry path.csv` / `telemetry off` | Record a 10 Hz CSV; existing named file is overwritten |
| `run`, `pause`, `step`, `speed 1` | Simulation clock controls |
| `boot lm`, `boot cm`, `rope lm`, `rope cm` | Reset AGC and disconnect plant |
| `key V35E`, `pro`, `input CH WORD [MASK]`, `counter ADDR TYPE` | AGC/DSKY controls (channels and words octal) |
| `radar-load on` | Existing synthetic rendezvous-radar CPU load in Luminary rope mode |

A mission selection is not a complete mission script. The P63 snapshot begins
before powered descent and requires the correct crew procedures and external
spacecraft state. It has not been validated through ignition or touchdown.
State import/export is blocked while the plant is attached, because the plant
state is not included in an AGC checkpoint. After `sim off` an AGC-only save
is not a spacecraft checkpoint.

## Scope and verification

The plant integrates lunar central gravity using a fixed 0.01-second step,
velocity Verlet for translation, representative mass/fuel/exhaust values,
main-engine command from channel 011, cutoff, and a simplified 0.2-second DPS
throttle lag. It models planar motion around a spherical Moon with a manually
specified ideal pitch; it is **not** a six-degree-of-freedom LM rigid-body model.
PIPA feedback is proper acceleration integrated into 0.01 m/s pulses with
fractional residual carry. The synthetic platform frame starts as identity and
may be explicitly aligned; it is not automatically aligned to saved REFSMMAT.
The approximate auto-throttle path drains output counter 055 using DINC and
uses signed drive pulses, with an assumed host drain bandwidth. Its physical
calibration and complete descent behavior are not certified.

The ideal range sensor intersects the reverse thrust axis with the lunar
sphere. It does not reproduce the LM radar antenna geometry, terrain, antenna
position dynamics, Doppler beams or RR measurements. Optional rope-mode LRALT
encoding uses 0.3288792 m/count and the fivefold high-range scale. The original
radar gate requests the actual word; no fabricated radar interrupt is inserted.
No modeled RCS torque or CDU feedback is present; RCS output words are visible.

The spacecraft model is experimental; it has not been validated against a
complete historical trajectory. The SDL3 frontend requires a real SDL3 SDK.

The native executive remains a centisecond/atomic-job implementation; the
separate rope mode remains instruction-timed. The independent assembly audit,
P37's nine known numerical discrepancies, authentic ground-loaded
LAT(SPL)/ATIGINC data, historic radar-overload replay, full 6DOF coupling and
P63–P66/P12 complete trajectories remain unresolved.

## Source layout and formatting

All translation units are in `src/`; all headers are in `includes/`. Both
folders are flat, and filenames use PascalCase. The embedded processor and
flight data retain their original naming conventions. CMake builds the
application, its libraries and the fixed-memory image generator. The optional
`nassp_erasable INPUT OUTPUT` utility converts a NASSP AGC memory block into a
raw erasable-memory image. Licensing notices are at the project root.
The `.clang-format` file defines the formatting style.

The mission presets and genuine onboard AGC diagnostic programs remain
available. Development-only test executables, oracle data and automated
regression targets are not distributed in this application-only package.
