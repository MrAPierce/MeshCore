# Track repeater

A MeshCore repeater that also listens for Track tags. It works as a normal MeshCore repeater, and in daylight it scans for the Bluetooth LE adverts that Track tags send, keeps the encrypted records in flash, and hands them to the Track collection service when asked.

Build, from `firmware/meshcore`:

```
pio run -e RAK_4631_track_repeater
pio run -e Heltec_v3_track_repeater
pio test -d examples/track_repeater
```

The tests live in `test/` here and run as a small project of their own (`examples/track_repeater/platformio.ini`), because PlatformIO reads one test folder per project. The firmware environments leave `test/` and `.pio/` out of the build.

See `plan/repeater-tag-node-plan.md` in the Track repository for the design.

## Licences

This folder contains code under two licences.

| Part | Licence | Files |
|---|---|---|
| **Track** (written for Track) | **GPL-3.0-or-later** | Every file in this folder except `main.cpp`: `BleScanner.h`, `BleScannerEsp32.h`, `BleScannerNrf52.h`, `BleSettings.h`, `FlashEsp32.h`, `FlashLog.h`, `FlashNrf52.h`, `TagFlash.h`, `TagRecord.h`, `TagRequest.h`, `TagScanner.h` and `TrackRepeaterMesh.h` (the Track side of the node), and the tests in `test/`. Each carries an `SPDX-License-Identifier: GPL-3.0-or-later` header. The full text is in [LICENSE-GPL-3.0.txt](LICENSE-GPL-3.0.txt). |
| **MeshCore** (upstream) | **MIT** | `main.cpp`, which is MeshCore's `simple_repeater` `main.cpp` with five lines marked `// Track` that call into `TrackRepeaterMesh.h`, and the rest of MeshCore: the `simple_repeater` sources, `src/` and the board and variant files. The licence is in `firmware/meshcore/license.txt`: Copyright (c) 2025 Scott Powell / rippleradios.com. |

Notes:

- `main.cpp` stays under MeshCore's MIT licence and keeps its copyright notice. Track's changes to it are offered on the same MIT terms, so they can be contributed upstream if MeshCore wants them. The small hooks that Track adds to `examples/simple_repeater/MyMesh.{h,cpp}` are MeshCore files and are MIT in the same way.
- MIT is compatible with the GPL. A firmware image built from both parts combines them, so it is distributed under the GPL's terms as a whole. The MIT copyright and licence notice must still be kept with the MeshCore code.
- Third-party libraries that the build pulls in (for example the Bluetooth stacks and the radio drivers) keep their own licences and are not covered by this file.
- The copyright line on the Track files reads "Track contributors". It is not tied to one person, so anyone who contributes to these files is covered by it.
- This is a plain statement of how the code is licensed, not legal advice.
