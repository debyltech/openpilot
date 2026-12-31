# NAP Developer Docs

Documentation for contributors working on NotAutopilot. These are NAP-specific — upstream openpilot docs live in `docs/` (comma.ai).

## Start here

- **[contributing.md](contributing.md)** — branch structure, pre-push checklist, submodules, how to submit bugs
- **[architecture.md](architecture.md)** — Pre-AP Model S design overview: standalone safety model, radar emulation, pedal interceptor
- **[safety-model.md](safety-model.md)** — panda safety invariants for the Pre-AP target
- **[engagement.md](engagement.md)** — stalk FSM, pedal-vs-no-pedal engagement paths, brake behavior
- **[openpilot-1.0.md](openpilot-1.0.md)** — what openpilot 1.0 changed for NAP: always-on model speed, safety copies, cereal ids, install
- **[drive-stats.md](drive-stats.md)** — drive statistics and badges: what counts as self-driven, a takeover, a turn, and why
- **[auto-high-beams.md](auto-high-beams.md)** — when high beams are asked for, the lever, how they could be switched, test results
- **[jetlink.md](jetlink.md)** — comma's big driving model on a Mac or other computer over USB-C: setup, parts, updating

## Layout

```
openpilot-nap/
├── docs/            # upstream openpilot docs (comma.ai)
├── docs-nap/        # ← you are here
├── opendbc_repo/    # submodule: NotAutopilot/opendbc fork
├── panda/           # submodule: commaai/panda (tracked upstream)
├── selfdrive/
└── ...
```

The Pre-AP car port lives in `opendbc_repo/opendbc/car/tesla/preap/` and the standalone panda safety mode in `opendbc_repo/opendbc/safety/modes/tesla_preap.h`.
