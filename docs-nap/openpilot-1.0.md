# NAP on openpilot 1.0

What changed for the pre-AP port when NAP moved from v0.11.2 to openpilot 1.0 (branch `merge-v1.0`, Dec 2026).

## Longitudinal

- **Experimental mode is gone** upstream (`ExperimentalMode` param, `selfdriveState.experimentalMode` deprecated), and
  with it NAP's dynamic experimental (model below 35 mph, blinker, red-light takeover) and the open-road hold.
- **The model's speed is always on.** The planner takes the lowest of the MPC (leads), cruise and the model's own
  accel (e2e), so the set speed is a maximum. Pre-AP gets it with the pedal (`openpilotLongitudinalControl`).
- Kept on top, pre-AP only: the speed-limit cap and sign mode (`v_cruise = min(v_cruise, cap)` also binds the model),
  the yellow "limit ahead" slowing (`a_min` of `get_cruise_accel`, except under forceDecel), NAPFollowDistance, and
  two gates on the model's candidate: **co-op launch** (lift off the brake at a stop = go) and **follow hold** behind
  a steady lead. Upstream's CurveSpeed (-0.5 m/s² in curves) and AccelBoost now apply to pre-AP too.

## cereal

- `OnroadEvent`: `pedalCruiseEnabled` @105 → **@120**, `pedalCruiseDisabled` @106 → **@121** (upstream took 105/106).
  Older logs decode 105/106 as upstream's `startupCruiseCanceled`/`sleepWarning`.
- `LongitudinalPlan.napAccelBoost @48` (AccelBoost total); upstream's `accelBoost @40` is deprecated.

## Panda safety

Every hook runs twice, on safety copies A and B; a mismatch is a `safetyRedundancy` fault. All `tesla_preap` and
`tesla_legacy` state lives in `SafetyState`/`SafetySetup`, so both copies decide alike. See
[safety-model.md](safety-model.md#two-safety-copies-openpilot-10).

## Models and install

- Model files come from comma's Hugging Face bucket via `tools/lfs.sh`, not git LFS. After the usual
  `git reset --hard` + submodule update the car must run
  `./tools/lfs.sh pull --exclude 'openpilot/selfdrive/modeld/models/big_*'`; `driving_supercombo.onnx` must then be
  69699274 bytes (a ~130 byte file is still the pointer). The first 1.0 boot flashes AGNOS 20.8.
- `openpilot/selfdrive/speedsign/models/**` stays a plain git file (`.gitattributes` override of `*.npz` LFS).
- tinygrad fixes every GPU context at KGSL priority 8; the sign reader patches its own to 15
  (`speedsign/model.py: lower_gpu_priority`), so it still yields to modeld and DM.
- mapd (Go, own msgq) reads `NUM_READERS` from `msgq_repo/msgq/msgq.h` at start, so 1.0's 15 → 25 readers needs no
  new binary.
- Tests: 1.0 ships no pytest; `uv pip install --python .venv/bin/python pytest` after `uv sync`.
