# Jetlink: comma's big driving model on a computer

[Jetlink](https://github.com/zoompilot/jetlink) (MIT) runs the big model on a Mac, PC, Jetson or phone on the comma's
USB-C port. Submodule `jetlink_repo`, pinned at **v0.12.1**: openpilot 1.0 needs v0.12.0 or newer, because 1.0 swaps the
small model's state buffers every frame and older versions cleared only one of the two on a hand-back
(`test_a_hand_back_starts_our_small_model_from_no_memory`). Off by default; with it off nothing changes.

| Part | Where |
| --- | --- |
| Adapter (API 4, early warp) | `openpilot/jetlink_adapter.py` |
| Port owner `jetlinkd` (restarts; never blocks engaging) | `system/manager/process_config.py` |
| Join, hand-back | `selfdrive/modeld/modeld.py` |
| "Big Model Ready / Driving / Lost" | `selfdrive/selfdrived/selfdrived.py`, `events.py` |
| Setting and status | comma 4: car setup > jetlink, and the chestnut icon (`ui_state.py`) |
| Tests | `system/manager/test/test_jetlink.py` |

Left out: the Jetson's power-off with the comma (`shutdown_step`), and the setting on the comma 3X.

## Setting up with a Mac

1. Mac (Apple silicon, macOS 15+): install the app of the same release as the submodule and wait for "Waiting for comma".
2. Comma, parked and powered by the car: car setup > jetlink > usb, reboot. ADB goes off, as both need the port.
3. USB 3 USB-C data cable between them. Stay parked and online until the icon is green and car setup > jetlink status
   says prepared: the first time the model (about 0.8 GB) is downloaded and built. The app should say USB 3, about
   20 frames per second and no slow frames.
4. The small model drives first. The big one takes over only while openpilot is fully off (steering too), then engage again.
   If the cable or Mac drops out, the small model carries on, still engaged, with an alert: be ready to take over.

Log on the comma: `/data/log/jetlink-owner.log`.
To update: read the **Forks** notes in its `CHANGELOG.md`, move the submodule to the new tag, run the tests, update the app too.
