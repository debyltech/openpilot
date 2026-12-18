#!/usr/bin/env python3
"""Run logged drives through the drive statistics counter. Reads rlogs, writes nothing.

  scripts/nap/replay_drive_stats.py [-v] <drives folder>/000000d6--aa7e7d32d1 ...
"""
import argparse
import glob
from multiprocessing import Pool

from openpilot.selfdrive.drivestats.counter import DriveCounter, Latest, self_driven, takeovers
from openpilot.selfdrive.drivestats.drivestatsd import SERVICES, update_latest
from openpilot.selfdrive.drivestats.store import MILE
from openpilot.tools.lib.logreader import LogReader


def replay(route: str) -> tuple[str, dict, list]:
  events, start, latest = [], None, Latest()
  counter = DriveCounter(lambda t, k, n: events.append((t - start, k, n)))
  pending = []
  for path in sorted(glob.glob(f"{glob.escape(route)}--*/rlog.zst"), key=lambda p: int(p.split("--")[-1].split("/")[0])):
    for m in sorted(LogReader(path), key=lambda m: m.logMonoTime):
      w = m.which()
      if w == "carState":
        start = start or m.logMonoTime * 1e-9
        pending.append(m)
      elif w in SERVICES:
        update_latest(latest, w, getattr(m, w))
        if w == "modelV2":  # as drivestatsd: wakes at 20 Hz, reads every carState since
          for c in pending:
            counter.update(c.logMonoTime * 1e-9, c.carState, latest)
          pending = []
  return route, counter.d, events


if __name__ == "__main__":
  parser = argparse.ArgumentParser()
  parser.add_argument("-v", action="store_true", help="print every event with its time")
  parser.add_argument("routes", nargs="+")
  args = parser.parse_args()
  with Pool() as pool:
    for route, d, events in pool.imap(replay, args.routes):
      by_time, steering_only = d["s_self"] / max(d["s"], 1), d["m_steer"] / max(d["m"], 1)
      print(f"{route.split('/')[-1]}: {self_driven(d):.1%} of {d['m'] / MILE:.1f} mi (by time {by_time:.1%}), {steering_only=:.1%}, takeovers={takeovers(d)}")
      print("  ", {k: v for k, v in d.items() if isinstance(v, int) and v})
      if args.v:
        for t, k, n in events:
          print(f"   {t:7.1f} s {k}{' (recounted)' if n < 0 else ''}")
