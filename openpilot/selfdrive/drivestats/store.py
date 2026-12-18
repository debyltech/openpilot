"""The drive statistics on the device: one param, {"total": lifetime sums, "drives": the last KEEP, newest last}."""
from openpilot.common.params import Params
from openpilot.selfdrive.drivestats.counter import COUNTS, DISTANCES

PARAM = "NAPDriveStats"
KEEP = 50
MILE = 1609.344  # m
SHORT = MILE / 4  # shorter moves count for life but aren't a drive
ATTENTIVE = 10 * MILE


def load(params: Params) -> dict:
  stats = params.get(PARAM)
  if not isinstance(stats, dict) or not isinstance(stats.get("total"), dict) or not isinstance(stats.get("drives"), list):
    return {"total": {}, "drives": []}
  return stats


def add_drive(stats: dict, d: dict, day: str | None) -> dict:
  """stats with the drive d added; stats itself stays as it was, so the drive in progress is added again at each save."""
  total = dict(stats["total"])
  for k in DISTANCES + COUNTS:
    total[k] = round(total.get(k, 0) + d[k], 1)
  if d["m"] < SHORT:
    return {"total": total, "drives": stats["drives"]}
  total["drives"] = total.get("drives", 0) + 1
  total["attentive_drives"] = total.get("attentive_drives", 0) + (d["m_self"] >= ATTENTIVE and not d["alerts"])
  total["longest_self"] = round(max(total.get("longest_self", 0), d["m_self"]), 1)
  drive = {"day": day, **{k: round(v, 1) for k, v in d.items()}}
  return {"total": total, "drives": [*stats["drives"], drive][-KEEP:]}
