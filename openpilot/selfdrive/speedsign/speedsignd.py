#!/usr/bin/env python3
"""speedsignd: reads US speed-limit signs (MUTCD R2-1) from the road camera. NAP.

Publishes speedSign: the last accepted sign (held for the drive; plannerd decides when a road change ends it) and every
detection with its read. It feeds the speed-limit sign and sign mode's set speed.
Runs onroad while NAPSpeedLimits is "show" or "cruise".
GPU work runs at KGSL priority 15, below modeld and DM (12), and pauses while the device isn't thermally ok or
modeld drops frames.
A sign is accepted after MIN_VOTES confident reads of one value on one tracked sign, with at least VOTE_SHARE of the
track's confident reads agreeing. 5 Hz while searching, 10 Hz while a sign is tracked (a sign stays readable ~1 s).
"""
import os
import time
from collections import Counter

from openpilot.common.hardware import AGNOS

if AGNOS:
  # modeld's flags: without IMAGE, tinygrad emulates fp16 as fp32 on QCOM (6x slower here)
  os.environ.update(DEV='QCOM', QCOM_PRIORITY='15', IMAGE='1', FLOAT16='1', OPENPILOT_HACKS='1', NOLOCALS='1', JIT_BATCH_SIZE='0')

import numpy as np

from openpilot.cereal import log, messaging
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import _os_config, get_view_frame_from_calib_frame, vp_from_ke
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.selfdrive.speedsign import model as M

MODEL_PATH = os.path.join(os.path.dirname(__file__), 'models', 'speedsign.npz')
DET_THRESH = 0.3
SIGN_MIN, VALUE_MIN = 0.95, 0.9    # a read counts as a vote above both
MIN_VOTES, VOTE_SHARE = 4, 0.8     # 3 let a shop sign (as 25) and a blank white sign (as 30) through on the replays
MAX_GAP = 20                       # frames (1 s at 20 fps) a track survives without a detection
SEARCH_STEP, TRACK_STEP = 4, 2     # every Nth camera frame: 5 Hz / 10 Hz
REPEAT_GAP = 100                   # frames (5 s): the same value again this soon is the same sign, its track split
DEFAULT_VP_Y = 456.                # Stage B's median horizon row before calibration is in
THERMAL_OK = log.DeviceState.ThermalStatus.ok


class Track:
  _next_id = 1

  def __init__(self, box, frame):
    self.box, self.frame, self.votes, self.accepted = box, frame, Counter(), False
    self.id = Track._next_id
    Track._next_id += 1


class SignTracker:
  """Detections -> tracks (one physical sign) -> an accepted value once the votes agree. Pure python."""
  def __init__(self):
    self.tracks: list[Track] = []
    self.last = (-REPEAT_GAP, 0)  # (frame, value) of the last accepted sign

  @staticmethod
  def _cost(t: Track, b, frame: int) -> float:
    """Centre distance in track widths; inf unless the size fits and the gap is plausible."""
    w, tw = b[2] - b[0], t.box[2] - t.box[0]
    if t.frame == frame or not 0.6 < w / tw < 1.7:
      return np.inf
    c = np.hypot((b[0] + b[2] - t.box[0] - t.box[2]) / 2, (b[1] + b[3] - t.box[1] - t.box[3]) / 2) / tw
    return c if c < 1.5 + 0.1 * (frame - t.frame) else np.inf

  def update(self, frame: int, boxes, reads) -> tuple[list[int], int]:
    """boxes [(x0, y0, x1, y1, score)], reads [(p_sign, value, p_value)] -> (track id per box, newly accepted value or 0)."""
    self.tracks = [t for t in self.tracks if frame - t.frame <= MAX_GAP]
    ids, accepted = [], 0
    for b, (p_sign, value, p_value) in zip(boxes, reads, strict=True):
      costs = [self._cost(t, b, frame) for t in self.tracks]
      best = self.tracks[int(np.argmin(costs))] if costs and min(costs) < np.inf else None
      if best is None:
        best = Track(b, frame)
        self.tracks.append(best)
      best.box, best.frame = b, frame
      if p_sign > SIGN_MIN and p_value > VALUE_MIN:
        best.votes[value] += 1
        v, n = best.votes.most_common(1)[0]
        if not best.accepted and n >= MIN_VOTES and n >= VOTE_SHARE * sum(best.votes.values()) and 15 <= v <= 85:
          best.accepted = True
          if v != self.last[1] or frame - self.last[0] >= REPEAT_GAP:
            accepted = v
          self.last = (frame, v)
      ids.append(best.id)
    return ids, accepted


def horizon_row(rpy, K) -> float:
  return float(vp_from_ke(K @ get_view_frame_from_calib_frame(*rpy, 1.2))[1])


def due(frame_id: int, last: int, tracking: bool) -> bool:
  # counted in camera frames, not received ones: recv conflates, so the frames that pass while we work still count
  # (a camerad restart starts the ids over, so a smaller id is due too)
  return not 0 <= frame_id - last < (TRACK_STEP if tracking else SEARCH_STEP)


def main():
  os.nice(10)
  nets = M.Nets(MODEL_PATH)
  vipc = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  while not vipc.connect(False):
    time.sleep(0.1)
  stride, y_h, uv_h, _ = get_nv12_info(vipc.width, vipc.height)
  assert (vipc.width, vipc.height) == (M.W, M.H), f"speedsign model is for {M.W}x{M.H}, camera is {vipc.width}x{vipc.height}"
  K = _os_config.narrow_road.intrinsics  # comma 4 road camera, the only one the model fits
  cloudlog.warning("speedsignd: road stream connected, model loaded")

  sm = messaging.SubMaster(['extrinsicsCalibration', 'deviceState', 'modelV2'])
  pm = messaging.PubMaster(['speedSign'])
  tracker = SignTracker()
  vp_y, limit, sign_id, sign_frame, last = DEFAULT_VP_Y, 0., 0, 0, -SEARCH_STEP
  while True:
    buf = vipc.recv()
    if buf is None:
      continue
    if not due(vipc.frame_id, last, bool(tracker.tracks)):
      continue
    last = vipc.frame_id
    sm.update(0)
    if sm.updated['extrinsicsCalibration'] and len(sm['extrinsicsCalibration'].rpyCalib) == 3:
      vp_y = horizon_row(sm['extrinsicsCalibration'].rpyCalib, K)
    paused = sm['deviceState'].thermalStatus != THERMAL_OK or sm['modelV2'].frameDropPerc > 1.

    msg = messaging.new_message('speedSign', valid=True)
    ss = msg.speedSign
    ss.frameId = vipc.frame_id
    ss.paused = paused
    if not paused:
      t0 = time.perf_counter()
      data = np.frombuffer(buf.data, dtype=np.uint8)
      y = data[:stride * y_h].reshape(y_h, stride)[:M.H, :M.W]
      uv = data[stride * y_h:stride * (y_h + uv_h)].reshape(uv_h, stride)[:M.H // 2, :M.W]
      top = M.band_top(vp_y)
      boxes = sorted(M.decode(nets.detect(M.nv12_half(y, uv, top)), DET_THRESH, top), key=lambda b: -b[4])[:nets.MAX_CROPS]
      reads = nets.read_crops([M.nv12_crop(y, uv, b[:4]) for b in boxes]) if boxes else []
      ids, value = tracker.update(vipc.frame_id, boxes, reads)
      if value:
        limit, sign_id, sign_frame = value * CV.MPH_TO_MS, sign_id + 1, vipc.frame_id
        cloudlog.warning(f"speedsignd: accepted {value} mph, frame {vipc.frame_id}")
      ss.modelExecutionTime = time.perf_counter() - t0
      ss.init('detections', len(boxes))
      for d, b, (p_sign, v, p_value), tid in zip(ss.detections, boxes, reads, ids, strict=True):
        d.x0, d.y0, d.x1, d.y1, d.score = b
        d.signProb, d.value, d.valueProb, d.trackId = p_sign, v, p_value, tid
    ss.speedLimit, ss.signId, ss.signFrameId = limit, sign_id, sign_frame
    pm.send('speedSign', msg)


if __name__ == "__main__":
  try:
    main()
  except Exception:
    # shadow mode: a model or GPU failure must not crash-loop next to modeld; idle until the next drive
    cloudlog.exception("speedsignd failed, idling")
    while True:
      time.sleep(60)
