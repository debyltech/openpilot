import numpy as np
from openpilot.selfdrive.speedsign import model as M
from openpilot.selfdrive.speedsign.speedsignd import SignTracker


def approach(tracker, reads, x=900.0):
  """One sign drifting outward and growing, read once per frame (10 Hz)."""
  accepted = []
  for k, r in enumerate(reads):
    w = 20 + 2 * k
    _, v = tracker.update(2 * k, [(x + 6 * k, 300, x + 6 * k + w, 300 + 1.25 * w, 0.9)], [r])
    accepted.append(v)
  return accepted


def test_four_agreeing_reads_accept_once():
  assert approach(SignTracker(), [(0.99, 35, 0.97)] * 6) == [0, 0, 0, 35, 0, 0]


def test_split_track_does_not_repeat_the_sign():
  t = SignTracker()
  assert approach(t, [(0.99, 35, 0.97)] * 4) == [0, 0, 0, 35]
  assert approach(t, [(0.99, 35, 0.97)] * 4, x=300.0) == [0, 0, 0, 0]  # same value again within 5 s


def test_disagreeing_reads_are_not_accepted():
  reads = [(0.99, 35, 0.97), (0.99, 85, 0.95), (0.99, 35, 0.97), (0.99, 85, 0.95), (0.99, 35, 0.97)]
  assert approach(SignTracker(), reads) == [0] * 5


def test_unsure_reads_do_not_vote():
  assert approach(SignTracker(), [(0.5, 35, 0.99), (0.93, 35, 0.99), (0.99, 35, 0.6)] * 3) == [0] * 9


def test_two_signs_are_two_tracks():
  t = SignTracker()
  ids, _ = t.update(0, [(100, 300, 120, 325, 0.9), (1200, 300, 1220, 325, 0.9)], [(0.99, 30, 0.99)] * 2)
  assert ids[0] != ids[1]


def test_decode_and_crop_shapes():
  out = np.full((4, M.BAND_UP // 8 + M.BAND_DN // 8, M.W // 8), -9.0, np.float32)
  out[:, 5, 100] = (3, 0, 0, np.log(30 / 16))
  (x0, y0, x1, y1, s), = M.decode(out, 0.3, top=200)
  assert abs((x0 + x1) / 2 - 804) < 1 and abs((y0 + y1) / 2 - 244) < 1 and abs(x1 - x0 - 30) < 0.1
  y, uv = np.full((M.H, M.W), 128, np.uint8), np.full((M.H // 2, M.W), 128, np.uint8)
  assert M.nv12_half(y, uv, M.band_top(456)).shape == ((M.BAND_UP + M.BAND_DN) // 2, M.W // 2, 3)
  assert M.nv12_crop(y, uv, (x0, y0, x1, y1)).shape == (M.CROP_H, M.CROP_W, 3)


def test_main_opens_the_road_camera(monkeypatch):
  # the camera stream is looked up only on the car; a renamed enum crashed speedsignd there (v0.11: NARROW_ROAD)
  from openpilot.selfdrive.speedsign import speedsignd
  from openpilot.cereal.visionipc import VisionStreamType
  seen = []

  def client(name, stream, conflate):
    seen.append((name, stream))
    raise StopIteration

  monkeypatch.setattr(speedsignd.os, "nice", lambda _: None)
  monkeypatch.setattr(speedsignd.M, "Nets", lambda _: None)
  monkeypatch.setattr(speedsignd, "VisionIpcClient", client)
  try:
    speedsignd.main()
  except StopIteration:
    pass
  assert seen == [("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD)]


def test_detection_fits_the_message():
  # drives 95 and 96: the first real detection crashed speedsignd (numpy float64 into capnp)
  from openpilot.cereal import messaging
  out = np.full((4, M.BAND_UP // 8 + M.BAND_DN // 8, M.W // 8), -9.0, np.float32)
  out[:, 5, 100] = (3, 0, 0, np.log(30 / 16))
  b, = M.decode(out, 0.3, top=200)
  (p_sign, v, p_value), = M.read_values(np.array([[4.0]]), np.eye(len(M.TENS))[:1] * 9, np.eye(len(M.UNITS))[:1] * 9)
  d = messaging.new_message('speedSign').speedSign.init('detections', 1)[0]
  d.x0, d.y0, d.x1, d.y1, d.score = b
  d.signProb, d.value, d.valueProb, d.trackId = p_sign, v, p_value, 1


def test_rate_holds_when_work_takes_two_frames():
  # drive 99: counting received frames gave 2.7 Hz, since recv skips the frames that pass while a frame is worked on
  from openpilot.selfdrive.speedsign.speedsignd import due
  fid, last, done = 0, -99, 0
  while fid < 200:  # 10 s at 20 fps
    if due(fid, last, False):
      last, done, fid = fid, done + 1, fid + 2  # ~100 ms of work: the next frame recv returns is 2 later
    else:
      fid += 1
  assert done == 50  # 5 Hz
  assert due(3, 5000, False)  # camerad restarted
