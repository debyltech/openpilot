"""US speed-limit sign (MUTCD R2-1) detector and reader for speedsignd. NAP, shadow mode.

Two small nets, one definition for tinygrad (on the device) and torch (training on a Mac, from the auto-labeled
Stage B drives):
- detector: the frame band around the horizon at half resolution -> sign centre heatmap, offset and width
- reader: a native-resolution crop of each detected sign -> R2-1 or not, tens digit, units digit (0 or 5).
  The two digits come from the left and right halves of the crop, so 45/60 read without 45/60 training signs.
The nets are swappable: replace models/speedsign.npz (same layer names and shapes) or the whole module.
"""
import numpy as np

W, H = 1344, 760                 # comma 4 road camera
BAND_UP, BAND_DN = 240, 48       # rows above / below the horizon (Stage B: signs sit in vp_y-240 .. vp_y+40)
DET_STRIDE = 8                   # full-res pixels per heatmap cell (half-res input, stride 4)
CROP_W, CROP_H = 40, 48          # reader input
CROP_MARGIN = 0.35               # crop = box + 35 % each side (Stage B crops)
TENS = list(range(1, 9))         # 10..80
UNITS = [0, 5]

DET = {'d1': (3, 16, 3), 'd2': (16, 24, 3), 'd3': (24, 24, 3), 'd4': (24, 48, 3), 'd5': (48, 48, 3), 'd6': (48, 64, 3),
       'd7': (64, 64, 3), 'u1': (112, 48, 3), 'u2': (72, 32, 3), 'head': (32, 4, 1)}  # name: (in, out, kernel)
READ = {'r1': (3, 16, 3), 'r2': (16, 32, 3), 'r3': (32, 32, 3), 'r4': (32, 64, 3), 'r5': (64, 64, 3), 'r6': (64, 96, 3),
        'r7': (96, 96, 3), 'sign': (96, 1, 1), 'tens': (96, len(TENS), 1), 'units': (96, len(UNITS), 1)}


def det_forward(x, conv, up, cat):
  """x: (N, 3, BAND_H/2, W/2) RGB 0..255 -> (N, 4, ., .): heat logit, x/y offset logits, log(width / DET_STRIDE / 2)."""
  x = conv('d1', x / 255 - 0.5, 2)
  s4 = conv('d3', conv('d2', x, 2))
  s8 = conv('d5', conv('d4', s4, 2))
  s16 = conv('d7', conv('d6', s8, 2))
  y = conv('u1', cat(up(s16), s8))
  y = conv('u2', cat(up(y), s4))
  return conv('head', y, relu=False)


def read_forward(x, conv, pool):
  """x: (N, 3, CROP_H, CROP_W) RGB 0..255 -> logits (sign (N,1), tens (N,8), units (N,2))."""
  x = conv('r3', conv('r2', conv('r1', x / 255 - 0.5), 2))
  x = conv('r5', conv('r4', x, 2))
  x = conv('r7', conv('r6', x, 2))   # (N, 96, 6, 5)
  return (conv('sign', pool(x), relu=False).flatten(1), conv('tens', pool(x[..., :3]), relu=False).flatten(1),
          conv('units', pool(x[..., 2:]), relu=False).flatten(1))


def band_top(vp_y: float) -> int:
  return int(np.clip(round(vp_y) - BAND_UP, 0, H - BAND_UP - BAND_DN)) & ~1


def _rgb(y, u, v) -> np.ndarray:
  """BT.601 limited range, as the encoder and Stage B's decoded frames."""
  y = 1.164 * (y - 16)
  return np.clip(np.stack([y + 1.596 * v, y - 0.392 * u - 0.813 * v, y + 2.017 * u], -1), 0, 255).astype(np.uint8)


def nv12_half(y_plane: np.ndarray, uv_plane: np.ndarray, top: int) -> np.ndarray:
  """Y (H, W) and interleaved UV (H/2, W) planes -> the detector's half-res RGB band starting at full-res row top."""
  y = y_plane[top:top + BAND_UP + BAND_DN].astype(np.float32)
  uv = uv_plane[top // 2:(top + BAND_UP + BAND_DN) // 2].astype(np.float32) - 128
  return _rgb((y[0::2, 0::2] + y[1::2, 0::2] + y[0::2, 1::2] + y[1::2, 1::2]) / 4, uv[:, 0::2], uv[:, 1::2])


def nv12_crop(y_plane: np.ndarray, uv_plane: np.ndarray, box) -> np.ndarray:
  """Reader input for a full-frame box, converting only the crop region to RGB."""
  x0, y0, x1, y1 = box
  mw, mh = CROP_MARGIN * (x1 - x0), CROP_MARGIN * (y1 - y0)
  X0, Y0 = int(max(x0 - mw, 0)) & ~1, int(max(y0 - mh, 0)) & ~1
  X1, Y1 = min(int(x1 + mw) + 2, W) & ~1, min(int(y1 + mh) + 2, H) & ~1
  uv = uv_plane[Y0 // 2:Y1 // 2, X0:X1].astype(np.float32) - 128
  u, v = (c.repeat(2, 0).repeat(2, 1) for c in (uv[:, 0::2], uv[:, 1::2]))
  return crop(_rgb(y_plane[Y0:Y1, X0:X1].astype(np.float32), u, v), (x0 - X0, y0 - Y0, x1 - X0, y1 - Y0))


def half(rgb: np.ndarray) -> np.ndarray:
  """Full-res RGB -> half-res (2x2 mean), as the detector sees it."""
  f = rgb[:rgb.shape[0] & ~1, :rgb.shape[1] & ~1].astype(np.float32)
  return ((f[0::2, 0::2] + f[1::2, 0::2] + f[0::2, 1::2] + f[1::2, 1::2]) / 4).astype(np.uint8)


def resize(img: np.ndarray, h: int, w: int) -> np.ndarray:
  """Bilinear resize (pixel centres aligned), numpy only."""
  ys = np.clip((np.arange(h) + 0.5) * img.shape[0] / h - 0.5, 0, img.shape[0] - 1)
  xs = np.clip((np.arange(w) + 0.5) * img.shape[1] / w - 0.5, 0, img.shape[1] - 1)
  y0, x0 = ys.astype(int), xs.astype(int)
  y1, x1 = np.minimum(y0 + 1, img.shape[0] - 1), np.minimum(x0 + 1, img.shape[1] - 1)
  fy, fx = (ys - y0)[:, None, None], (xs - x0)[None, :, None]
  f = img.astype(np.float32)
  top = f[y0][:, x0] * (1 - fx) + f[y0][:, x1] * fx
  bot = f[y1][:, x0] * (1 - fx) + f[y1][:, x1] * fx
  return (top * (1 - fy) + bot * fy + 0.5).astype(np.uint8)


def crop(rgb: np.ndarray, box) -> np.ndarray:
  """Box (x0, y0, x1, y1) in rgb's pixels -> reader input (CROP_H, CROP_W, 3), margin as the Stage B crops."""
  x0, y0, x1, y1 = box
  mw, mh = CROP_MARGIN * (x1 - x0), CROP_MARGIN * (y1 - y0)
  X0, Y0 = int(max(x0 - mw, 0)), int(max(y0 - mh, 0))
  X1, Y1 = int(min(x1 + mw, rgb.shape[1])), int(min(y1 + mh, rgb.shape[0]))
  return resize(rgb[Y0:max(Y1, Y0 + 2), X0:max(X1, X0 + 2)], CROP_H, CROP_W)


def sigmoid(x):
  return 1 / (1 + np.exp(-x))


def decode(out: np.ndarray, thresh: float, top: int = 0) -> list[tuple[float, float, float, float, float]]:
  """Detector output (4, h, w) -> [(x0, y0, x1, y1, score)] in full-frame pixels. R2-1 is 24 x 30 in."""
  heat = sigmoid(out[0])
  pad = np.pad(heat, 1)
  peak = heat >= np.max([pad[dy:dy + heat.shape[0], dx:dx + heat.shape[1]] for dy in range(3) for dx in range(3)], 0)
  boxes = []
  for i, j in zip(*np.nonzero(peak & (heat > thresh)), strict=True):
    cx = (j + sigmoid(out[1, i, j])) * DET_STRIDE
    cy = (i + sigmoid(out[2, i, j])) * DET_STRIDE + top
    w = np.exp(out[3, i, j]) * DET_STRIDE * 2
    boxes.append((float(cx - w / 2), float(cy - 0.625 * w), float(cx + w / 2), float(cy + 0.625 * w), float(heat[i, j])))  # plain floats: capnp rejects numpy
  return boxes


def read_values(sign, tens, units) -> list[tuple[float, int, float]]:
  """Reader logits -> per crop (P(R2-1), value mph, P(value))."""
  def softmax(z):
    e = np.exp(z - z.max(1, keepdims=True))
    return e / e.sum(1, keepdims=True)
  pt, pu = softmax(tens), softmax(units)
  return [(float(s), int(TENS[t.argmax()] * 10 + UNITS[u.argmax()]), float(t.max() * u.max()))
          for s, t, u in zip(sigmoid(sign[:, 0]), pt, pu, strict=True)]


class Nets:
  """tinygrad runner: one jitted detector call per frame and one reader call on up to MAX_CROPS crops."""
  MAX_CROPS = 8

  def __init__(self, weights_path):
    from tinygrad import Device, Tensor, TinyJit, dtypes
    wts = np.load(weights_path)
    dt = dtypes.half if wts['d1.w'].dtype == np.float16 else dtypes.float
    self.dev = Device.DEFAULT
    p = {k: Tensor(wts[k], device=self.dev).realize() for k in wts.files}
    def conv(name, x, stride=1, relu=True):
      k = p[name + '.w'].shape[-1]
      y = x.conv2d(p[name + '.w'], p[name + '.b'], stride=stride, padding=k // 2)
      return y.relu() if relu else y
    def up(x):
      return x.repeat_interleave(2, dim=2).repeat_interleave(2, dim=3)
    def cat(a, b):
      return a.cat(b, dim=1)
    def pool(x):
      return x.mean(axis=(2, 3), keepdim=True)
    self.det = TinyJit(lambda x: det_forward(x.cast(dt), conv, up, cat).float().realize())
    def read(x):  # the three heads realized together: one at a time re-runs the shared trunk for each
      outs = [o.float() for o in read_forward(x.cast(dt), conv, pool)]
      Tensor.realize(*outs)
      return tuple(outs)
    self.read = TinyJit(read)
    self.Tensor = Tensor

  def detect(self, half_band: np.ndarray) -> np.ndarray:
    x = self.Tensor(np.ascontiguousarray(half_band.transpose(2, 0, 1)[None]), device=self.dev)
    return self.det(x).numpy()[0]

  def read_crops(self, crops: list[np.ndarray]) -> list[tuple[float, int, float]]:
    n = min(len(crops), self.MAX_CROPS)
    x = np.zeros((self.MAX_CROPS, 3, CROP_H, CROP_W), np.uint8)
    for i in range(n):
      x[i] = crops[i].transpose(2, 0, 1)
    s, t, u = (o.numpy() for o in self.read(self.Tensor(x, device=self.dev)))
    return read_values(s, t, u)[:n]
