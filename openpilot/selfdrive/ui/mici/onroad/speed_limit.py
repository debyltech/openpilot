"""Road speed-limit sign for the comma 4 onroad view (top-right, left of the confidence ball), from plannerd's estimate.

longitudinalPlan.speedLimit comes from OSM (mapd) or an assumed 30 mph on minor roads (selfdrive/controls/lib/
speed_limit.py). Those are "maybe" values and show greyed, never red. Only a camera-read sign (not built yet) shows
white with the overspeed tint. Display only: nothing here feeds the planner.
While cruise slows for a yellow "speed limit ahead" sign, its number shows below on a yellow diamond.
Sign shapes after sunnypilot's selfdrive/ui/sunnypilot/onroad/speed_limit.py (MIT).
"""
import numpy as np
import raylib_nb as rl
from openpilot.common.constants import CV
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

Source = log.LongitudinalPlan.SpeedLimitSource
OVERSPEED_FRACTION = 0.10
OVERSPEED_MIN = {False: 5, True: 8}  # mph, km/h

SIGN_W, SIGN_H = 66, 84  # MUTCD (imperial)
RING_R = 40  # Vienna (metric)
INSET_X, INSET_Y = 50, 12  # x clears the confidence ball (r 16 + margin 10 at the right edge)
AHEAD_R, AHEAD_GAP = 42, 8  # the yellow diamond: half its height, and its gap below the sign

RED = rl.Color(235, 32, 32, 255)
GREY_FACE, GREY_INK = rl.Color(150, 150, 150, 255), rl.Color(55, 55, 55, 255)  # a "maybe" limit (OSM or assumed)
YELLOW = rl.Color(255, 205, 0, 255)
DIAMOND = np.array([(0, -1), (1, 0), (0, 1), (-1, 0)], dtype=np.float32)


def overspeed(speed: float, limit: float, is_metric: bool) -> bool:
  """Speed and limit in display units. Over by more than 10 % of the limit, at least 5 mph / 8 km/h."""
  return limit > 0 and speed > limit + max(OVERSPEED_FRACTION * limit, OVERSPEED_MIN[is_metric])


class SpeedLimitSign(Widget):
  def __init__(self):
    super().__init__()
    self._limit = 0  # display units, rounded
    self._ahead = 0  # display units, 0 = cruise isn't slowing for a yellow sign
    self._camera = False
    self._speed = 0.0
    self._visible = False
    self._alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_semi = gui_app.font(FontWeight.SEMI_BOLD)

  def _update_state(self) -> None:
    sm = ui_state.sm
    conv = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    cs = sm['carState']
    lp = sm['longitudinalPlan']
    self._limit = round(lp.speedLimit * conv) if sm.alive['longitudinalPlan'] else 0
    self._ahead = round(lp.speedLimitAhead * conv) if sm.alive['longitudinalPlan'] else 0
    self._camera = lp.speedLimitSource == Source.camera
    v_ego = cs.vEgoCluster if cs.vEgoCluster != 0.0 else cs.vEgo
    self._speed = max(0.0, v_ego * conv)
    self._visible = ui_state.speed_limit_sign and self._limit > 0

  def _render(self, rect: rl.Rectangle) -> None:
    if self._ahead:
      size = RING_R * 2 if ui_state.is_metric else SIGN_H
      self._draw_ahead(rl.Vector2(rect.x + rect.width - INSET_X - SIGN_W / 2, rect.y + INSET_Y + size + AHEAD_GAP + AHEAD_R))
    alpha = self._alpha.update(1.0 if self._visible else 0.0)
    if alpha < 1e-2:
      return
    over = self._camera and overspeed(self._speed, self._limit, ui_state.is_metric)
    right = rect.x + rect.width - INSET_X
    if ui_state.is_metric:
      self._draw_vienna(rl.Vector2(right - RING_R, rect.y + INSET_Y + RING_R), over, alpha)
    else:
      self._draw_mutcd(rl.Rectangle(right - SIGN_W, rect.y + INSET_Y, SIGN_W, SIGN_H), over, alpha)

  def _text(self, font, text: str, size: int, cx: float, cy: float, color: rl.Color) -> None:
    sz = measure_text_cached(font, text, size)
    rl.draw_text_ex(font, text, rl.Vector2(cx - sz.x / 2, cy - sz.y / 2), size, 0, color)

  def _draw_mutcd(self, r: rl.Rectangle, over: bool, alpha: float) -> None:
    face, black = (rl.WHITE, rl.BLACK) if self._camera else (GREY_FACE, GREY_INK)
    white, black = rl.fade(face, alpha), rl.fade(black, alpha)
    accent = rl.fade(RED, alpha) if over else black
    rl.draw_rectangle_rounded(r, 0.2, 10, white)
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(r.x + 4, r.y + 4, r.width - 8, r.height - 8), 0.2, 10, 4 if over else 2, accent)
    cx = r.x + r.width / 2
    self._text(self._font_semi, "SPEED", 15, cx, r.y + 17, black)
    self._text(self._font_semi, "LIMIT", 15, cx, r.y + 31, black)
    self._text(self._font_bold, str(self._limit), 40 if self._limit < 100 else 32, cx, r.y + 60, accent)

  def _draw_vienna(self, c: rl.Vector2, over: bool, alpha: float) -> None:
    rl.draw_circle_v(c, RING_R, rl.fade(rl.WHITE if self._camera else GREY_FACE, alpha))
    rl.draw_ring(c, RING_R * 0.78, RING_R, 0, 360, 36, rl.fade(RED, alpha))
    color = rl.fade(RED if over else rl.BLACK if self._camera else GREY_INK, alpha)
    self._text(self._font_bold, str(self._limit), 36 if self._limit < 100 else 28, c.x, c.y, color)

  def _draw_ahead(self, c: rl.Vector2) -> None:
    for r, color in ((AHEAD_R, rl.BLACK), (AHEAD_R - 3, YELLOW)):
      draw_polygon(rl.Rectangle(c.x - r, c.y - r, 2 * r, 2 * r), DIAMOND * r + (c.x, c.y), color=color)
    self._text(self._font_bold, str(self._ahead), 34 if self._ahead < 100 else 26, c.x, c.y, rl.BLACK)
