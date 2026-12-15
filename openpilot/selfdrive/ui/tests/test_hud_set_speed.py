import raylib_nb as rl
import openpilot.selfdrive.ui.mici.onroad.hud_renderer as H
import openpilot.selfdrive.ui.mici.onroad.long_indicator as L
from openpilot.selfdrive.ui.ui_state import ui_state


class _Pass:
  def __init__(self, x=0.0):
    self.x = x

  def update(self, v):
    self.x = float(v)
    return self.x


class _Status:
  def weight(self, _):
    return 0.0


def _hud(monkeypatch, texts):
  monkeypatch.setattr(H, "_draw_text", lambda font, text, pos, size, alpha, clip, rgb=(255, 255, 255): texts.append((text, rgb, alpha)))
  h = H.HudRenderer.__new__(H.HudRenderer)
  h._can_draw_top_icons, h._engaged, h._show_personality, h._personality = True, True, False, ''
  h._set_speed_alpha_filter, h._personality_alpha_filter, h._status = _Pass(), _Pass(), _Status()
  h._font_display = h._font_semi_bold = h._font_bold = None
  h.set_speed, h.is_cruise_set, h.sign_cruise = 80.0, True, False
  return h


def test_set_speed_box_max_and_sign(monkeypatch):
  texts = []
  h = _hud(monkeypatch, texts)
  monkeypatch.setattr(H.rl, "get_time", lambda: 1.0)
  monkeypatch.setattr(ui_state, "always_show_max_speed", False)
  for sign_cruise, label, rgb in ((False, "MAX", (255, 255, 255)), (True, "SIGN", H.SIGN_GREEN)):
    h.sign_cruise, h._set_speed_changed_time = sign_cruise, 0.5
    texts.clear()
    h._draw_set_speed(rl.Rectangle(0, 0, 500, 500))
    assert texts[-1][:2] == (label, rgb)


def test_set_speed_box_stays_up_when_pinned(monkeypatch):
  texts = []
  h = _hud(monkeypatch, texts)
  monkeypatch.setattr(H.rl, "get_time", lambda: 100.0)  # long after the last change: normally faded
  h._set_speed_changed_time = 0.5
  for always, sign, shown in ((False, False, False), (True, False, True), (False, True, True)):
    monkeypatch.setattr(ui_state, "always_show_max_speed", always)
    h.sign_cruise = sign
    texts.clear()
    h._draw_set_speed(rl.Rectangle(0, 0, 500, 500))
    assert bool(texts) == shown
    assert h.set_speed_shown() == shown


def test_follow_gap_lights_side_panel_bars(monkeypatch):
  # NAPFollowDistance 1/2/4 -> 1/2/3 bars; 0 (not a NAP pedal car) -> personality
  li = L.LongIndicator.__new__(L.LongIndicator)
  li._icons = [(None, y) for y in (96, 123, 138, 155)]
  li._lit_filters = [_Pass() for _ in li._icons]
  li._alpha_filter = type("F", (), {"update": lambda self, v: v})()
  li._status, li._txt_speed_dial, li._should_draw, li._has_lead = _Status(), None, True, False
  drawn = []
  monkeypatch.setattr(L.LongIndicator, "_draw_centered", staticmethod(lambda tex, rect, y, alpha: drawn.append((y, alpha))))
  monkeypatch.setattr(ui_state, "has_longitudinal_control", True)
  monkeypatch.setattr(ui_state, "started", True)
  monkeypatch.setattr(ui_state, "received_since_started", lambda s: True)
  sm = {'selfdriveState': type("S", (), {"personality": type("P", (), {"raw": 1})()})(),
        'longitudinalPlan': type("LP", (), {"napFollowDistance": 0})()}
  monkeypatch.setattr(ui_state, "sm", sm)
  for nap, lit in ((1, 1), (2, 2), (4, 3), (0, 2)):
    sm['longitudinalPlan'].napFollowDistance = nap
    drawn.clear()
    li._render(rl.Rectangle(0, 0, 72, 240))
    bars = [a > 0.5 for y, a in drawn if y in (123, 138, 155)]
    assert bars == [i < lit for i in range(3)]
