import pyray as rl
import openpilot.selfdrive.ui.mici.onroad.hud_renderer as H


def test_set_speed_box_draws_in_both_modes(monkeypatch):
  # drive 97: the green SIGN colour crashed the UI onroad (rl.WHITE is a tuple here, not a Color)
  texts = []
  monkeypatch.setattr(H.rl, "draw_circle_gradient", lambda *a: None)
  monkeypatch.setattr(H.rl, "draw_text_ex", lambda font, text, pos, size, spacing, color: texts.append((text, color.g)))
  monkeypatch.setattr(H.rl, "get_time", lambda: 1.0)
  h = H.HudRenderer.__new__(H.HudRenderer)
  h._set_speed_changed_time, h._can_draw_top_icons, h._engaged = 0.5, True, True
  h._set_speed_alpha_filter = type("F", (), {"update": lambda self, v: 1.0})()
  h._font_display = h._font_semi_bold = None
  h.set_speed, h.is_cruise_set, h.follow_distance = 80.0, True, 0
  for sign_cruise, label, g in ((False, "MAX", 255), (True, "SIGN", 218)):
    h.sign_cruise = sign_cruise
    texts.clear()
    h._draw_set_speed(rl.Rectangle(0, 0, 500, 500))
    assert texts[-1] == (label, g)

  # follow gap close / normal / far: 1, 2 and 3 bars lit
  alphas = []
  monkeypatch.setattr(H, "measure_text_cached", lambda *a: rl.Vector2(70, 36))
  monkeypatch.setattr(H.rl, "draw_texture_ex", lambda tex, pos, rot, scale, color: alphas.append(color.a))
  bar = type("T", (), {"width": 24, "height": 5})
  h._txt_follow_bars, h._follow_distance_changed_time = [(bar, bar)] * 3, -10.0
  for setting, lit in ((1, 1), (2, 2), (4, 3)):
    h.follow_distance = setting
    alphas.clear()
    h._draw_set_speed(rl.Rectangle(0, 0, 500, 500))
    assert [a > 200 for a in alphas] == [i < lit for i in range(3)]
