from types import SimpleNamespace

import raylib_nb as rl
from openpilot.selfdrive.ui.mici.onroad import alert_renderer as A
from openpilot.system.ui.lib import wrap_text as W


def test_alert_words_never_split(monkeypatch):
  # "changing lanes" on the card beside the MAX box wrapped as "changin / g / lanes"
  def measure(font, text, size, spacing=0):
    return rl.Vector2(len(text) * size * 0.5 + spacing * (len(text) - 1), size)

  monkeypatch.setattr(A.gui_app, "font", lambda weight: SimpleNamespace(texture=SimpleNamespace(id=-1)))
  monkeypatch.setattr(A, "measure_text_cached", measure)
  monkeypatch.setattr(W, "measure_text_cached", measure)
  monkeypatch.setattr(W, "font_fallback", lambda font: font)

  def lines(size):
    return W.wrap_text(A.gui_app.font(None), "changing lanes", size, 150, size * A.ALERT_TITLE_LETTER_SPACING)

  assert lines(42)[:2] == ["changin", "g"]
  size = A.fit_words(A.FontWeight.DISPLAY, "changing lanes", 42, A.ALERT_TITLE_LETTER_SPACING, 150)
  assert lines(size) == ["changing", "lanes"]
  assert A.fit_words(A.FontWeight.DISPLAY, "turning left", 42, A.ALERT_TITLE_LETTER_SPACING, 150) == 42  # fits: unchanged
