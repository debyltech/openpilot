"""The "drive stats" menu: last drive, lifetime and badges, from what drivestatsd keeps (docs-nap/drive-stats.md)."""
import datetime
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.drivestats.badges import BADGES, Badge, count, earned, level, progress
from openpilot.selfdrive.drivestats.counter import self_driven, takeovers
from openpilot.selfdrive.drivestats.store import load
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets.scroller import NavScroller

GREEN = rl.Color(0, 200, 120, 255)
GOLD = rl.Color(255, 199, 44, 255)
WHITE = rl.Color(255, 255, 255, 230)
GREY = rl.Color(170, 170, 170, 255)
TRACK = rl.Color(255, 255, 255, 40)
PADDING = 30


def distance(m: float) -> str:
  v, unit = (m / 1000, "km") if ui_state.is_metric else (m / 1000 * CV.KPH_TO_MPH, "mi")
  return f"{v:,.0f} {unit}" if v >= 100 else f"{v:.1f} {unit}"


def percent(share: float) -> str:
  return f"{int(share * 100)}%"  # rounded down: 100% means all of it


def day(d: dict) -> str:
  if not d.get("day"):
    return "last drive"
  date = datetime.date.fromisoformat(d["day"])
  return f"{date:%b} {date.day}"


class Card(Widget):
  WIDTH = 476

  def __init__(self):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, self.WIDTH, 180))
    self._labels: dict[tuple, UnifiedLabel] = {}

  def _text(self, text: str, x: float, y: float, w: float, size: int, color: rl.Color, weight=FontWeight.ROMAN, right=False, lines=1):
    key = (x, y)  # one label per place on the card
    if key not in self._labels:
      self._labels[key] = UnifiedLabel("", font_size=size, font_weight=weight, text_color=color, line_height=0.95,
                                       alignment=TextAlignment.RIGHT if right else TextAlignment.LEFT)
    self._labels[key].set_text(text)
    self._labels[key].set_text_color(color)
    self._labels[key].render(rl.Rectangle(self._rect.x + x, self._rect.y + y, w, size * 1.3 * lines))

  def _bar(self, x: float, y: float, w: float, parts: list[tuple[float, rl.Color]]):
    r = rl.Rectangle(self._rect.x + x, self._rect.y + y, w, 14)
    rl.draw_rectangle_rounded(r, 1, 8, TRACK)
    end = sum(share for share, _ in parts)
    for share, color in reversed(parts):  # longest first, so each part keeps a round end
      if end * w >= r.height:
        rl.draw_rectangle_rounded(rl.Rectangle(r.x, r.y, end * w, r.height), 1, 8, color)
      end -= share

  def _render(self, _):
    rl.draw_rectangle_rounded(self._rect, 0.4, 10, rl.Color(255, 255, 255, 38))


class ShareCard(Card):
  def __init__(self, d: dict, title: str):
    super().__init__()
    self._d, self._title = d, title

  def _render(self, rect):
    super()._render(rect)
    d, w = self._d, self.WIDTH - 2 * PADDING
    share, steer = self_driven(d), d.get("m_steer", 0) / max(d.get("m", 0), 1)
    self._text(percent(share), PADDING, 8, 200, 76, WHITE, FontWeight.BOLD)
    self._text(self._title, PADDING + 200, 24, w - 200, 30, GREY, right=True)
    self._text("self-driven", PADDING + 200, 58, w - 200, 34, WHITE, FontWeight.BOLD, right=True)
    self._bar(PADDING, 108, w, [(share, GREEN), (steer, GOLD)])
    self._text(distance(d.get("m", 0)), PADDING, 130, 150, 28, GREY)
    self._text(f"steering only {percent(steer)}", PADDING + 150, 130, w - 150, 28, GOLD if steer else GREY, right=True)


class CountsCard(Card):
  """A total and what it is made of, two columns."""
  def __init__(self, title: str, total: str, rows: list[tuple[str, int]]):
    super().__init__()
    self._title, self._total, self._rows = title, total, rows

  def _render(self, rect):
    super()._render(rect)
    w = self.WIDTH - 2 * PADDING
    total_w = measure_text_cached(gui_app.font(FontWeight.BOLD), self._total, 36).x + 10
    self._text(self._title, PADDING, 16, w - total_w, 36, WHITE, FontWeight.BOLD)
    self._text(self._total, PADDING + w - total_w, 16, total_w, 36, WHITE, FontWeight.BOLD, right=True)
    col = (w - 30) / 2
    for i, (name, n) in enumerate(self._rows):
      x, y = PADDING + (i % 2) * (col + 30), 66 + (i // 2) * 34
      color = WHITE if n else rl.Color(255, 255, 255, 90)
      n_w = measure_text_cached(gui_app.font(FontWeight.BOLD), f"{n:,}", 26).x + 10
      self._text(name, x, y, col - n_w, 26, color)
      self._text(f"{n:,}", x + col - n_w, y, n_w, 26, color, FontWeight.BOLD, right=True)


class BadgeCard(Card):
  ICON = 132

  def __init__(self, badge: Badge, total: dict):
    super().__init__()
    self._badge, self._level = badge, level(badge, total)
    self._progress, self._count = progress(badge, total), count(badge, total)
    self._icon = gui_app.texture(f"icons_mici/badges/{badge.icon}.png", self.ICON, self.ICON)

  def _render(self, rect):
    super()._render(rect)
    rl.draw_texture_v(self._icon, rl.Vector2(self._rect.x + 22, self._rect.y + 24), rl.Color(255, 255, 255, 255 if self._level else 70))
    x = 22 + self.ICON + 20
    w = self.WIDTH - x - 24
    self._text(self._badge.name, x, 22, w, 32, WHITE if self._level else GREY, FontWeight.BOLD)
    self._text(self._count, x, 62, w, 25, GREY, lines=2)
    if self._level:
      levels = len(self._badge.goals) > 1
      self._text(f"level {self._level}" if levels else "earned", x, 132, 90, 25, GOLD, FontWeight.BOLD)
      x, w = x + 95, w - 95
    if self._progress < 1:
      self._bar(x, 142, w, [(self._progress, GOLD)])


def stat_cards(d: dict, title: str) -> list[Widget]:
  n = lambda *keys: sum(d.get(k, 0) for k in keys)  # noqa: E731
  turns, made = n("turn_clean", "turn_assisted", "turn_failed"), n("turn_clean", "turn_assisted")
  return [
    ShareCard(d, title),
    CountsCard("you took over", f"{takeovers(d):,}", [
      ("took wheel", n("wheel")), ("hard brake", n("hard_brake")), ("steer cancel", n("steer_off")), ("stalk cancel", n("cancel")),
      ("dropped out", n("system"))]),
    CountsCard("you helped", f"{n('coop_steer', 'coop_brake', 'brake', 'gas'):,}", [
      ("co-steer", n("coop_steer")), ("gas", n("gas")), ("co-brake", n("coop_brake")), ("brake", n("brake"))]),
    CountsCard("turns made", f"{made:,} of {turns:,}", [
      ("alone", n("turn_clean")), ("by you", n("turn_failed")), ("together", n("turn_assisted"))]),
    CountsCard("lane changes", f"{n('lane_change'):,}", [("aborted", n("lane_change_aborted"))]),
  ]


class CardsLayout(NavScroller):
  def __init__(self, cards: list[Widget]):
    super().__init__()
    self._scroller.add_widgets(cards)


class DriveStatsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._stats: dict = {"total": {}, "drives": []}
    self._last = BigButton("last drive", "none yet", gui_app.texture("icons_mici/wheel.png", 64, 64))
    self._last.set_click_callback(lambda: self._open(stat_cards(self._stats["drives"][-1], day(self._stats["drives"][-1]))))
    self._last.set_enabled(lambda: bool(self._stats["drives"]))
    self._life = BigButton("lifetime", "none yet")
    self._life.set_click_callback(lambda: self._open(stat_cards(self._stats["total"], f"{self._stats['total'].get('drives', 0):,} drives")))
    self._life.set_enabled(lambda: bool(self._stats["total"]))
    self._badges = BigButton("badges", "", gui_app.texture("icons_mici/badges/four_hands.png", 72, 72))
    self._badges.set_click_callback(lambda: self._open(self._badge_cards()))
    self._scroller.add_widgets([self._last, self._life, self._badges])

  def _open(self, cards: list[Widget]):
    gui_app.push_widget(CardsLayout(cards))

  def _badge_cards(self) -> list[Widget]:
    total = self._stats["total"]
    return [BadgeCard(b, total) for b in sorted(BADGES, key=lambda b: (not level(b, total), -progress(b, total)))]

  def show_event(self):
    super().show_event()
    self._stats = load(Params())
    for btn, d in ((self._last, (self._stats["drives"] or [None])[-1]), (self._life, self._stats["total"])):
      if d:
        btn.set_value(f"{percent(self_driven(d))} of {distance(d.get('m', 0))}")
    self._badges.set_value(f"{earned(self._stats['total'])} of {len(BADGES)}")
