import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.drivestats.badges import BADGES
from openpilot.selfdrive.drivestats.counter import DriveCounter
from openpilot.selfdrive.drivestats.store import PARAM, add_drive
from openpilot.selfdrive.ui.mici.layouts.settings import drive_stats
from openpilot.system.ui.lib.application import gui_app, FontWeight


class TestDriveStats(OpenpilotTestCase):
  def setup_method(self):
    # No window: blank fonts and icons
    patch = self._fixture("monkeypatch").setattr
    patch(gui_app, "_fonts", dict.fromkeys(FontWeight, rl.Font()))
    patch(gui_app, "texture", lambda path, width=64, height=64, **kwargs: rl.Texture(0, width, height, 1, 7))
    patch(gui_app, "_nav_stack", [])
    patch(gui_app, "_nav_stack_ticks", [])

  def open(self):
    layout = drive_stats.DriveStatsLayoutMici()
    layout.show_event()
    return layout

  def test_before_the_first_drive(self):
    layout = self.open()
    assert not layout._last.enabled and not layout._life.enabled
    assert layout._badges.value == f"0 of {len(BADGES)}"
    assert len(layout._badge_cards()) == len(BADGES)

  def test_a_drive_shows(self):
    d = DriveCounter().d | {"m": 10000., "m_self": 9990., "coop_steer": 3}
    Params().put(PARAM, add_drive({"total": {}, "drives": []}, d, "2026-12-18"), block=True)
    layout = self.open()
    assert layout._last.value == "99% of 6.2 mi"  # never rounded up to 100%
    assert drive_stats.day(layout._stats["drives"][-1]) == "Dec 18"
    layout._last._click_callback()
    assert isinstance(gui_app.get_active_widget(), drive_stats.CardsLayout)

  def test_totals_saved_before_a_counter_was_added(self):
    drive_stats.stat_cards({"m": 5000.}, "1 drive")
