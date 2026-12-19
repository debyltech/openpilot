import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.version import terms_version, training_version
from openpilot.selfdrive.ui.mici.layouts import main, onboarding
from openpilot.selfdrive.ui.mici.layouts.settings import driving
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight

CONSENT = ("To read signs, share cropped pictures of them with de Byl Technologies LLC. We don't send your location, route or identity. " +
           "Checked by software, not people. Never sold. Deleted within 30 days. The sign reader is licensed to this device only.")


class TestShareSigns(OpenpilotTestCase):
  def setup_method(self):
    # No window: blank fonts and icons
    patch = self._fixture("monkeypatch").setattr
    patch(gui_app, "_fonts", dict.fromkeys(FontWeight, rl.Font()))
    patch(gui_app, "texture", lambda path, width=64, height=64, **kwargs: rl.Texture(0, width, height, 1, 7))
    patch(gui_app, "_nav_stack", [])
    patch(gui_app, "_nav_stack_ticks", [])
    patch(ui_state, "params", Params())
    patch(ui_state, "started", False)
    self.now = 100.0
    patch(rl, "get_time", lambda: self.now)
    self.params = ui_state.params

  def start(self, share=None):
    self.params.put("HasAcceptedTerms", terms_version, block=True)
    self.params.put("CompletedTrainingVersion", training_version, block=True)
    if share is not None:
      self.params.put_bool("NAPShareSigns", share, block=True)
    return main.MiciMainLayout()

  def test_consent_text_is_exact(self):
    assert onboarding.SHARE_SIGNS_TEXT.replace("\n", " ") == CONSENT

  def test_finished_setup_is_asked_until_answered(self):
    for button, answer in (("_share_button", True), ("_decline_button", False)):
      self.params.remove("NAPShareSigns")
      layout = self.start()
      page = layout._share_signs_page
      assert gui_app._nav_stack[-2:] == [layout, page]
      getattr(page, button)._click_callback()
      assert self.params.get("NAPShareSigns") is answer
      assert page.is_dismissing

  def test_stored_answer_shows_nothing(self):
    for share in (True, False):
      layout = self.start(share)
      assert gui_app.get_active_widget() is layout

  def test_new_install_asks_between_terms_and_training(self):
    layout = main.MiciMainLayout()
    window = layout._onboarding_window
    assert gui_app._nav_stack == [layout, window]
    window._on_terms_accepted()
    assert gui_app.get_active_widget() is window._share_signs
    window._share_signs._decline_button._click_callback()
    assert self.params.get("NAPShareSigns") is False
    assert gui_app.get_active_widget() is window._training_guide

  def test_unanswered_page_waits_while_parked_and_makes_way_for_a_drive(self):
    layout = self.start()
    page = layout._share_signs_page
    layout._on_interactive_timeout()  # the screen turns off
    layout._handle_transitions()
    assert gui_app.get_active_widget() is page and not page.is_dismissing
    ui_state.started = True
    layout._handle_transitions()
    self.now += main.ONROAD_DELAY
    layout._handle_transitions()
    assert page.is_dismissing
    assert self.params.get("NAPShareSigns") is None

  def drive_and_park(self, layout):
    ui_state.started = True
    layout._handle_transitions()
    self.now += main.ONROAD_DELAY
    layout._handle_transitions()
    if gui_app.get_active_widget() is not layout:
      gui_app.pop_widget()  # the dismiss animation ends
    layout._handle_transitions()
    assert gui_app._nav_stack == [layout]  # never while driving
    ui_state.started = False
    layout._handle_transitions()

  def test_parking_asks_again_until_answered(self):
    layout = self.start()
    self.drive_and_park(layout)
    assert gui_app._nav_stack == [layout, layout._share_signs_page]
    self.drive_and_park(layout)
    layout._share_signs_page._decline_button._click_callback()
    gui_app.pop_widget()
    self.drive_and_park(layout)
    assert gui_app._nav_stack == [layout]

  def test_parking_leaves_a_running_nap_script_alone(self):
    layout = self.start()
    gui_app.pop_widget()
    self.params.put_bool("NAPScriptRunning", True, block=True)
    self.drive_and_park(layout)
    assert gui_app._nav_stack == [layout]

  def test_short_ignition_blip_keeps_the_question(self):
    layout = self.start()
    for started in (True, False):
      ui_state.started = started
      layout._handle_transitions()
    self.now += main.ONROAD_DELAY
    layout._handle_transitions()
    assert gui_app._nav_stack == [layout, layout._share_signs_page]
    assert not layout._share_signs_page.is_dismissing

  def open_settings(self):
    gui_app.push_widget(menu := driving.DrivingLayoutMici())
    menu._update_state()
    return menu, {item.text: item for item in menu._scroller.items}

  def test_settings_toggle_needs_consent_to_turn_on(self):
    menu, items = self.open_settings()
    share = items["share sign pictures"]
    for stored in (None, False):
      if stored is not None:
        self.params.put_bool("NAPShareSigns", stored, block=True)
      share._handle_mouse_release(None)
      assert isinstance(gui_app.get_active_widget(), onboarding.ShareSignsPage)
      gui_app.pop_widget()  # swiped away
      menu._update_state()
      assert self.params.get("NAPShareSigns") is stored
      assert not share._checked

    share._handle_mouse_release(None)
    gui_app.get_active_widget()._share_button._click_callback()
    gui_app.pop_widget()
    menu._update_state()
    assert self.params.get("NAPShareSigns") is True
    assert share._checked

    share._handle_mouse_release(None)
    assert gui_app.get_active_widget() is menu
    assert self.params.get("NAPShareSigns") is False

  def test_auto_high_beams_is_the_last_setting_and_on(self):
    self.params.put_bool("NAPAutoHighBeams", self.params.get_default_value("NAPAutoHighBeams"), block=True)  # as the manager does at start
    for installed in (True, False):  # the light detector is in the add-on
      self._fixture("monkeypatch").setattr(driving.importlib.util, "find_spec", lambda name, installed=installed: installed or None)
      menu, items = self.open_settings()
      menu._update_toggles()
      item = items["auto high beams"]
      assert item is menu._scroller.items[-1]
      assert item._checked
      assert item.is_visible is installed

  def test_settings_toggle_only_while_parked(self):
    share = self.open_settings()[1]["share sign pictures"]
    assert share.enabled
    ui_state.started = True
    assert not share.enabled

  def test_settings_delete_needs_the_slider(self):
    self.open_settings()[1]["delete my pictures"]._click_callback()
    assert not self.params.get_bool("NAPDeleteSigns")
    gui_app.get_active_widget()._confirm_callback()
    assert self.params.get_bool("NAPDeleteSigns")
