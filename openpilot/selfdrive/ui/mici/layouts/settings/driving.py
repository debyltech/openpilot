import importlib.util

from openpilot.cereal import log

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigMultiParamToggle, BigToggle
from openpilot.selfdrive.ui.mici.widgets.big_multi_value_param import BigMultiValueParamToggle
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.mici.layouts.onboarding import SHARE_SIGNS_TEXT, ShareSignsPage
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton
from opendbc.car.tesla.preap.nap_params import NAPParamKeys

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants


class DrivingLayoutMici(NavScroller):
  """The "driving" menu: what you'd change on the road first, set-once items after. Car hardware is under "car setup"."""
  def __init__(self):
    super().__init__()

    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"],
                                                   description="How far over a speed sign cruise drives:\n" +
                                                               "aggressive +5, standard +3, relaxed exactly the limit.\n" +
                                                               "Aggressive also speeds up and slows a little firmer.\n" +
                                                               "The follow gap is its own setting.")

    # off: no sign, mapd/speedsignd stopped. show: the road's limit top-right (camera sign, else OSM or an assumed 30,
    # greyed; a camera sign turns red when well over it). cruise: also a double pull sets the camera sign plus the
    # personality offset and follows new signs (SIGN in green). Applies within a second, also while driving.
    # The camera only reads signs with "share sign pictures" on: without it "cruise" acts like "show", with map limits only.
    speed_limits = BigMultiValueParamToggle("speed limits", "NAPSpeedLimits", values=[0, 1, 2],
                                            labels=["off", "show", "cruise"], default_value=2)

    def on_share_signs(checked: bool):
      if checked:
        gui_app.push_widget(ShareSignsPage())  # consent first: only its share button turns this on
      else:
        ui_state.params.put_bool("NAPShareSigns", False, block=True)
    self._share_signs = BigToggle("share sign pictures", toggle_callback=on_share_signs,
                                  description=SHARE_SIGNS_TEXT + "\n" +
                                              "Off: the camera stops reading signs and cruise no longer follows them.\n" +
                                              "Map limits stay. Pictures waiting in the car are deleted.")
    trash_icon = gui_app.texture("icons_mici/settings/network/new/trash.png", 54, 64)
    delete_signs = BigButton("delete my pictures", "", trash_icon,
                             description="Deletes the pictures you shared from our server, when the car is online.")
    delete_signs.set_click_callback(lambda: gui_app.push_widget(BigConfirmationDialog(
      "slide to\ndelete my\npictures", trash_icon, lambda: ui_state.params.put_bool("NAPDeleteSigns", True, block=True), red=True)))
    # Follow gap per NAPFollowDistance 1/2/4 = 0.90/1.05/1.45 s (long_mpc.NAP_T_FOLLOW); another stored value resets to 4. The planner
    # applies a change once the selection has held for 4 s, so cycling through values while driving doesn't jerk the car.
    follow_gap = BigMultiValueParamToggle("follow gap", NAPParamKeys.FOLLOW_DISTANCE, values=[1, 2, 4],
                                          labels=["close", "normal", "far"], default_value=4)
    # How hard the pedal lifts into regen for a decel request, and how firmly it pulls back past the set speed.
    # Stronger also prompts BRAKE earlier. Read live by the car controller.
    braking_strength = BigMultiValueParamToggle("braking strength", NAPParamKeys.REGEN_PROFILE, values=[0, 1, 2],
                                                labels=["gentle", "standard", "firm"], default_value=1)
    # Pins the onroad MAX box up for the whole drive instead of fading after the set speed settles. ui_state re-reads
    # params every 5 s.
    always_show_max_speed = BigParamControl("always show max speed", "NAPAlwaysShowMaxSpeed")
    # on: openpilot keeps the turn signal on through an armed lane change; off: the stalk alone drives it.
    lane_change_blinker = BigParamControl("keep blinker on for lane change", NAPParamKeys.LANE_CHANGE_BLINKER)
    self._initial_cruise_speed = InitialCruiseSpeedButton()
    # pre-AP: card.py's pedal cruise path skips VCruiseHelper, so the initial cruise speed would do nothing there
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise and
                                           ui_state.CP.carFingerprint != "TESLA_MODEL_S_PREAP")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when openpilot is not engaged.")
    enable_openpilot = BigParamControl("enable openpilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use openpilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")
    # Read when a drive starts; on the road a double pull of the high-beam lever switches it for that drive.
    auto_high_beams = BigParamControl("auto high beams", "NAPAutoHighBeams",
                                      description="High beams on dark, empty roads above 30 mph, with the lever at rest.\n" +
                                                  "They dim for headlights and taillights ahead.\n" +
                                                  "Pull the high-beam lever once to dim for 10 seconds,\n" +
                                                  "twice quickly to switch it off or on for this drive.")
    auto_high_beams.set_visible(importlib.util.find_spec("dbt_speedsign.lights") is not None)  # the light detector is in the add-on
    # Hidden (params and alert code kept; all off on the car): lane departure warnings (IsLdwEnabled), green light
    # (GreenLightAlert) and lead departure (LeadDepartAlert) chimes. Pre-AP can't hold a stop yet (no iBooster).

    self._scroller.add_widgets([
      speed_limits,
      self._share_signs,
      delete_signs,
      follow_gap,
      self._personality_toggle,
      braking_strength,
      always_show_max_speed,
      lane_change_blinker,
      self._initial_cruise_speed,
      always_on_dm_toggle,
      enable_openpilot,
      auto_high_beams,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("NAPAlwaysShowMaxSpeed", always_show_max_speed),
      (NAPParamKeys.LANE_CHANGE_BLINKER, lane_change_blinker),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("OpenpilotEnabledToggle", enable_openpilot),
      ("NAPAutoHighBeams", auto_high_beams),
    )

    self._share_signs.set_enabled(lambda: not ui_state.started)
    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    always_on_dm_toggle.set_enabled(not ui_state.params.get_bool("AlwaysOnDMLock"))

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()
    # Read live: the consent page (opened here or by the main layout on top of this menu) answers while this menu stays open.
    self._share_signs.set_checked(ui_state.params.get_bool("NAPShareSigns"))

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[personality])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._initial_cruise_speed.refresh()

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
