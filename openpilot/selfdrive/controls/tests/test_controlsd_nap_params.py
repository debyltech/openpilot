from types import SimpleNamespace

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.controlsd import Controls


def test_speed_limits_setting_is_read_live():
  with OpenpilotPrefix():
    params = Params()
    c = SimpleNamespace(params=params)
    # sharing sign pictures: None = the driver was never asked, which counts as off
    for setting, share, sign_mode in ((2, None, False), (2, True, True), (1, True, False), (0, True, False), (2, False, False), (2, True, True)):
      params.put("NAPSpeedLimits", setting, block=True)
      if share is not None:
        params.put_bool("NAPShareSigns", share, block=True)
      params.put_bool("NAPLaneChangeBlinker", setting == 2, block=True)
      Controls.read_nap_params(c)
      assert c.sign_mode is sign_mode
      assert c.hold_blinker is (setting == 2)
