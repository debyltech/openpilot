from types import SimpleNamespace

from openpilot.common.params import Params
from openpilot.selfdrive.controls.controlsd import Controls


def test_speed_limits_setting_is_read_live():
  params = Params()
  c = SimpleNamespace(params=params)
  for setting, sign_mode in ((2, True), (1, False), (0, False), (2, True)):
    params.put("NAPSpeedLimits", setting, block=True)
    params.put_bool("NAPLaneChangeBlinker", setting == 2, block=True)
    Controls.read_nap_params(c)
    assert c.sign_mode is sign_mode
    assert c.hold_blinker is (setting == 2)
