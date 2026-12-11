from opendbc.car.common.conversions import Conversions as CV
from openpilot.selfdrive.selfdrived.helpers import DynamicExperimental


def test_experimental_only_at_city_speeds_with_hysteresis():
  dyn = DynamicExperimental()
  for mph, active in ((0, True), (30, True), (37, True), (39, False), (45, False), (36, False), (34, True), (37, True)):
    assert dyn.update(mph * CV.MPH_TO_MS) is active, mph
