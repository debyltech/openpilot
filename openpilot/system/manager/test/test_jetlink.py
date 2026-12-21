"""Jetlink's own checks of this fork's seams (jetlink/openpilot/testing.py)."""
import sys

from openpilot.common.basedir import BASEDIR

sys.path.insert(0, f"{BASEDIR}/jetlink_repo")  # on the comma launch_chffrplus.sh links it; on a PC nothing installs it

from jetlink.openpilot.testing import check_adapter, check_fallback, check_seam
from openpilot import jetlink_adapter


def test_the_adapter():
  assert check_adapter(jetlink_adapter, heavy=('openpilot.common.params', 'openpilot.common.swaglog', 'openpilot.cereal')) == []


def test_the_modeld_seam():
  assert check_seam(f"{BASEDIR}/openpilot/selfdrive/modeld/modeld.py") == []


def test_the_fallback(tmp_path, monkeypatch):
  monkeypatch.setenv('PARAMS_ROOT', str(tmp_path))  # link_on() reads the setting: never the machine's own
  hooks = ('should_run', 'status', 'reason', 'prepare', 'handed_over', 'state', 'swap_events')
  assert check_fallback(jetlink_adapter._NoJetlink('jetlink is missing'), hooks, link_on=jetlink_adapter.link_on) == []
