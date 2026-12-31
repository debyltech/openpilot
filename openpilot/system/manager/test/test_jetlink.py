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


def test_the_ui_shows_the_link(monkeypatch):
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.ui.ui_state import ChestnutState, UIState
  ui = object.__new__(UIState)  # the icon rules alone: no window, no sockets
  ui.received_since_started = lambda service: True
  status = jetlink_adapter.hooks().status()

  def icon(started, big, **link):
    ui.started, ui.jetlink = started, status._replace(enabled=True, present=True, **link)
    model = NS(big=big)
    ui.sm = type('SM', (), {'alive': {'modelV2': True}, '__getitem__': lambda self, k: model})()
    ui._update_chestnut_state()
    return ui.chestnut_state

  assert icon(False, False, ready=False) == ChestnutState.UNCOMPILED
  assert icon(False, False, ready=True) == ChestnutState.READY
  assert icon(True, False, ready=True, running='joining') == ChestnutState.LOADING
  assert icon(True, False, ready=True, running='ready') == ChestnutState.READY  # waits for the driver to disengage
  assert icon(True, True, ready=True, running='running') == ChestnutState.ACTIVE


def test_a_hand_back_starts_our_small_model_from_no_memory():
  # openpilot 1.0 swaps each state with its next_ output every frame: Jetlink before v0.12.0 cleared one of the two
  import numpy as np
  from tinygrad import Tensor
  from jetlink.openpilot.warp import prepare_reset
  from openpilot.selfdrive.modeld.modeld import ModelState
  small = object.__new__(ModelState)  # its real buffers, without the compiled model
  small.model_device, small.frame_copy_size = 'CPU', 64
  small.input_shapes = {'features': ((1, 8), np.dtype(np.float32)), 'desire': ((8,), np.dtype(np.float32)),
                        'traffic_convention': ((2,), np.dtype(np.float32)), 'action_t': ((2,), np.dtype(np.float32))}
  small.state_pairs = {'features': 'next_features'}
  small.prev_desire = np.zeros(8, dtype=np.float32)
  small.pack_inputs()
  small.outputs = {'next_features': Tensor(np.zeros((1, 8), dtype=np.float32), device='CPU').realize()}
  reset = prepare_reset(small)

  for t in (small.input_queues['features'], small.outputs['next_features']):
    t.assign(Tensor.ones(1, 8, device='CPU').contiguous()).realize()
  small.packed_input[:], small.prev_desire[:] = 1, 1
  small.input_queues['features'], small.outputs['next_features'] = small.outputs['next_features'], small.input_queues['features']
  reset()
  assert not small.input_queues['features'].numpy().any() and not small.outputs['next_features'].numpy().any()
  assert not small.packed_input.any() and not small.prev_desire.any()
