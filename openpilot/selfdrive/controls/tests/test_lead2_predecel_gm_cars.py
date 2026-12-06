"""Which GM layouts Lead2Predecel can run on, from the CarParams the GM interface really builds (user request
2026-12-06: GM cars with a radar under openpilot longitudinal control). No Params writes or IPC (opendbc's runtime)."""
import pytest

pytest.importorskip('openpilot.common.params_pyx')  # GM car modules import Params and messaging when loaded
pytest.importorskip('msgq.ipc_pyx')

from opendbc.car import gen_empty_fingerprint
from opendbc.car.gm.radar_interface import LAST_RADAR_MSG, RADAR_HEADER_MSG
from opendbc.car.gm.tests.test_display_speed import runtime  # noqa: F401
from opendbc.car.gm.tests.test_malibu_ascm import malibu_fingerprint
from opendbc.car.gm.values import CAR, CanBus
from openpilot.selfdrive.controls.lib.lead2_predecel import lead2_predecel_supported


def radar_on_bus1():
  fingerprint = gen_empty_fingerprint()
  fingerprint[CanBus.OBSTACLE] = dict.fromkeys(range(RADAR_HEADER_MSG, LAST_RADAR_MSG + 1), 8)
  return fingerprint


def supported(runtime, candidate, fingerprint, alpha):
  cp = runtime.interface.CarInterface.get_params(candidate, fingerprint, [], alpha, True, False)
  return lead2_predecel_supported(cp)


def test_traverse_needs_its_radar_stream_and_openpilot_long(runtime):
  assert supported(runtime, CAR.CHEVROLET_TRAVERSE, radar_on_bus1(), True)
  assert not supported(runtime, CAR.CHEVROLET_TRAVERSE, gen_empty_fingerprint(), True)
  assert not supported(runtime, CAR.CHEVROLET_TRAVERSE, radar_on_bus1(), False)


@pytest.mark.parametrize('candidate', [CAR.CHEVROLET_VOLT, CAR.CHEVROLET_MALIBU])
def test_gateway_cars_read_the_radar_under_openpilot_long(runtime, candidate):
  # the comma replaces the ASCM (OBD-II harness): openpilot longitudinal and the radar are always on
  assert supported(runtime, candidate, gen_empty_fingerprint(), False)


def test_malibu_between_the_ascm_and_the_powertrain_needs_a_sascm_and_the_radar_stream(runtime):
  assert supported(runtime, CAR.CHEVROLET_MALIBU_ASCM, malibu_fingerprint(radar=True), True)
  assert not supported(runtime, CAR.CHEVROLET_MALIBU_ASCM, malibu_fingerprint(radar=True), False)
  assert not supported(runtime, CAR.CHEVROLET_MALIBU_ASCM, malibu_fingerprint(radar=False), True)


@pytest.mark.parametrize('candidate', [CAR.CHEVROLET_BOLT_EUV, CAR.CHEVROLET_SILVERADO, CAR.CHEVROLET_EQUINOX,
                                       CAR.CHEVROLET_VOLT_2019, CAR.CHEVROLET_BOLT_CC])
def test_camera_harness_cars_other_than_the_traverse_do_not_read_the_radar(runtime, candidate):
  # their radar is not read even when its stream shows up on bus 1, so the setting changes nothing there
  assert not supported(runtime, candidate, radar_on_bus1(), True)
