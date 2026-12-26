from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.psa import carcontroller as psa_carcontroller
from opendbc.car.psa.carcontroller import should_preempt_eps_rearm
from opendbc.car.psa.interface import CarInterface
from opendbc.car.psa.psacan import create_disable_radar
from opendbc.car.psa.values import CAR, CarControllerParams, PSA_ADAS_BUS


def test_stock_setpoint_changes_are_reported_through_pcm_cruise():
  from opendbc.can.packer import CANPacker

  cp = CarInterface.get_non_essential_params(CAR.PSA_PEUGEOT_3008)
  assert cp.pcmCruise
  interface = CarInterface(cp)
  interface.update([(0, [])])
  packer = CANPacker('psa_aee2010_r3')
  for frame, speed in enumerate((60, 62, 62, 60, 60, 255), 1):
    msg = packer.make_can_msg('HS2_DAT_MDD_CMD_452', 1, {
      'RVV_ACC_ACTIVATION_REQ': speed != 255, 'LONGITUDINAL_REGULATION_TYPE': 3, 'SPEED_SETPOINT': speed,
    })
    state = interface.update([(frame * 50_000_000, [msg])])
    assert state.cruiseState.enabled == (speed != 255)
    assert round(state.cruiseState.speed * 3.6) == speed
    assert not state.buttonEvents


# [artiv probe] - START
def test_disable_radar_programming_session():
  msg = create_disable_radar()

  assert msg.address == 0x6B6
  assert msg.src == PSA_ADAS_BUS
  assert msg.dat == b"\x02\x10\x02"
# [artiv probe] - END


# [artiv probe] - START
def _artiv_test_controller(platform=CAR.PSA_PEUGEOT_3008):
  cp = CarInterface.get_params(platform, {bus: {} for bus in range(3)}, [], True, False, False)
  cp.dashcamOnly = False  # Exercise the opted-in controller in isolation.
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)
  cs = SimpleNamespace(eps_active=False, out=structs.CarState())
  return controller, cs


def _artiv_messages_at(controller, cs, frame, stationary=True, can_valid=True):
  controller.frame = frame
  cs.out.standstill = stationary
  cs.out.vEgo = 0.0 if stationary else 5.0
  cs.out.canValid = can_valid
  _, can_sends = controller.update(structs.CarControl().as_reader(), cs, frame * 10_000_000)
  return [msg for msg in can_sends if msg[0] == 0x6B6]


def test_artiv_requests_programming_once_after_stationary_wait():
  controller, cs = _artiv_test_controller()
  sent = []
  for frame in range(10001):
    sent.extend((frame, msg[2], msg[1]) for msg in _artiv_messages_at(controller, cs, frame))

  assert sent == [
    (100, 1, b"\x02\x10\x02"),
  ]


def test_artiv_wait_counts_valid_can_frames_even_in_motion():
  controller, cs = _artiv_test_controller()
  for frame, stationary in ((0, True), (1, False), (98, True), (99, False)):
    assert not _artiv_messages_at(controller, cs, frame, stationary)

  msgs = _artiv_messages_at(controller, cs, 100, False)
  assert [(msg[2], msg[1]) for msg in msgs] == [(1, b"\x02\x10\x02")]

  for frame, stationary in ((2250, False), (7000, False), (7499, True)):
    assert not _artiv_messages_at(controller, cs, frame, stationary)

  for frame in (7500, 7501, 8000, 10000, 12000):
    assert not _artiv_messages_at(controller, cs, frame)


def test_artiv_restarts_wait_after_invalid_can():
  controller, cs = _artiv_test_controller()
  assert not _artiv_messages_at(controller, cs, 1000, can_valid=False)
  assert not _artiv_messages_at(controller, cs, 1099)
  assert [data for _, data, _ in _artiv_messages_at(controller, cs, 1100)] == [b"\x02\x10\x02"]


def test_artiv_programming_is_not_enabled_for_other_psa_platforms():
  for platform in CAR:
    if platform not in {CAR.PSA_CITROEN_C4_SPACETOURER, CAR.PSA_PEUGEOT_3008}:
      controller, cs = _artiv_test_controller(platform)
      for frame in (200, 1000, 1500, 10000):
        assert not _artiv_messages_at(controller, cs, frame)
# [artiv probe] - END


def test_eps_reactivation_requests_immediate_takeover_on_full_curve():
  cp = CarInterface.get_non_essential_params(CAR.PSA_CITROEN_C4_SPACETOURER)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)

  cs = SimpleNamespace(eps_active=False, out=structs.CarState())
  cs.out.vEgo = 20.0

  controller._activate_eps(cs, 0.0025)  # 1.0 m/s^2 lateral acceleration

  assert controller.takeover_req == 1
  assert controller.takeover_req_already_sent


def test_eps_reactivation_never_requests_takeover_on_gentle_curve():
  cp = CarInterface.get_non_essential_params(CAR.PSA_CITROEN_C4_SPACETOURER)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)

  cs = SimpleNamespace(eps_active=False, out=structs.CarState())
  cs.out.vEgo = 20.0

  controller._activate_eps(cs, 0.00249)  # 0.996 m/s^2, just below the threshold
  controller.frame = 10_000
  controller._activate_eps(cs, 0.00249)

  assert controller.takeover_req == 0
  assert not controller.takeover_req_already_sent


def test_eps_reactivation_immediate_takeover_is_not_repeated():
  cp = CarInterface.get_non_essential_params(CAR.PSA_CITROEN_C4_SPACETOURER)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)

  cs = SimpleNamespace(eps_active=False, out=structs.CarState())
  cs.out.vEgo = 20.0

  controller._activate_eps(cs, 0.005)
  assert controller.takeover_req == 1

  controller.takeover_req = 0
  controller._activate_eps(cs, 0.005)

  assert controller.takeover_req == 0


# [eps curve] - START
def test_eps_rearm_is_preempted_for_curve_inside_fixed_lookahead():
  model_t = [0.0, 3.0, 5.0, 5.1, 6.0]
  model_yaw_rate = [0.0, 0.0, 0.04, 0.0, 0.0]
  model_speed = [20.0] * len(model_t)

  assert CarControllerParams.EPS_REARM_CURVE_LOOKAHEAD == 5.0
  assert should_preempt_eps_rearm(3.0, 20.0, 0.0, model_t, model_yaw_rate, model_speed)


def test_eps_rearm_is_not_preempted_too_early_or_beyond_lookahead():
  model_t = [0.0, 3.0, 5.0, 5.1, 6.0]
  model_yaw_rate = [0.0, 0.0, 0.0, 0.04, 0.04]
  model_speed = [20.0] * len(model_t)

  assert not should_preempt_eps_rearm(2.99, 20.0, 0.0, model_t, model_yaw_rate, model_speed)
  assert not should_preempt_eps_rearm(3.0, 20.0, 0.0, model_t, model_yaw_rate, model_speed)


def test_eps_rearm_is_not_preempted_while_already_cornering():
  model_t = [0.0, 3.0, 4.0, 5.0]
  model_yaw_rate = [0.04] * len(model_t)
  model_speed = [20.0] * len(model_t)

  assert not should_preempt_eps_rearm(4.0, 20.0, 0.002, model_t, model_yaw_rate, model_speed)
# [eps curve] - END


def test_eps_takeover_is_requested_when_curve_reaches_rearm_deadline():
  model_t = [0.0, 0.5, 1.0, 1.5, 2.0]
  model_yaw_rate = [0.04] * len(model_t)
  model_speed = [20.0] * len(model_t)

  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True, model_t, model_yaw_rate, model_speed,
  )


def test_eps_takeover_is_not_requested_before_warning_window():
  assert not psa_carcontroller.should_request_eps_takeover(
    9.99, 20.0, 0.002, False, False, [], [], [],
  )


def test_eps_takeover_is_not_requested_while_currently_straight():
  assert not psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.0005, False, False, [], [], [],
  )


def test_eps_takeover_is_not_repeated_after_shared_latch_is_set():
  assert not psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, True, False, [], [], [],
  )


def test_eps_takeover_is_suppressed_when_curve_ends_before_rearm():
  model_t = [0.0, 0.5, 1.0, 1.5, 2.0]
  model_yaw_rate = [0.04, 0.04, 0.0, 0.0, 0.0]
  model_speed = [20.0] * len(model_t)

  assert not psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True, model_t, model_yaw_rate, model_speed,
  )


def test_eps_takeover_is_requested_without_stable_straight_before_rearm():
  model_t = [0.0, 0.5, 1.0, 1.5, 2.0]
  model_yaw_rate = [0.04, 0.0, 0.0, 0.04, 0.0]
  model_speed = [20.0] * len(model_t)

  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True, model_t, model_yaw_rate, model_speed,
  )


def test_eps_takeover_is_requested_when_model_is_invalid():
  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, False, [], [], [],
  )


def test_eps_takeover_is_requested_when_prediction_does_not_reach_rearm():
  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True, [0.0, 0.5, 1.0], [0.04, 0.0, 0.0], [20.0, 20.0, 20.0],
  )


def test_eps_takeover_is_requested_when_prediction_contains_invalid_data():
  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True,
    [0.0, 0.5, 1.0, 1.5, 2.0], [0.04, 0.0, float('nan'), 0.0, 0.0], [20.0] * 5,
  )


def test_eps_takeover_is_requested_when_prediction_timestamps_are_unordered():
  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True,
    [0.0, 1.9, 100.0, 2.0], [0.04, 0.0, 0.0, 0.04], [20.0] * 4,
  )


def test_eps_takeover_is_requested_when_deadline_bracket_is_too_sparse():
  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True,
    [0.0, 1.9, 100.0], [0.04, 0.0, 0.0], [20.0] * 3,
  )


def test_eps_takeover_is_requested_when_prediction_vectors_are_misaligned():
  assert psa_carcontroller.should_request_eps_takeover(
    10.0, 20.0, 0.002, False, True,
    [0.0, 1.0, 1.5, 2.0], [0.04, 0.0, 0.0, 0.0, 0.0], [20.0] * 4,
  )


def test_eps_deactivation_keeps_shared_takeover_latch_set():
  controller = psa_carcontroller.CarController.__new__(psa_carcontroller.CarController)
  controller.frame = 1200
  controller.takeover_req_already_sent = True

  controller._deactivate_eps()

  assert controller.takeover_req_already_sent


def test_lateral_reset_clears_shared_takeover_latch():
  controller = psa_carcontroller.CarController.__new__(psa_carcontroller.CarController)
  controller.takeover_req_already_sent = True

  controller._reset_lat_state()

  assert not controller.takeover_req_already_sent


def test_eps_takeover_request_sets_existing_shared_latch():
  cp = CarInterface.get_non_essential_params(CAR.PSA_PEUGEOT_3008)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)
  controller.frame = 1200
  controller.eps_activation_frame = 200
  controller.model_sm = None

  controller._maybe_request_eps_takeover(20.0, 0.002)

  assert controller.takeover_req == 1
  assert controller.takeover_req_already_sent


def test_new_eps_active_cycle_clears_shared_takeover_latch():
  controller = psa_carcontroller.CarController.__new__(psa_carcontroller.CarController)
  controller.frame = 1300
  controller.eps_activation_frame = 0
  controller.takeover_req_already_sent = True
  controller.params = SimpleNamespace(EPS_DITHER_AMPLITUDE=0)

  controller._start_eps_active_cycle()

  assert controller.eps_activation_frame == 1300
  assert not controller.takeover_req_already_sent


def test_active_eps_sends_takeover_without_releasing_steering_torque():
  cp = CarInterface.get_non_essential_params(CAR.PSA_PEUGEOT_3008)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)
  controller.model_sm = None
  controller.frame = 1005
  controller.eps_activation_frame = 5

  cc = structs.CarControl()
  cc.latActive = True
  cc.actuators.torque = 0.5
  cc.actuators.curvature = 0.002
  cs = SimpleNamespace(
    eps_active=True,
    speed_kph=72.0,
    out=structs.CarState(),
    HS2_DYN_MDD_ETAT_2F6={},
  )
  cs.out.vEgo = 20.0
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0.0

  actuators, _ = controller.update(cc.as_reader(), cs, 0)
  actuators_next, can_sends = controller.update(cc.as_reader(), cs, 0)

  assert controller.takeover_req_already_sent
  assert controller.status == 4
  assert actuators.torque > 0.0
  assert actuators_next.torque >= actuators.torque

  takeover_msgs = [msg for msg in can_sends if msg[0] == 0x2F6]
  assert len(takeover_msgs) == 1
  assert (takeover_msgs[0][1][0] >> 1) & 0x3 == 1


def test_c4_spacetourer_uses_12_second_eps_rearm_deadline():
  cp = CarInterface.get_non_essential_params(CAR.PSA_CITROEN_C4_SPACETOURER)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)
  controller.model_sm = None
  controller.frame = 1200
  controller.eps_activation_frame = 5

  cc = structs.CarControl()
  cc.latActive = True
  cs = SimpleNamespace(eps_active=True, speed_kph=72.0, out=structs.CarState())
  cs.out.vEgo = 20.0
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0.0

  controller.update(cc.as_reader(), cs, 0)
  assert controller.status == 4

  controller.frame = 1205
  controller.update(cc.as_reader(), cs, 0)
  assert controller.status == 2
  assert controller.deactivation_in_progress


def test_peugeot_3008_keeps_12_second_eps_rearm_deadline():
  cp = CarInterface.get_non_essential_params(CAR.PSA_PEUGEOT_3008)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)
  controller.model_sm = None
  controller.frame = 1200
  controller.eps_activation_frame = 5

  cc = structs.CarControl()
  cc.latActive = True
  cs = SimpleNamespace(eps_active=True, speed_kph=72.0, out=structs.CarState())
  cs.out.vEgo = 20.0
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0.0

  controller.update(cc.as_reader(), cs, 0)
  assert controller.status == 4

  controller.frame = 1205
  controller.update(cc.as_reader(), cs, 0)
  assert controller.status == 2
  assert controller.deactivation_in_progress


def test_c4_spacetourer_takeover_warning_starts_at_10_seconds():
  cp = CarInterface.get_non_essential_params(CAR.PSA_CITROEN_C4_SPACETOURER)
  controller = psa_carcontroller.CarController({Bus.main: 'psa_aee2010_r3'}, cp)
  controller.model_sm = None
  controller.eps_activation_frame = 5

  controller.frame = 1004
  controller._maybe_request_eps_takeover(20.0, 0.002)
  assert controller.takeover_req == 0
  assert not controller.takeover_req_already_sent

  controller.frame = 1005
  controller._maybe_request_eps_takeover(20.0, 0.002)
  assert controller.takeover_req == 1
  assert controller.takeover_req_already_sent
