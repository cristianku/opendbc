#!/usr/bin/env python3
import unittest
import numpy as np

from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.psa.carcontroller import get_safety_CP
from opendbc.car.psa.values import AngleControllerParams, PSASafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

LANE_KEEP_ASSIST = 0x3F2
IS_DAT_DIRA = 0x495
STEERING = 0x2F5
HS2_DYN_MDD_ETAT_2F6 = 0x2F6
REQ_DIAG_ARTIV = 0x6B6
HS2_DAT_MDD_CMD_452 = 0x452
HS2_SUPV_ARTIV_796 = 0x796
HS2_DAT_ARTIV_V2_4F6 = 0x4F6
HS2_DYN1_MDD_ETAT_2B6 = 0x2B6


class TestPsaTorqueStockSafety(common.CarSafetyTest, common.VehicleSpeedSafetyTest):
  DBC = "psa_aee2010_r3"
  SAFETY_MODEL = CarParams.SafetyModel.psa

  RELAY_MALFUNCTION_ADDRS = {0: (LANE_KEEP_ASSIST,)}
  FWD_BLACKLISTED_ADDRS = {2: [LANE_KEEP_ASSIST]}
  TX_MSGS = [
    [LANE_KEEP_ASSIST, 0],
    [IS_DAT_DIRA, 2],
    [STEERING, 0],
    [HS2_DYN_MDD_ETAT_2F6, 1],
    [REQ_DIAG_ARTIV, 1],
    [HS2_DAT_MDD_CMD_452, 1],
    [HS2_SUPV_ARTIV_796, 1],
    [HS2_DAT_ARTIV_V2_4F6, 1],
    [HS2_DYN1_MDD_ETAT_2B6, 1],
  ]

  MAIN_BUS = 0
  ADAS_BUS = 1
  CAM_BUS = 2

  STANDSTILL_THRESHOLD = 0.1 / 3.6

  def _steer(self, request, factor=100):
    values = {"TORQUE_FACTOR": factor, "TORQUE": request}
    return self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, values)

  def _lateral_steer_msg(self):
    return self._steer(1)

  def test_torque_envelope(self):
    for sign in (1, -1):
      self.safety.set_controls_allowed(False)
      self.assertFalse(self._tx(self._steer(sign)))
      self.assertTrue(self._tx(self._steer(0, 0)))
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(self._steer(9 * sign)))
      for t in range(2, 151, 2):
        self.assertTrue(self._tx(self._steer(t * sign)))
      self.assertFalse(self._tx(self._steer(151 * sign)))
      self.assertFalse(self._tx(self._steer(sign, 0)))

  def test_supervision_frame_shape(self):
    for size in range(9):
      for bus in (0, 1, 2):
        frame = common.make_msg(bus, HS2_SUPV_ARTIV_796, size)
        self.assertEqual(self._tx(frame), (bus, size) == (1, 8))
    for bit in range(64):
      self.assertFalse(self._tx(common.make_msg(1, HS2_SUPV_ARTIV_796, dat=(1 << bit).to_bytes(8, "little"))))

  def _pcm_status_msg(self, enable):
    values = {"RVV_ACC_ACTIVATION_REQ": enable}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _speed_msg(self, speed):
    wheels = ("P263_VehV_VPsvValWhlFrtL", "P264_VehV_VPsvValWhlFrtR", "P265_VehV_VPsvValWhlBckL", "P266_VehV_VPsvValWhlBckR")
    return self.packer.make_can_msg_safety("Dyn4_FRE", self.MAIN_BUS, dict.fromkeys(wheels, speed * 3.6))

  def _abr_msg(self, speed):
    values = {"VITESSE_VEHICULE_ROUES": speed * 3.6}
    return self.packer.make_can_msg_safety("HS2_DYN_ABR_38D", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"P013_MainBrake": brake}
    return self.packer.make_can_msg_safety("Dat_BSI", self.CAM_BUS, values)

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("DRIVER", self.CAM_BUS, {"GAS_PEDAL": int(gas * 100)})

  def test_rx_hook(self):
    # speed
    for _ in range(10):
      self.assertTrue(self._rx(self._abr_msg(0)))
    msg = self._abr_msg(0)
    # invalidate checksum
    msg[0].data[5] = 0x00
    self.assertFalse(self._rx(msg))

    # cruise
    for _ in range(10):
      self.assertTrue(self._rx(self._pcm_status_msg(0)))
    msg = self._pcm_status_msg(0)
    # invalidate checksum
    msg[0].data[5] = 0x00
    self.assertFalse(self._rx(msg))
    msg = self._pcm_status_msg(0)
    # write to unused payload byte
    msg[0].data[6] = 0xAB
    self.assertTrue(self._rx(msg))

  # [artiv probe] - START
  def test_artiv_neutral_messages(self):
    from opendbc.can.packer import CANPacker
    from opendbc.car.psa import psacan

    packer = CANPacker('psa_aee2010_r3')
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for counter in range(16):
        messages = [
          psacan.create_HS2_DYN1_MDD_ETAT_2B6(
            packer, self.ADAS_BUS, mdd_desired_deceleration=2.05, potential_wheel_torque_request=0,
            min_time_for_desired_gear=0, gmp_potential_wheel_torque=-4000, acc_status=2, gmp_wheel_torque=-4000,
            wheel_torque_request=0, auto_braking_status=3, mdd_decel_type=0, mdd_decel_control_req=0,
            gear_type=counter & 1, prefill_request=0, counter=counter,
          ),
          psacan.create_HS2_DYN_MDD_ETAT_2F6(
            packer, self.ADAS_BUS, target_detected=0, request_takeover=0, blind_sensor=0,
            req_visual_coll_alert_arc=0, req_audio_coll_alert_arc=0, req_haptic_coll_alert_arc=0,
            inter_vehicle_distance=255.5, arc_status=6, auto_braking_in_progress=0, aeb_enabled=0,
            drive_away_request=0, display_intervehicle_time=6.2, mdd_decel_control_req=0,
            auto_braking_status=3, counter=counter, target_position=0,
          ),
          psacan.create_HS2_DAT_ARTIV_V2_4F6(
            packer, self.ADAS_BUS, time_gap=25.5, distance_gap=254, relative_speed=93.8,
            artiv_sensor_state=2, target_detected=0, artiv_target_change_info=0, traffic_direction=0,
          ),
          psacan.create_HS2_SUPV_ARTIV_796(
            packer, self.ADAS_BUS, fault_code=0, status_no_config=0, status_partial_wakeup_gmp=0, uce_electr_state=0,
          ),
        ]
        for address, data, bus in messages:
          self.assertTrue(self._tx(libsafety_py.make_CANPacket(address, bus, data)))

  def test_artiv_short_tester_present(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in range(3):
        for subfunction in range(256):
          dat = bytes((2, 0x3E, subfunction))
          self.assertEqual(self._tx(common.make_msg(bus, REQ_DIAG_ARTIV, dat=dat)),
                           bus == self.ADAS_BUS and subfunction == 0)

    for dat in (b"\x02\x10\x03", b"\x02\x27\x01",
                b"\x01\x3E\x00", b"\x02\x3E", b"\x02\x3E\x00\x00"):
      self.assertFalse(self._tx(common.make_msg(self.ADAS_BUS, REQ_DIAG_ARTIV, dat=dat)), dat.hex())

  def test_artiv_short_programming_session(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in range(3):
        for subfunction in range(256):
          dat = bytes((2, 0x10, subfunction))
          self.assertEqual(self._tx(common.make_msg(bus, REQ_DIAG_ARTIV, dat=dat)),
                           bus == self.ADAS_BUS and subfunction == 2)
    for dat in (b"\x01\x10\x02", b"\x02\x10", b"\x02\x10\x02\x00"):
      self.assertFalse(self._tx(common.make_msg(self.ADAS_BUS, REQ_DIAG_ARTIV, dat=dat)), dat.hex())
  # [artiv probe] - END

  def test_artiv_diagnostics(self):
    allowed = (
      b"\x02\x10\x02\x00\x00\x00\x00\x00",  # programming session
      b"\x02\x3E\x00\x00\x00\x00\x00\x00",  # TesterPresent with response
      b"\x02\x3E\x80\x00\x00\x00\x00\x00",  # TesterPresent, suppress positive response
    )
    for dat in allowed:
      self.assertTrue(self._tx(common.make_msg(self.ADAS_BUS, REQ_DIAG_ARTIV, dat=dat)), dat.hex())

    blocked = (
      b"\x02\x10\x01\x00\x00\x00\x00\x00",  # default session
      b"\x02\x10\x03\x00\x00\x00\x00\x00",  # extended session
      b"\x02\x27\x01\x00\x00\x00\x00\x00",  # SecurityAccess
      b"\x02\x10\x02\x80\x00\x00\x00\x00",  # non-zero padding
    )
    for dat in blocked:
      self.assertFalse(self._tx(common.make_msg(self.ADAS_BUS, REQ_DIAG_ARTIV, dat=dat)), dat.hex())


class SafetyLimits(AngleControllerParams):
  ANGLE_LIMITS = AngleSteeringLimitsVM(390)  # safety uses the ISO limits


class TestPsaSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  DBC = "psa_aee2010_r3"
  SAFETY_MODEL = CarParams.SafetyModel.psa

  RELAY_MALFUNCTION_ADDRS = {0: (LANE_KEEP_ASSIST,)}
  FWD_BLACKLISTED_ADDRS = {2: [LANE_KEEP_ASSIST]}
  TX_MSGS = [[1010, 0]]

  MAIN_BUS = 0
  ADAS_BUS = 1
  CAM_BUS = 2
  ANGLE_BUS = MAIN_BUS

  STEER_ANGLE_MAX = 390
  DEG_TO_CAN = 10

  LATERAL_FREQUENCY = 20  # Hz

  cnt_angle_cmd = 0

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(get_safety_CP())

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, SafetyLimits)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    values = {"DRIVE": 1, "LXA_ACTIVATION": 1, "SET_ANGLE": angle, "TORQUE_FACTOR": 100 if enabled else 0}
    return self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, values)

  def _angle_meas_msg(self, angle: float):
    values = {"ANGLE": angle}
    return self.packer.make_can_msg_safety("STEERING_ALT", self.ANGLE_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"RVV_ACC_ACTIVATION_REQ": enable}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _speed_msg(self, speed):
    values = {"VITESSE_VEHICULE_ROUES": speed * 3.6}
    return self.packer.make_can_msg_safety("HS2_DYN_ABR_38D", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"P013_MainBrake": brake}
    return self.packer.make_can_msg_safety("Dat_BSI", self.CAM_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": int(gas * 100)}
    return self.packer.make_can_msg_safety("DRIVER", self.CAM_BUS, values)

  def test_rx_quality_flag(self):
    # VITESSE_VEHICULE_ROUES == 0xFFFF is Invalid
    for raw in (0, 1, 0x00FF, 0xFF00, 0xFEFF, 0xFFFE, 0xFFFF):
      err_msg = f"HS2_DYN_ABR_38D VITESSE_VEHICULE_ROUES={raw:#x}"
      self._reset_safety_hooks()
      msg = self._raw_msg("HS2_DYN_ABR_38D", self.MAIN_BUS, {"VITESSE_VEHICULE_ROUES": raw})
      if raw == 0xFFFF:
        self.assertTrue(self._rx_invalid(msg, err_msg), err_msg)
        self.assertTrue(self._rx(self._raw_msg("HS2_DYN_ABR_38D", self.MAIN_BUS, {"VITESSE_VEHICULE_ROUES": 0})), err_msg)
      else:
        self.assertTrue(self._rx(msg), err_msg)

  def test_gas_msg_lengths(self):
    for length in (6, 7):
      self._reset_safety_hooks()
      for gas in (1, 0):
        self.assertTrue(self._rx(common.make_msg(self.CAM_BUS, 0x56E, dat=bytes([0, 0, 0, gas]).ljust(length, b"\x00"))))
        self.assertEqual(gas, self.safety.get_gas_pressed_prev())

  def test_vehicle_moving_bits(self):
    self._test_signal_bits(self._vehicle_moving_msg, self.safety.get_vehicle_moving, self.STANDSTILL_THRESHOLD,
                           invalid_raws={"VITESSE_VEHICULE_ROUES": {0xFFFF}})

  def test_angle_cmd_when_enabled(self):
    # lateral accel and jerk limits, safety allows one CAN unit of tolerance
    for speed in np.linspace(1, 40, 100):
      speed = common.round_speed(common.away_round(speed * 360) / 360)  # 0.01 km/h on CAN
      self._reset_speed_measurement(speed + 1)  # safety fudges the speed
      max_angle = int(get_max_angle_vm(speed, self.VM, SafetyLimits) * self.DEG_TO_CAN + 1)
      max_delta = int(get_max_angle_delta_vm(speed, self.VM, SafetyLimits) * self.DEG_TO_CAN + 1)

      for last, limit in ((max_angle, max_angle), (0, max_delta)):
        if limit >= self.STEER_ANGLE_MAX * self.DEG_TO_CAN:
          continue
        for sign in (-1, 1):
          for over in (0, 1):
            self.safety.set_controls_allowed(True)
            self.safety.set_desired_angle_last(sign * last)
            self.assertEqual(not over, self._tx(self._angle_cmd_msg(sign * (limit + over) / self.DEG_TO_CAN, True)))

  def test_torque_factor(self):
    self.safety.set_controls_allowed(False)
    for torque_factor in range(101):
      values = {"DRIVE": 1, "LXA_ACTIVATION": 1, "TORQUE_FACTOR": torque_factor}
      self.assertEqual(torque_factor == 0, self._tx(self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, values)))

  def test_angle_profile_rejects_torque_and_radar(self):
    self.safety.set_controls_allowed(True)
    for drive, lxa, torque in ((0, 0, 0), (0, 1, 0), (1, 0, 0), (1, 1, 1), (1, 1, -1)):
      values = {"DRIVE": drive, "LXA_ACTIVATION": lxa, "TORQUE_FACTOR": 100, "TORQUE": torque}
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, values)))
    self.assertFalse(self._tx(common.make_msg(self.ADAS_BUS, REQ_DIAG_ARTIV, dat=b"\x02\x10\x02")))
    self.assertFalse(self._tx(common.make_msg(self.ADAS_BUS, HS2_SUPV_ARTIV_796)))

  def test_angle_feedback_isolated_by_bus(self):
    for _ in range(8):
      self.assertTrue(self._rx(self._angle_meas_msg(3.5)))
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("STEERING_ALT", 2 - self.ANGLE_BUS, {"ANGLE": -9})))
    self.assertEqual(self.safety.get_angle_meas_min(), 35)
    self.assertEqual(self.safety.get_angle_meas_max(), 35)


class TestPsaIgnition(common.CanIgnitionSafetyTest):
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {1, 2, 3}  # IS_DAT_BSI_432->ETAT_PRINCIP_SEV 0=stop, 1=ignition on, 2=cranking
  IGNITION_COUNTER_MOD = 16
  IGNITION_BUSES = (0, 2)  # the BSI is on bus 2 and only reaches bus 0 while the relay is open

  def _ignition_msg(self, value, counter=None, bus=0):
    assert counter is not None  # IGNITION_COUNTER_MOD is set
    return common.make_msg(bus, 0x432, dat=bytes([0, counter, 0, 0, 0, 0, value, 0]))

  def test_ignition_engine_running(self):
    for running, ign in ((0x2, True), (0x4, True), (0x0, False)):
      self.safety.ignition_can_hook(common.make_msg(0, 0x348, dat=bytes([0, 0, 0, 0, 0, running, 0, 0])))
      self.assertEqual(self.safety.get_ignition_can(), ign)


class TestPsaStockSafety(TestPsaSafetyBase):
  SAFETY_PARAM = PSASafetyFlags.ANGLE_MAIN_BUS.value


class TestPsaAngleCamBusSafety(TestPsaSafetyBase):
  SAFETY_PARAM = PSASafetyFlags.ANGLE_CAM_BUS.value
  ANGLE_BUS = TestPsaSafetyBase.CAM_BUS


if __name__ == "__main__":
    unittest.main()
