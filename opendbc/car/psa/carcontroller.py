from opendbc.can.packer import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, structs, DT_CTRL
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_steer_angle_limits_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.can_definitions import CanData
from opendbc.car.psa.psacan import (
  create_angle_steering,
  create_lka_steering,
  create_request_takeover,
  create_resume_acc,
  create_steering_hold,
  create_disable_radar,
  create_HS2_DYN1_MDD_ETAT_2B6,
  create_HS2_DYN_MDD_ETAT_2F6,
  create_HS2_DAT_ARTIV_V2_4F6,
  create_HS2_SUPV_ARTIV_796,
  
)
from opendbc.car.psa.values import AngleControllerParams, CarControllerParams, CAR, LKAS_LIMITS, PSA_ADAS_BUS
from numpy import interp
from opendbc.car.psa.values import LongitudinalParams, PSA_LONG_CONTROL
from opendbc.car.common.filter_simple import FirstOrderFilter

try:
  import openpilot.cereal.messaging as messaging
except ImportError:
  try:
    # Compatibility with older openpilot trees, where cereal was top-level.
    from cereal import messaging
  except ImportError:
    # Standalone opendbc tests do not ship cereal.
    messaging = None

import random
import math

SteerControlType = structs.CarParams.SteerControlType


ARTIV_PROGRAMMING_WAIT = 1.0  # seconds of valid CAN before the one-shot request, including while moving
RADAR_IDS = (0x2B6, 0x2F6, 0x4F6, 0x796)
RADAR_TX_TIMEOUTS = {0x2B6: 250_000_000, 0x2F6: 250_000_000, 0x4F6: 500_000_000, 0x796: 2_000_000_000}
RADAR_PHASE_IDS = (0x2B6, 0x2F6, 0x4F6)
RADAR_TX_PERIODS_NS = {0x2B6: 20_000_000, 0x2F6: 20_000_000, 0x4F6: 100_000_000, 0x796: 1_000_000_000}
RADAR_COUNTER_BYTES = {0x2B6: 7, 0x2F6: 6}


def should_preempt_eps_rearm(elapsed, v_ego, current_curvature, model_t, model_yaw_rate, model_speed):
  """Return True when an upcoming curve makes the current straight a good rearm opportunity."""
  if elapsed < CarControllerParams.EPS_REARM_EARLIEST_PERIOD:
    return False

  current_lat_accel = abs(current_curvature) * v_ego ** 2
  if current_lat_accel > CarControllerParams.EPS_REARM_STRAIGHT_LAT_ACCEL:
    return False

  for t, yaw_rate, speed in zip(model_t, model_yaw_rate, model_speed, strict=False):
    if not (math.isfinite(t) and math.isfinite(yaw_rate) and math.isfinite(speed)):
      continue
    if 0.0 < t <= CarControllerParams.EPS_REARM_CURVE_LOOKAHEAD:
      # yaw rate [rad/s] * forward speed [m/s] = lateral acceleration [m/s^2]
      if abs(yaw_rate * speed) >= CarControllerParams.EPS_REARM_CURVE_LAT_ACCEL:
        return True

  return False


def should_request_eps_takeover(elapsed, v_ego, current_curvature, takeover_req_already_sent,
                                model_valid, model_t, model_yaw_rate, model_speed,
                                eps_rearm_period=CarControllerParams.EPS_REARM_PERIOD):
  """Warn before the fixed EPS rearm unless a stable straight is predicted by the deadline."""
  if takeover_req_already_sent:
    return False

  remaining = eps_rearm_period - elapsed
  if remaining <= 0.0 or remaining > CarControllerParams.EPS_TAKEOVER_WARNING_PERIOD:
    return False

  current_lat_accel = abs(current_curvature) * v_ego ** 2
  if current_lat_accel < CarControllerParams.EPS_REARM_CURVE_LAT_ACCEL:
    return False

  if not model_valid:
    return True

  if len(model_t) != len(model_yaw_rate) or len(model_t) != len(model_speed) or len(model_t) < 2:
    return True

  last_t = None
  for t, yaw_rate, speed in zip(model_t, model_yaw_rate, model_speed, strict=True):
    if not (math.isfinite(t) and math.isfinite(yaw_rate) and math.isfinite(speed)):
      return True
    if t < 0.0 or (last_t is not None and t <= last_t):
      return True
    last_t = t

  previous_t = None
  previous_straight = False
  straight_at_deadline = False
  deadline_covered = False
  for t, yaw_rate, speed in zip(model_t, model_yaw_rate, model_speed, strict=True):
    if t <= 0.0:
      continue

    predicted_lat_accel = abs(yaw_rate * speed)
    predicted_straight = predicted_lat_accel <= CarControllerParams.EPS_REARM_STRAIGHT_LAT_ACCEL
    if t >= remaining:
      deadline_covered = True
      deadline_bracket_valid = previous_t is not None and t - previous_t <= CarControllerParams.EPS_TAKEOVER_MODEL_MAX_TIME_GAP
      straight_at_deadline = deadline_bracket_valid and previous_straight and predicted_straight
      break
    previous_t = t
    previous_straight = predicted_straight

  return not (deadline_covered and straight_at_deadline)


def get_safety_CP():
  # use PSA_PEUGEOT_208 for lateral limiting to match safety
  from opendbc.car.psa.interface import CarInterface
  return CarInterface.get_non_essential_params("PSA_PEUGEOT_208")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    CarControllerBase.__init__(self, dbc_names, CP)
    self.latActiveLast = False
    self.packer = CANPacker(dbc_names[Bus.main])
    if CP.carFingerprint in (CAR.PSA_PEUGEOT_208, CAR.PSA_PEUGEOT_508):
      self.apply_angle_last = 0
      self.lat_active = False
      self.VM = VehicleModel(get_safety_CP())
    self.apply_torque_scaled_last = 0
    self.apply_torque_factor = 0
    self.status = 2
    self.takeover_req = 0
    self.start_takeover_repeats = 0
    # Shared latch for both the pre-rearm warning and an immediate curve warning during EPS reactivation.
    self.takeover_req_already_sent = False
    # modelV2 is used for curve prediction and as a lead fallback; radarState provides dRel/vRel directly.
    self.model_sm = None
    if messaging is not None and CP.carFingerprint in (CAR.PSA_PEUGEOT_3008, CAR.PSA_CITROEN_C4_SPACETOURER):
      self.model_sm = messaging.SubMaster(['modelV2', 'radarState'])

    self.car_fingerprint = CP.carFingerprint
    self.params = CarControllerParams(CP)
    self.longitudinal_profile = self.car_fingerprint in (CAR.PSA_PEUGEOT_3008,CAR.PSA_CITROEN_C4_SPACETOURER) and CP.openpilotLongitudinalControl
    self.longitudinal_enabled = (self.longitudinal_profile and not CP.dashcamOnly and not CP.passive
                                 and any(c.safetyModel == structs.CarParams.SafetyModel.psa and c.safetyParam == PSA_LONG_CONTROL
                                         for c in CP.safetyConfigs))
    self.longitudinal_active = False
    self.acc_on_hold = False
    self.longitudinal_braking = False
    # Inactive values also exist when openpilot longitudinal is disabled.
    self.longitudinal_accel = 0.0

    # Last acceleration actually applied; limits positive jerk without delaying braking.
    self.longitudinal_accel_limited = 0.0

    self.longitudinal_potential_torque = LongitudinalParams.INACTIVE_TORQUE

    self.longitudinal_wheel_torque = LongitudinalParams.INACTIVE_TORQUE
    self.longitudinal_min_time = 0.0
    if self.car_fingerprint == CAR.PSA_CITROEN_C4_SPACETOURER:
      self.min_time_gmp_even = LongitudinalParams.MIN_TIME_GMP_EVEN_C4_SPACETOURER
    else:
      self.min_time_gmp_even = LongitudinalParams.MIN_TIME_GMP_EVEN_3008
    self.artiv_programming_requested = False
    self.artiv_probe_last_frame = 0
    # Radar session may run while moving; actuation is gated by longitudinal_enabled.
    self.radar_request_nanos = None
    self.radar_accepted_nanos = None
    self.radar_started_nanos = None
    self.radar_started_frame = None
    self.radar_last_rx_nanos = None
    self.radar_last_bus_nanos = 0
    self.radar_last_diag_reply_nanos = 0
    self.radar_last_tester_present_nanos = None
    self.radar_last_echo_nanos = {}
    self.radar_last_stock_nanos = {}
    self.radar_last_tx_nanos = {}
    self.radar_counters = {}
    self.radar_phase_handover = False
    self.radar_active = False
    self.radar_stop_reason = None
    self.bars = 4
    self.steering_hold_counter = 0
    self.next_steering_hold = random.randint(8, 12)  # ~10Hz con jitter ±20%
    self.last_activation_frame = 0
    self.eps_activation_frame = 0
    self.creep_start_frame = 0
    self.deactivation_in_progress = False
    self.eps_rearm_frames = int(self.params.EPS_REARM_PERIOD / DT_CTRL)
    self.eps_dither_start_frame = -1  # -1 = no burst pending
    self.eps_dither_sign = 1
    self.eps_dither_rng = random.Random()
    self.takeover_msg_duration = int(self.params.TAKEOVER_MSG_DURATION / DT_CTRL)   # 0.1 s = 10 frame
    self.wheel_torque_filter = FirstOrderFilter(0., LongitudinalParams.TORQUE_FILTER_RC, DT_CTRL)
    self.potential_torque_filter = FirstOrderFilter(0., LongitudinalParams.TORQUE_FILTER_RC, DT_CTRL)
    self.brake_accel_filter = FirstOrderFilter(0., LongitudinalParams.BRAKE_FILTER_RC, DT_CTRL)
    self.pitch_filter = FirstOrderFilter(0., LongitudinalParams.PITCH_FILTER_RC, DT_CTRL)
    self.pitch_filter_initialized = False
    self.pitch_valid = True

  def _update_pitch(self, CC):
    # Runs every cycle, also disengaged and while braking, so the grade is always current.
    self.pitch_valid = True
    if len(CC.orientationNED) != 3:
      return
    raw_pitch = CC.orientationNED[1]
    if not math.isfinite(raw_pitch):
      self.pitch_valid = False
      return
    if self.pitch_filter_initialized:
      self.pitch_filter.update(raw_pitch)
    else:
      self.pitch_filter.x = raw_pitch
      self.pitch_filter_initialized = True

  def _reset_longitudinal_torque_filters(self):
    self.wheel_torque_filter.x = 0.0
    self.potential_torque_filter.x = 0.0

  def _filter_longitudinal_torque(self, wheel_torque, potential_torque):
    # Smooth positive torque steps only; reductions stay immediate.
    if wheel_torque > self.wheel_torque_filter.x:
      wheel_torque = self.wheel_torque_filter.update(wheel_torque)
    else:
      self.wheel_torque_filter.x = wheel_torque

    if potential_torque > self.potential_torque_filter.x:
      potential_torque = self.potential_torque_filter.update(potential_torque)
    else:
      self.potential_torque_filter.x = potential_torque

    return wheel_torque, potential_torque

  def _min_time_for_desired_gear(self, counter):
    # 0 when not in GMP; otherwise the stock odd/even pair, selected by COUNTER parity (= GEAR_TYPE).
    if self.longitudinal_min_time == 0.0:
      return 0.0
    if counter & 1:
      return LongitudinalParams.MIN_TIME_GMP_ODD
    return self.min_time_gmp_even

  def _reset_longitudinal_filters(self):
    self._reset_longitudinal_torque_filters()
    self.brake_accel_filter.x = 0.0

  def _radar_message_due(self, address, now_nanos):
    if (not self.radar_phase_handover or self.radar_request_nanos is None
        or now_nanos <= self.radar_request_nanos or self.radar_stop_reason is not None):
      return False

    last_nanos = self.radar_last_stock_nanos.get(address, self.radar_request_nanos)
    last_tx = self.radar_last_tx_nanos.get(address)
    if last_tx is not None and last_tx > last_nanos:
      last_nanos = last_tx
    return now_nanos - last_nanos >= RADAR_TX_PERIODS_NS[address]

  def _next_radar_counter(self, address):
    counter = (self.radar_counters.get(address, 15) + 1) % 16
    self.radar_counters[address] = counter
    return counter

  def _mark_radar_tx(self, address, now_nanos):
    self.radar_last_tx_nanos[address] = now_nanos

  def _stop_radar_session(self, reason):
    self.radar_active = False
    if self.radar_stop_reason is None:
      self.radar_stop_reason = reason

  def process_radar_can(self, can_packets):
    if self.car_fingerprint not in (CAR.PSA_PEUGEOT_3008,CAR.PSA_CITROEN_C4_SPACETOURER):
      return can_packets
    # Genuine RX first (src 129 = TX receipt, 193 = blocked TX).
    for nanos, messages in can_packets:
      for address, data, src in messages:
        if src != PSA_ADAS_BUS:
          continue
        self.radar_last_bus_nanos = max(self.radar_last_bus_nanos, nanos)
        if address in RADAR_IDS:
          self.radar_last_rx_nanos = nanos
          self.radar_last_stock_nanos[address] = nanos
          counter_byte = RADAR_COUNTER_BYTES.get(address)
          if counter_byte is not None and len(data) > counter_byte:
            self.radar_counters[address] = data[counter_byte] >> 4
          if self.radar_active and nanos >= self.radar_started_nanos:
            self._stop_radar_session('stock radar resumed')
        if (address != 0x696 or self.radar_request_nanos is None or nanos <= self.radar_request_nanos
            or self.radar_stop_reason is not None or len(data) < 3):
          continue
        size = data[0]
        if not 2 <= size <= 7 or len(data) < size + 1:
          continue  # only complete ISO-TP single frames, never stale/multiframe fields
        if data[1:3] == b'\x50\x02' and size == 6 and self.radar_accepted_nanos is None:
          self.radar_accepted_nanos = nanos
          self.radar_last_diag_reply_nanos = nanos
        elif (data[1:3] == b'\x7e\x00' and size == 2 and self.radar_active
              and self.radar_last_tester_present_nanos is not None and nanos > self.radar_last_tester_present_nanos):
          self.radar_last_diag_reply_nanos = nanos
        elif size == 3 and data[1] == 0x7F and data[2] in (0x10, 0x3E) and data[3] != 0x78:
          self._stop_radar_session(f'diagnostic refusal {data[2]:02x}/{data[3]:02x}')

    remap_substitute_echoes = self.radar_active or (self.radar_phase_handover and bool(self.radar_last_tx_nanos))
    if not remap_substitute_echoes or self.radar_stop_reason is not None:
      return can_packets
    result = []
    for nanos, messages in can_packets:
      received = []
      for address, data, src in messages:
        if (src == PSA_ADAS_BUS + 128 and address in RADAR_IDS and address in self.radar_last_tx_nanos
            and nanos >= self.radar_last_tx_nanos[address]):
          self.radar_last_echo_nanos[address] = nanos
          src = PSA_ADAS_BUS
        received.append(CanData(address, data, src))
      result.append((nanos, received))
    return result

  def _update_radar_session(self, now_nanos, can_valid):
    if self.radar_request_nanos is None or self.radar_stop_reason is not None:
      return
    if not self.radar_active:
      if now_nanos - self.radar_request_nanos > 1_000_000_000:
        self._stop_radar_session('no confirmed silent radar within 1 s')
        return
      # Start on confirmation unless stock frames arrived at or after the reply.
      if (self.radar_accepted_nanos is None or self.radar_last_rx_nanos is None
          or self.radar_last_rx_nanos >= self.radar_accepted_nanos):
        return
      if not can_valid:
        self._stop_radar_session('vehicle CAN invalid before emulation')
        return
      self.radar_active = True
      self.radar_started_nanos = now_nanos
      self.radar_started_frame = self.frame

    if now_nanos - self.radar_last_bus_nanos > 250_000_000:
      self._stop_radar_session('ADAS bus RX timeout')
    elif any(now_nanos - self.radar_last_echo_nanos.get(addr, self.radar_started_nanos) > timeout for addr, timeout in RADAR_TX_TIMEOUTS.items()):
      self._stop_radar_session('radar TX echo timeout')
    elif now_nanos - self.radar_started_nanos > 250_000_000 and not can_valid:
      # Let echoes/counters settle, then require all vehicle CAN.
      self._stop_radar_session('vehicle CAN invalid')
    elif now_nanos - self.radar_last_diag_reply_nanos > 2_000_000_000:
      self._stop_radar_session('TesterPresent response timeout')

  def _update_longitudinal(self, CC, CS):
    """Prepare explicit CAN inputs. Experimental torque mapping; no emission or scheduling here."""
    # Preserve braking hysteresis, then clear the previous cycle's requests.
    was_braking = self.longitudinal_braking
    self._update_pitch(CC)
    self.acc_on_hold = False
    self.longitudinal_active = False
    self.longitudinal_braking = False
    self.longitudinal_accel = 0.0
    self.longitudinal_potential_torque = LongitudinalParams.INACTIVE_TORQUE
    self.longitudinal_wheel_torque = LongitudinalParams.INACTIVE_TORQUE
    self.longitudinal_min_time = 0.0

    # Configuration and radar session must permit experimental control.
    if not self.longitudinal_enabled or not self.radar_active:
      self.longitudinal_accel_limited = 0.0
      self._reset_longitudinal_filters()
      return

    # Require valid CAN, Sunnypilot enabled, BSI consent and no brake pedal.
    if not CS.out.canValid or not CC.enabled or not CS.out.cruiseState.enabled or CS.out.brakePressed:
      self.longitudinal_accel_limited = 0.0
      self._reset_longitudinal_filters()
      return

    # Gas temporarily suspends ACC only while Sunnypilot and BSI remain enabled.
    if CS.out.gasPressed:
      self.acc_on_hold = True
      self.longitudinal_accel_limited = 0.0
      self._reset_longitudinal_filters()
      return

    if not CC.longActive or not math.isfinite(CC.actuators.accel):
      self.longitudinal_accel_limited = 0.0
      self._reset_longitudinal_filters()
      return

    # Clip at the brake limit: grade-compensated brake entry needs the real request.
    requested_accel = max(
      LongitudinalParams.BRAKE_MIN_ACCEL,
      min(CC.actuators.accel, LongitudinalParams.ACCEL_LOOKUP[-1]),
    )

    # Limit only increasing acceleration; brake requests are smoothed below.
    if requested_accel > self.longitudinal_accel_limited:
      # From braking/coast to throttle: release braking immediately.
      accel_base = max(self.longitudinal_accel_limited, 0.0)

      accel = min(
        requested_accel,
        accel_base + LongitudinalParams.POSITIVE_JERK_MAX * DT_CTRL
      )
    else:
      # Torque reductions remain immediate; direct braking is filtered below.
      accel = requested_accel

    # Keep the service brake through light deceleration and speed holding.
    pitch = 0.0  # No orientation supplied: use the level-road map.
    if len(CC.orientationNED) == 3:
      pitch = self.pitch_filter.x  # last valid value if this cycle's pitch is invalid

    equivalent_accel = accel + ACCELERATION_DUE_TO_GRAVITY * math.sin(pitch)
    # Brake hysteresis on the grade-compensated request, before the jerk limit.
    requested_equivalent_accel = requested_accel + ACCELERATION_DUE_TO_GRAVITY * math.sin(pitch)
    if was_braking:
      leave_brakes = False
      if requested_equivalent_accel > LongitudinalParams.BRAKE_EXIT_ACCEL:
        leave_brakes = True
      if (requested_accel > LongitudinalParams.BRAKE_EXIT_POSITIVE_ACCEL and
          requested_equivalent_accel > LongitudinalParams.BRAKE_ENTER_ACCEL):
        leave_brakes = True
      braking = not leave_brakes
    else:
      braking = requested_accel <= 0.0 and requested_equivalent_accel < LongitudinalParams.BRAKE_ENTER_ACCEL

    # The torque map needs a valid grade; braking does not use it in the command.
    if not braking and not self.pitch_valid:
      self.longitudinal_accel_limited = 0.0
      self._reset_longitudinal_filters()
      return

    if braking:
      # The brake ECU regulates vehicle deceleration: no grade term in the command.
      requested_brake_accel = float(interp(CC.actuators.accel, LongitudinalParams.BRAKE_ACCEL_BP,
                                           LongitudinalParams.BRAKE_ACCEL_V))
      accel = max(LongitudinalParams.BRAKE_MIN_ACCEL, min(requested_brake_accel, 0.0))
      if accel < self.brake_accel_filter.x:
        accel = self.brake_accel_filter.update(accel)
      else:
        # Do not carry braking when the current request calls for less.
        self.brake_accel_filter.x = accel
      self._reset_longitudinal_torque_filters()
    else:
      self.brake_accel_filter.x = 0.0

    # Remember the acceleration actually applied to the vehicle.
    self.longitudinal_accel_limited = accel

    self.longitudinal_active = True
    self.longitudinal_accel = accel
    self.longitudinal_braking = braking
    if not self.longitudinal_braking:
      # Grade compensation for the GMP map only.
      requested_potential_torque = float(interp(equivalent_accel, LongitudinalParams.ACCEL_LOOKUP,
                                                LongitudinalParams.POTENTIAL_TORQUE_LOOKUP))
      requested_wheel_torque = float(interp(equivalent_accel, LongitudinalParams.ACCEL_LOOKUP,
                                            LongitudinalParams.TORQUE_LOOKUP))
      self.longitudinal_wheel_torque, self.longitudinal_potential_torque = self._filter_longitudinal_torque(
        requested_wheel_torque, requested_potential_torque,
      )
      self.longitudinal_min_time = LongitudinalParams.MIN_TIME_GMP_ODD

  def _update_lead_display(self, CC, CS):
    """Return one coherent lead for both 0x2F6 and 0x4F6 and update the cluster target bucket."""
    previous_bars = self.bars
    self.bars = 4  # internal no-target sentinel; restart the bucket when a lead returns
    if not CC.hudControl.leadVisible or self.model_sm is None:
      return None

    self.model_sm.update(0)
    distance = None
    relative_speed = None

    # Prefer radarState because it already exposes the exact dRel/vRel contract needed by ARTIV.
    radar_valid = (self.model_sm.seen['radarState'] and self.model_sm.valid['radarState']
                   and self.model_sm.alive['radarState'])
    if radar_valid:
      lead = self.model_sm['radarState'].leadOne
      if lead.present and math.isfinite(lead.dRel) and math.isfinite(lead.vRel) and lead.dRel >= 0.0:
        distance = float(lead.dRel)
        relative_speed = float(lead.vRel)

    # Model fallback if radarState is unavailable (model v is absolute speed).
    model_valid = (self.model_sm.seen['modelV2'] and self.model_sm.valid['modelV2']
                   and self.model_sm.alive['modelV2'])
    if distance is None and model_valid:
      leads = self.model_sm['modelV2'].leadsV3
      if leads and leads[0].x and leads[0].v:
        model_distance = leads[0].x[0]
        model_speed = leads[0].v[0]
        if (math.isfinite(model_distance) and model_distance >= 0.0 and math.isfinite(model_speed)
            and math.isfinite(CS.out.vEgo)):
          distance = float(model_distance)
          relative_speed = float(model_speed - CS.out.vEgo)

    if distance is None or relative_speed is None or not math.isfinite(CS.out.vEgo):
      return None

    # Keep target values in DBC range; out-of-range encodings mean no target.
    distance = max(0.0, min(distance, 253.0))
    relative_speed = max(-70.0, min(relative_speed, 70.0))
    if CS.out.vEgo > 0.1:
      time_gap = max(0.0, min(distance / CS.out.vEgo, 25.4))
    else:
      time_gap = 25.4
    display_time = min(time_gap, 6.1)

    denominator = 5 + CS.out.vEgo
    if not (math.isfinite(denominator) and denominator > 0):
      return None
    ratio = distance / denominator
    if not math.isfinite(ratio):
      return None

    if previous_bars > 3:
      self.bars = min(3, int(ratio))
    elif ratio > previous_bars + 1.2:
      self.bars = min(3, previous_bars + 1)
    elif ratio < previous_bars - 0.2:
      self.bars = max(0, previous_bars - 1)
    else:
      self.bars = previous_bars

    return {
      'distance': distance,
      'time_gap': time_gap,
      'display_time': display_time,
      'relative_speed': relative_speed,
    }

  def _reset_lat_state(self):
    self.status = 2
    self.apply_torque_factor = 0
    self.deactivation_in_progress = False
    self.eps_activation_frame = 0
    self.takeover_req_already_sent = False
    self._cancel_eps_dither()

  def _eps_dither_burst_time(self):
    return self.params.EPS_DITHER_WAVES / self.params.EPS_DITHER_FREQUENCY

  def _schedule_eps_dither(self):
    # One burst per EPS cycle, random start inside the margins, on a steer frame.
    self.eps_dither_start_frame = -1
    if self.params.EPS_DITHER_AMPLITUDE == 0:
      return

    burst_time = self._eps_dither_burst_time()
    rearm_time = self.eps_rearm_frames * DT_CTRL
    earliest = self.params.EPS_DITHER_START_MARGIN
    latest = rearm_time - self.params.EPS_DITHER_END_MARGIN - burst_time
    if latest < earliest:
      return

    start_time = self.eps_dither_rng.uniform(earliest, latest)
    start_steps = int(round(start_time / (DT_CTRL * self.params.STEER_STEP)))
    self.eps_dither_start_frame = self.frame + start_steps * self.params.STEER_STEP
    self.eps_dither_sign = -self.eps_dither_sign

  def _cancel_eps_dither(self):
    self.eps_dither_start_frame = -1

  def _eps_dither(self):
    if self.params.EPS_DITHER_AMPLITUDE == 0:
      return 0
    if self.eps_dither_start_frame < 0:
      return 0
    if self.frame < self.eps_dither_start_frame:
      return 0

    burst_time = self._eps_dither_burst_time()
    t = (self.frame - self.eps_dither_start_frame) * DT_CTRL
    if t >= burst_time:
      self.eps_dither_start_frame = -1
      return 0

    envelope = math.sin(math.pi * t / burst_time) ** 2
    wave = math.sin(2.0 * math.pi * self.params.EPS_DITHER_FREQUENCY * t)
    value = self.eps_dither_sign * self.params.EPS_DITHER_AMPLITUDE * envelope * wave
    return int(round(value))


  def _start_eps_active_cycle(self):
    self.eps_activation_frame = self.frame
    self.takeover_req_already_sent = False
    self._schedule_eps_dither()

  def _deactivate_eps(self):
    self.status = 2
    self.apply_torque_factor = 0
    self.eps_activation_frame = 0
    self.deactivation_in_progress = True
    self._cancel_eps_dither()

  def _activate_eps(self, CARSTATE, curvature):
    eps_active = CARSTATE.eps_active
    self.deactivation_in_progress = False
    self.eps_activation_frame = 0

    if not eps_active: # and not CS.out.steeringPressed:
      lateral_accel = abs(curvature) * CARSTATE.out.vEgo ** 2
      if not self.takeover_req_already_sent and lateral_accel >= self.params.EPS_ACTIVATE_TAKEOVER_FULL_LAT_ACCEL:
        self.takeover_req = 1
        self.takeover_req_already_sent = True

      self.status = 2 if self.status == 4 else self.status + 1

      # EPS likes a progressive activation of the Torque Factor
      self.apply_torque_factor += 10
      self.apply_torque_factor = min(self.apply_torque_factor, self.params.MAX_TORQUE_FACTOR)

  def _should_preempt_eps_rearm(self, v_ego, current_curvature):
    if self.model_sm is None or self.eps_activation_frame == 0:
      return False

    self.model_sm.update(0)
    if not (self.model_sm.seen['modelV2'] and self.model_sm.valid['modelV2'] and self.model_sm.alive['modelV2']):
      return False

    model = self.model_sm['modelV2']
    elapsed = (self.frame - self.eps_activation_frame) * DT_CTRL
    return should_preempt_eps_rearm(
      elapsed,
      v_ego,
      current_curvature,
      model.orientationRate.t,
      model.orientationRate.z,
      model.velocity.x,
    )

  def _maybe_request_eps_takeover(self, v_ego, current_curvature):
    if self.eps_activation_frame == 0:
      return

    model_valid = False
    model_t = ()
    model_yaw_rate = ()
    model_speed = ()
    if self.model_sm is not None:
      self.model_sm.update(0)
      model_valid = self.model_sm.seen['modelV2'] and self.model_sm.valid['modelV2'] and self.model_sm.alive['modelV2']
      if model_valid:
        model = self.model_sm['modelV2']
        model_t = model.orientationRate.t
        model_yaw_rate = model.orientationRate.z
        model_speed = model.velocity.x

    elapsed = (self.frame - self.eps_activation_frame) * DT_CTRL
    if should_request_eps_takeover(
      elapsed,
      v_ego,
      current_curvature,
      self.takeover_req_already_sent,
      model_valid,
      model_t,
      model_yaw_rate,
      model_speed,
      self.params.EPS_REARM_PERIOD,
    ):
      self.takeover_req = 1
      self.takeover_req_already_sent = True

  def _update_angle(self, CC, CS):
    can_sends = []
    actuators = CC.actuators

    # lateral control
    if self.frame % AngleControllerParams.STEER_STEP == 0:
      # EPS releases on driver override: track measured angle without torque so command stays synced with wheel
      # don't take over a curve beyond the lateral accel limit, safety would block the unwind
      max_angle = get_max_angle_vm(max(CS.out.vEgoRaw, 1), self.VM, AngleControllerParams)
      within_limits = self.lat_active or max(abs(self.apply_angle_last), abs(CS.out.steeringAngleDeg)) < max_angle
      self.lat_active = CC.latActive and not (CS.out.steeringPressed and not CS.eps_active) and within_limits
      target_angle = actuators.steeringAngleDeg if CS.eps_active else CS.out.steeringAngleDeg
      apply_angle = apply_steer_angle_limits_vm(target_angle, self.apply_angle_last, CS.out.vEgoRaw,
                                                CS.out.steeringAngleDeg, self.lat_active, AngleControllerParams, self.VM)

      # EPS disengages on steering override, activation sequence 2->3->4 to re-engage
      # STATUS  -  0: UNAVAILABLE, 1: UNSELECTED, 2: READY, 3: AUTHORIZED, 4: ACTIVE
      if not self.lat_active:
        self.status = 2
      elif not CS.eps_active and not CS.out.steeringPressed:
        self.status = 2 if self.status == 4 else self.status + 1
      else:
        self.status = 4

      can_sends.append(create_angle_steering(self.packer, self.lat_active, apply_angle, self.status))

      self.apply_angle_last = apply_angle

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    self.frame += 1
    return new_actuators, can_sends

  def update(self, CC, CS, now_nanos):
    if self.car_fingerprint in (CAR.PSA_PEUGEOT_208, CAR.PSA_PEUGEOT_508):
      return self._update_angle(CC, CS)
    can_sends = []
    actuators = CC.actuators
    temp_driverSteeringTorque = 0
    new_torque_scaled = 0
    apply_new_torque_scaled = 0
    can_torque = 0

    lat_active = CC.latActive
    if self.car_fingerprint in (CAR.PSA_PEUGEOT_3008, CAR.PSA_CITROEN_C4_SPACETOURER):
      # A defect uses the inactive path, never the activation ladder.
      lat_active = lat_active and getattr(CS, 'eps_state_lka', 0) != 4
      # latActive can lag the wheel-speed threshold; round off float32 noise at 51 km/h.
      lat_active = lat_active and round(CS.speed_kph, 4) > LKAS_LIMITS.ENABLE_SPEED
    if self.CP.steerControlType == SteerControlType.torque:
      if self.frame % self.params.STEER_STEP == 0:
        ladder_frame = self.frame % self.params.EPS_LADDER_STEP == 0
        if not lat_active:
          if self.latActiveLast:
             self.takeover_req = 1
          self._reset_lat_state()
        else:
          if not CS.eps_active:
            if ladder_frame:
              self._activate_eps(CS, actuators.curvature)

          else:
            # first time it enters in the lateral active state, store the frame to check the rearm period
            rearm_due = self.eps_activation_frame > 0 and self.frame >= self.eps_activation_frame + self.eps_rearm_frames
            rearm_before_curve = False
            if ladder_frame:
              rearm_before_curve = self._should_preempt_eps_rearm(CS.out.vEgo, actuators.curvature)
            if rearm_due or rearm_before_curve:
              self._deactivate_eps()
            elif self.deactivation_in_progress:
              self._deactivate_eps()
            else:
              # EPS is active, proceed with lateral control
              if self.eps_activation_frame == 0:
                self._start_eps_active_cycle()
              self.status = 4 # 4: EPS ACTIVE
              if ladder_frame:
                self.takeover_req = 0
                self._maybe_request_eps_takeover(CS.out.vEgo, actuators.curvature)

              # brake: the panda safety refuses non-zero torque, release like an override
              # A sudden opposing input can lower the driver limit faster than
              # the normal 100 Hz ramp can follow, before steeringPressed settles.
              # Release like an override rather than send a rejected command.
              opposing = -CS.out.steeringTorque if self.apply_torque_scaled_last > 0 else CS.out.steeringTorque
              driver_limit = self.params.STEER_MAX + (self.params.STEER_DRIVER_ALLOWANCE -
                             opposing * self.params.STEER_DRIVER_FACTOR) * self.params.STEER_DRIVER_MULTIPLIER
              ramp_exceeds_limit = abs(self.apply_torque_scaled_last) - self.params.STEER_DELTA_DOWN > max(0, driver_limit)
              if CS.out.steeringPressed or CS.out.brakePressed or ramp_exceeds_limit:
                # If the driver is applying torque, give up the assist torque to avoid fighting the driver.
                self.apply_torque_factor = 0
                apply_new_torque_scaled = 0
                self._cancel_eps_dither()
              else:
                actuatorsRequestedTorque = CC.actuators.torque * self.params.STEER_MAX
                ratio = min(1.0, (abs(actuatorsRequestedTorque) / float(self.params.STEER_MAX)) * 1.0) **1.2
                self.apply_torque_factor = int(self.params.MIN_TORQUE_FACTOR + ratio * (self.params.MAX_TORQUE_FACTOR - self.params.MIN_TORQUE_FACTOR))
                self.apply_torque_factor = max(self.params.MIN_TORQUE_FACTOR, min(self.apply_torque_factor, self.params.MAX_TORQUE_FACTOR))
                new_torque_scaled = int(round(actuatorsRequestedTorque * self.apply_torque_factor / 100))
                temp_driverSteeringTorque = CS.out.steeringTorque
                dither = self._eps_dither()
                apply_new_torque_scaled = apply_driver_steer_torque_limits(new_torque_scaled + dither, self.apply_torque_scaled_last,
                                                                temp_driverSteeringTorque, self.params, self.params.STEER_MAX)
                if dither != 0 and apply_new_torque_scaled != new_torque_scaled + dither:
                  # clipped by the limits: stop the burst here
                  self._cancel_eps_dither()
                  apply_new_torque_scaled = apply_driver_steer_torque_limits(new_torque_scaled, self.apply_torque_scaled_last,
                                                                  temp_driverSteeringTorque, self.params, self.params.STEER_MAX)

        if self.apply_torque_factor > 0 and apply_new_torque_scaled != 0:
          can_torque = int(round(apply_new_torque_scaled / self.apply_torque_factor *100))
        else:
          can_torque = 0
        unknown2 = 24
        if self.car_fingerprint in (CAR.PSA_PEUGEOT_3008,CAR.PSA_CITROEN_C4_SPACETOURER) and not lat_active:
          unknown2 = getattr(CS, 'stock_lka_unknown2', 24)
        can_sends.append(create_lka_steering(
          self.packer, lat_active, can_torque, self.apply_torque_factor, self.status, unknown2=unknown2,
        ))
        # Remember the effective (scaled) value for the next frame's rate limit.
        self.apply_torque_scaled_last = apply_new_torque_scaled

    # Radar and longitudinal management; keeps running after ACC disengagement.
    if self.CP.openpilotLongitudinalControl:
      # Take over the stock radar only with openpilot longitudinal enabled.
      if self.longitudinal_enabled and not self.artiv_programming_requested:
        if not CS.out.canValid:
          # Restart the wait only when CAN data is unavailable.
          self.artiv_probe_last_frame = self.frame
        elif self.frame - self.artiv_probe_last_frame >= int(ARTIV_PROGRAMMING_WAIT / DT_CTRL):
          can_sends.append(create_disable_radar())
          self.artiv_programming_requested = True
          self.radar_request_nanos = now_nanos
          self.radar_phase_handover = all(address in self.radar_last_stock_nanos for address in RADAR_PHASE_IDS)

      self._update_radar_session(now_nanos, CS.out.canValid)
      self._update_longitudinal(CC, CS)
      if self.radar_phase_handover and self.radar_request_nanos is not None and self.radar_stop_reason is None:
        due_2b6 = self._radar_message_due(0x2B6, now_nanos)
        due_2f6 = self._radar_message_due(0x2F6, now_nanos)
        due_4f6 = self._radar_message_due(0x4F6, now_nanos)
        due_796 = self._radar_message_due(0x796, now_nanos)
        lead_data = self._update_lead_display(CC, CS) if self.radar_active and (due_2f6 or due_4f6) else None
        lead_detected = lead_data is not None
        acc_waiting = not CS.out.brakePressed and CS.out.vEgoRaw >= self.CP.minEnableSpeed
        if self.acc_on_hold:
          acc_status = 5
        elif self.longitudinal_active:
          acc_status = 4
        elif acc_waiting:
          acc_status = 3
        else:
          acc_status = 2

        if due_2b6:
          counter_2b6 = self._next_radar_counter(0x2B6)
          can_sends.append(create_HS2_DYN1_MDD_ETAT_2B6(
            self.packer, PSA_ADAS_BUS,
            mdd_desired_deceleration=self.longitudinal_accel if self.longitudinal_braking else LongitudinalParams.INACTIVE_ACCEL,
            potential_wheel_torque_request=(2 if self.longitudinal_braking else 1) if self.longitudinal_active else 0,
            min_time_for_desired_gear=self._min_time_for_desired_gear(counter_2b6),
            gmp_potential_wheel_torque=self.longitudinal_potential_torque,
            acc_status=acc_status,
            gmp_wheel_torque=self.longitudinal_wheel_torque,
            wheel_torque_request=int(self.longitudinal_active and not self.longitudinal_braking),
            auto_braking_status=3,
            mdd_decel_type=int(self.longitudinal_braking),
            mdd_decel_control_req=int(self.longitudinal_braking),
            gear_type=counter_2b6 & 1,
            prefill_request=0,
            counter=counter_2b6,
          ))
          self._mark_radar_tx(0x2B6, now_nanos)

        if due_2f6:
          counter_2f6 = self._next_radar_counter(0x2F6)
          can_sends.append(create_HS2_DYN_MDD_ETAT_2F6(
            self.packer, PSA_ADAS_BUS,
            target_detected=int(lead_detected),
            request_takeover=self.takeover_req if self.radar_active and self.longitudinal_enabled else 0,
            blind_sensor=0,
            req_visual_coll_alert_arc=0,
            req_audio_coll_alert_arc=0,
            req_haptic_coll_alert_arc=0,
            inter_vehicle_distance=lead_data['distance'] if lead_detected else 255.5,
            arc_status=6,
            auto_braking_in_progress=0,
            aeb_enabled=0,
            drive_away_request=0,
            display_intervehicle_time=lead_data['display_time'] if lead_detected else 6.2,
            mdd_decel_control_req=int(self.longitudinal_braking),
            auto_braking_status=3,
            counter=counter_2f6,
            target_position=self.bars if lead_detected else 0,
          ))
          self._mark_radar_tx(0x2F6, now_nanos)
          if self.radar_active and self.longitudinal_enabled and self.takeover_req > 0:
            self.start_takeover_repeats += 1
            if self.start_takeover_repeats >= 2:
              self.takeover_req = 0
              self.start_takeover_repeats = 0

        if due_4f6:
          can_sends.append(create_HS2_DAT_ARTIV_V2_4F6(
            self.packer, PSA_ADAS_BUS,
            time_gap=lead_data['time_gap'] if lead_detected else 25.5,
            distance_gap=lead_data['distance'] if lead_detected else 254,
            relative_speed=lead_data['relative_speed'] if lead_detected else 93.8,
            artiv_sensor_state=2,
            target_detected=int(lead_detected),
            artiv_target_change_info=0,
            traffic_direction=0,
          ))
          self._mark_radar_tx(0x4F6, now_nanos)

        if due_796:
          can_sends.append(create_HS2_SUPV_ARTIV_796(
            self.packer, PSA_ADAS_BUS,
            fault_code=0, status_no_config=0, status_partial_wakeup_gmp=0, uce_electr_state=0,
          ))
          self._mark_radar_tx(0x796, now_nanos)
          if self.radar_active:
            can_sends.append(CanData(0x6B6, b'\x02\x3e\x00', PSA_ADAS_BUS))
            self.radar_last_tester_present_nanos = now_nanos
      elif self.radar_active:
        first_radar_msg = len(can_sends)
        radar_frame = self.frame - self.radar_started_frame
        lead_data = None
        if radar_frame % 2 == 0:  # 50 Hz
          counter = (radar_frame // 2) % 16
          lead_data = self._update_lead_display(CC, CS)
          lead_detected = lead_data is not None
          # Actuation only with a confirmed session and authorized longActive.
          acc_waiting = not CS.out.brakePressed and CS.out.vEgoRaw >= self.CP.minEnableSpeed
          if self.acc_on_hold:
            acc_status = 5  # Suspended by accelerator pedal
          elif self.longitudinal_active:
            acc_status = 4  # Active control
          elif acc_waiting:
            acc_status = 3  # Ready for BSI activation
          else:
            acc_status = 2  # Inhibited
          can_sends.append(create_HS2_DYN1_MDD_ETAT_2B6(
            self.packer, PSA_ADAS_BUS,
            mdd_desired_deceleration=self.longitudinal_accel if self.longitudinal_braking else LongitudinalParams.INACTIVE_ACCEL,
            potential_wheel_torque_request=(2 if self.longitudinal_braking else 1) if self.longitudinal_active else 0,
            min_time_for_desired_gear=self._min_time_for_desired_gear(counter),
            gmp_potential_wheel_torque=self.longitudinal_potential_torque,
            # Waiting is announced before the BSI requests ACC; it authorizes nothing.
            acc_status=acc_status,
            gmp_wheel_torque=self.longitudinal_wheel_torque,
            wheel_torque_request=int(self.longitudinal_active and not self.longitudinal_braking),
            auto_braking_status=3,
            mdd_decel_type=int(self.longitudinal_braking),
            mdd_decel_control_req=int(self.longitudinal_braking),
            gear_type=counter & 1,  # observed alternating bit; its DBC name is unverified
            prefill_request=0,
            counter=counter,
          ))
          can_sends.append(create_HS2_DYN_MDD_ETAT_2F6(
            self.packer, PSA_ADAS_BUS,
            target_detected=int(lead_detected),
            request_takeover=self.takeover_req if self.longitudinal_enabled else 0,
            blind_sensor=0,
            req_visual_coll_alert_arc=0,
            req_audio_coll_alert_arc=0,
            req_haptic_coll_alert_arc=0,
            inter_vehicle_distance=lead_data['distance'] if lead_detected else 255.5,
            arc_status=6,
            auto_braking_in_progress=0,
            aeb_enabled=0,
            drive_away_request=0,
            display_intervehicle_time=lead_data['display_time'] if lead_detected else 6.2,
            mdd_decel_control_req=int(self.longitudinal_braking),
            auto_braking_status=3,
            counter=counter,
            target_position=self.bars if lead_detected else 0,
          ))
          # The one periodic 0x2F6 also owns lateral takeover, including when longActive is false.
          if self.longitudinal_enabled and self.takeover_req > 0:
            self.start_takeover_repeats += 1
            if self.start_takeover_repeats >= 2:
              self.takeover_req = 0
              self.start_takeover_repeats = 0
        if radar_frame % 10 == 0:  # 10 Hz; also a 50 Hz frame, so lead_data is fresh above.
          lead_detected = lead_data is not None
          can_sends.append(create_HS2_DAT_ARTIV_V2_4F6(
            self.packer, PSA_ADAS_BUS,
            time_gap=lead_data['time_gap'] if lead_detected else 25.5,
            distance_gap=lead_data['distance'] if lead_detected else 254,
            relative_speed=lead_data['relative_speed'] if lead_detected else 93.8,
            artiv_sensor_state=2,
            target_detected=int(lead_detected),
            # Semantics unknown (route 82 shows 0 and 1): keep the known-safe value.
            artiv_target_change_info=0,
            traffic_direction=0,
          ))
        if radar_frame % 100 == 0:  # 1 Hz
          can_sends.append(create_HS2_SUPV_ARTIV_796(
            self.packer, PSA_ADAS_BUS,
            fault_code=0, status_no_config=0, status_partial_wakeup_gmp=0, uce_electr_state=0,
          ))
          if radar_frame > 0:
            can_sends.append(CanData(0x6B6, b'\x02\x3e\x00', PSA_ADAS_BUS))
            self.radar_last_tester_present_nanos = now_nanos
        # The fixed-cadence fallback needs the same TX timestamps as the
        # phase-aligned path. Only actual bus echoes refresh the watchdog.
        for address, _, bus in can_sends[first_radar_msg:]:
          if bus == PSA_ADAS_BUS and address in RADAR_IDS:
            self._mark_radar_tx(address, now_nanos)

    if self.car_fingerprint in (CAR.PSA_PEUGEOT_3008,CAR.PSA_CITROEN_C4_SPACETOURER):
      if not lat_active:
        self.steering_hold_counter = 0                       # alla ripresa il primo
        self.next_steering_hold = random.randint(8, 12)      # hold-hands parte subito
      else:
        # --- HOLD HANDS (~10 Hz con jitter 8–12 frame) ---
        self.steering_hold_counter += 1
        if self.steering_hold_counter >= self.next_steering_hold:
          can_sends.append(create_steering_hold(self.packer, lat_active, CS.is_dat_dira))
          self.steering_hold_counter = 0
          self.next_steering_hold = random.randint(8, 12)

    if self.car_fingerprint in (CAR.PSA_PEUGEOT_3008,CAR.PSA_CITROEN_C4_SPACETOURER):
      if CC.enabled and CS.out.vEgo < self.params.RESUME_ACC_SPEED and CC.hudControl.leadVisible:
        if self.creep_start_frame == 0:
          self.creep_start_frame = self.frame     # primo frame dentro la finestra
        phase = (self.frame - self.creep_start_frame) % 300
        if phase in (0, 5):
          pressed = 1 if phase == 5 else 0
          msg = CS.hs2_dat_mdd_cmd_452
          counter = (msg['COUNTER'] + 1) % 16
          can_sends.append(create_resume_acc(self.packer, counter, pressed, msg))
      else:
        self.creep_start_frame = 0

    if self.car_fingerprint in (CAR.PSA_PEUGEOT_3008,CAR.PSA_CITROEN_C4_SPACETOURER):
      # The radar session owns 0x2F6 after its request; avoid separate takeover frames.
      radar_session_requested = self.radar_request_nanos is not None
      if self.takeover_req > 0 and self.frame % 2 == 0 and not radar_session_requested: # 50 Hz
        self.start_takeover_repeats +=1
        can_sends.append(create_request_takeover(self.packer, CS.HS2_DYN_MDD_ETAT_2F6,self.takeover_req))
        if self.start_takeover_repeats > 1:
          self.takeover_req = 0
          self.start_takeover_repeats = 0

    # Actuators output
    new_actuators = actuators.as_builder()
    if self.longitudinal_profile:
      new_actuators.accel = self.longitudinal_accel
    if self.CP.steerControlType == SteerControlType.torque:
      new_actuators.torque = self.apply_torque_scaled_last / self.params.STEER_MAX
      new_actuators.torqueOutputCan = self.apply_torque_scaled_last

    if self.frame % self.params.STEER_STEP == 0:
      self.latActiveLast = lat_active

    self.frame += 1
    return new_actuators, can_sends
