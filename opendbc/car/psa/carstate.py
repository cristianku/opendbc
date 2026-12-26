from opendbc.car import structs, Bus
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.psa.values import CAR, DBC, AngleControllerParams, CarControllerParams
from opendbc.car.interfaces import CarStateBase
import copy
import math
from opendbc.car.common.filter_simple import FirstOrderFilter  # NB: version inside opendbc (like Toyota), NOT openpilot.common
from opendbc.car import DT_CTRL


GearShifter = structs.CarState.GearShifter


class CarState(CarStateBase):
  # Low-pass of the noisy DRIVER_TORQUE, feeds steeringPressed only.
  def __init__(self, CP):
    super().__init__(CP)
    self.driver_torque_filter = FirstOrderFilter(0., 0.05, DT_CTRL)
    self.eps_state_lka = 0
    self.stock_lka_unknown2 = 24  # Preserve the existing payload until the first camera sample.
    self.speed_kph = 0.0
    self.actual_gear = 0

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.main]
    cp_adas = can_parsers[Bus.adas]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    torque_car = self.CP.carFingerprint in (CAR.PSA_PEUGEOT_3008, CAR.PSA_CITROEN_C4_SPACETOURER)
    if torque_car:
      self.parse_wheel_speeds(ret,
        cp.vl['Dyn4_FRE']['P263_VehV_VPsvValWhlFrtL'],
        cp.vl['Dyn4_FRE']['P264_VehV_VPsvValWhlFrtR'],
        cp.vl['Dyn4_FRE']['P265_VehV_VPsvValWhlBckL'],
        cp.vl['Dyn4_FRE']['P266_VehV_VPsvValWhlBckR'],
      )
      ret.standstill = ret.vEgoRaw <= 0.1 * CV.KPH_TO_MS
      self.speed_kph = ret.vEgoRaw * CV.MS_TO_KPH
      ret.gasPressed = cp.vl['Dyn5_CMM']['P334_ACCPed_Position'] > 0
    else:
      ret.vEgoRaw = cp.vl['HS2_DYN_ABR_38D']['VITESSE_VEHICULE_ROUES'] * CV.KPH_TO_MS
      ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
      ret.standstill = ret.vEgoRaw == 0
      ret.gasPressed = cp_cam.vl['DRIVER']['GAS_PEDAL'] > 0
    ret.yawRate = cp_adas.vl['HS2_DYN_UCF_MDD_32D']['VITESSE_LACET_BRUTE'] * CV.DEG_TO_RAD

    # brake pressed
    ret.brakePressed = bool(cp_cam.vl['Dat_BSI']['P013_MainBrake'])

    # parking brake
    ret.parkingBrake = cp.vl['Dyn_EasyMove']['P337_Com_stPrkBrk'] == 1 # 0: disengaged, 1: engaged, 3: brake actuator moving

    # steering wheel
    steering_alt = (cp_cam if self.CP.carFingerprint == CAR.PSA_PEUGEOT_508 else cp).vl['STEERING_ALT']
    ret.steeringAngleDeg = steering_alt['ANGLE']
    ret.steeringRateDeg = steering_alt['RATE'] * (1 - 2 * steering_alt['RATE_SIGN'])
    if torque_car:
      ret.genericToggle = int(cp.vl["IS_DAT_DIRA"]["ETAT_DA_DYN"]) == 1
      ret.steeringTorque = cp.vl['STEERING']['DRIVER_TORQUE'] * 30
      ret.steeringTorqueEps = cp.vl['IS_DAT_DIRA']['DRIVER_TORQUE'] * 10 * 3
      driver_torque_filtered = self.driver_torque_filter.update(ret.steeringTorque)
      ret.steeringPressed = self.update_steering_pressed(abs(driver_torque_filtered) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    else:
      ret.steeringTorqueEps = cp.vl['IS_DAT_DIRA']['DRIVER_TORQUE']
      ret.steeringTorque = cp.vl['STEERING']['DRIVER_TORQUE']
      ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > AngleControllerParams.STEER_DRIVER_ALLOWANCE, 5)

    self.eps_active = cp.vl['IS_DAT_DIRA']['EPS_STATE_LKA'] == 3 # 0: Unauthorized, 1: Authorized, 2: Available, 3: Active, 4: Defect
    # Raw state, so the controller tells a defect from activation/rearm.
    self.eps_state_lka = int(cp.vl['IS_DAT_DIRA']['EPS_STATE_LKA'])
    ret.steerFaultTemporary = self.eps_state_lka == 4
    if torque_car:
      self.is_dat_dira = copy.copy(cp.vl['IS_DAT_DIRA'])
      self.steering = copy.copy(cp.vl['STEERING'])
      self.HS2_DYN_MDD_ETAT_2F6 = copy.copy(cp_adas.vl['HS2_DYN_MDD_ETAT_2F6'])
      self.actual_gear = int(cp.vl["Dyn2_CMM"]["P152_Gearbx_stGear"])
      stock_unknown2 = cp_cam.vl_all['LANE_KEEP_ASSIST']['unknown2']
      if stock_unknown2:
        self.stock_lka_unknown2 = int(stock_unknown2[-1])

    # cruise
    cruise_speed_kph = cp_adas.vl['HS2_DAT_MDD_CMD_452']['SPEED_SETPOINT']
    ret.cruiseState.enabled = cp_adas.vl['HS2_DAT_MDD_CMD_452']['RVV_ACC_ACTIVATION_REQ'] == 1
    ret.cruiseState.speed = cruise_speed_kph * CV.KPH_TO_MS  # real CAN/controller setpoint
    # Display matches the cluster; control keeps the raw 0x452 setpoint.
    ret.cruiseState.speedCluster = ret.cruiseState.speed
    if torque_car and 0 < cruise_speed_kph < 255:
      ret.cruiseState.speedCluster += 3.0 * CV.KPH_TO_MS
    regulation = cp_adas.vl['HS2_DAT_MDD_CMD_452']['LONGITUDINAL_REGULATION_TYPE']
    if torque_car:
      ret.cruiseState.available = regulation in (1, 3)
    else:
      ret.cruiseState.available = cp_adas.vl['HS2_DYN1_MDD_ETAT_2B6']['ACC_STATUS'] > 2
      ret.cruiseState.nonAdaptive = regulation != 3
      ret.cruiseState.standstill = bool(cp_adas.vl['HS2_DYN_UCF_MDD_32D']['VEHICLE_STANDSTILL'])
    ret.accFaulted = cp_adas.vl['HS2_DYN_UCF_MDD_32D']['ACC_ETAT_DECEL_OR_ESP_STATUS'] == 3
    self.hs2_dat_mdd_cmd_452 = copy.copy(cp_adas.vl['HS2_DAT_MDD_CMD_452'])

    # gear
    if bool(cp_cam.vl['Dat_BSI']['P103_Com_bRevGear']):
      ret.gearShifter = GearShifter.reverse
    else:
      ret.gearShifter = GearShifter.drive

    # blinkers
    blinker = cp_cam.vl['HS2_DAT7_BSI_612']['CDE_CLG_ET_HDC']
    if torque_car:
      ret.leftBlinker = blinker == 2
      ret.rightBlinker = blinker == 1
    else:
      ret.leftBlinker = blinker == 1
      ret.rightBlinker = blinker == 2

    # Blind sensor ( there is not left and right )
    if torque_car:
      ret.leftBlindspot = cp_adas.vl["HS2_DYN_MDD_ETAT_2F6"]["BLIND_SENSOR"] != 0
      ret.rightBlindspot = cp_adas.vl["HS2_DYN_MDD_ETAT_2F6"]["BLIND_SENSOR"] != 0

    # Auto Braking in progress
    if torque_car:
      ret.stockAeb = cp_adas.vl["HS2_DYN1_MDD_ETAT_2B6"]["AUTO_BRAKING_STATUS"] == 1

    # lock info
    ret.doorOpen = any((cp_cam.vl['Dat_BSI']['DRIVER_DOOR'], cp_cam.vl['Dat_BSI']['PASSENGER_DOOR']))
    ret.seatbeltUnlatched = cp_cam.vl['RESTRAINTS']['DRIVER_SEATBELT'] != 2

    return ret

  @staticmethod
  def get_can_parsers(CP):
    # Observe the camera byte without adding a new CAN-validity requirement.
    cam_messages = (
      [('LANE_KEEP_ASSIST', math.nan)]
      if CP.carFingerprint in (CAR.PSA_PEUGEOT_3008, CAR.PSA_CITROEN_C4_SPACETOURER)
      else []
    )
    return {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      # math.nan: parsed but not required for canValid.
      Bus.adas: CANParser(DBC[CP.carFingerprint][Bus.pt], [("Rep_Diag_ARTIV", math.nan)], 1),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, 2),
    }
