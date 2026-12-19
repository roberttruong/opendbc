from collections import deque

import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.longitudinal import HILL_ACCEL_MAX, LONG_TABLE_CARS, get_long_command
from opendbc.car.subaru.values import DBC, GLOBAL_ES_ADDR, CanBus, CarControllerParams, SubaruFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from opendbc.sunnypilot.car.subaru.camera_copies import CameraCopiesController, GAS_TAP_MAX_FRAMES, GAS_TAP_MAX_SPEED
from opendbc.sunnypilot.car.subaru.stop_and_go import SnGCarController

# Hard braking bypasses the 0.4 s brake-lamp debounce for immediate illumination (with hysteresis)
BRAKE_LAMP_IMMEDIATE_PRESSURE = 150
BRAKE_LAMP_IMMEDIATE_OFF = 120
BRAKE_LAMP_IMMEDIATE_DECEL = -1.3  # m/s^2

# The EPS raises Steer_Warning once the wheel has turned 20 deg within a second of unbroken LKAS_Request
# with no hand on it. One frame with the request off restarts its window; rate limit catches fast turns.
MAX_STEER_RATE = 25  # deg/s
MAX_STEER_ANGLE_CHANGE = 14  # deg
STEER_ANGLE_CHANGE_WINDOW = 1.0  # s
MAX_STEER_RATE_FRAMES = 7  # tx control frames needed before torque can be cut

# Debounce brief distant-lead dropouts on the cluster icon (dash only, not control path)
LEAD_HOLD_FRAMES = int(1.0 / DT_CTRL)

LongControlState = structs.CarControl.Actuators.LongControlState


class CarController(CarControllerBase, SnGCarController, CameraCopiesController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    SnGCarController.__init__(self, CP, CP_SP)
    CameraCopiesController.__init__(self, CP, CP_SP)
    self.apply_torque_last = 0

    self.cruise_button_prev = 0
    self.steer_rate_counter = 0
    self.braking = False
    self.standstill_hold = False
    self.standstill_hold_hill = 0.
    self.cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
    self.cruise_rpm = CarControllerParams.RPM_MIN
    self.cruise_brake = CarControllerParams.BRAKE_MIN
    self.brake_last = 0
    self.throttle_last = CarControllerParams.THROTTLE_INACTIVE
    self.stock_aeb = False
    self.leaving_hold = False
    self.lead_hold = 0
    self.brake_lamp = False
    self.lamp_frames = 0
    self.lamp_accel = FirstOrderFilter(0.0, 0.15, DT_CTRL)

    self.p = CarControllerParams(CP)
    self.steer_angles = deque(maxlen=round(STEER_ANGLE_CHANGE_WINDOW / (DT_CTRL * self.p.STEER_STEP)))
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    if hud_control.leadVisible:
      self.lead_hold = LEAD_HOLD_FRAMES
    elif self.lead_hold > 0:
      self.lead_hold -= 1
    lead_visible = hud_control.leadVisible or (self.CP.openpilotLongitudinalControl and self.lead_hold > 0)

    # *** steering ***
    if (self.frame % self.p.STEER_STEP) == 0:
      apply_torque = int(round(actuators.torque * self.p.STEER_MAX))

      # limits due to driver torque
      new_torque = int(round(apply_torque))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.p)

      if not CC.latActive:
        apply_torque = 0

      if self.CP.flags & SubaruFlags.PREGLOBAL:
        can_sends.append(subarucan.create_preglobal_steering_control(self.packer, self.frame // self.p.STEER_STEP, apply_torque, CC.latActive))
      else:
        apply_steer_req = CC.latActive

        if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
          # Steering rate and rolling 1 s angle-excursion fault prevention (catches reversals too)
          self.steer_angles.append(CS.out.steeringAngleDeg)
          turning_too_far = (max(self.steer_angles) - min(self.steer_angles)) > MAX_STEER_ANGLE_CHANGE
          self.steer_rate_counter, apply_steer_req = \
            common_fault_avoidance(turning_too_far or abs(CS.out.steeringRateDeg) > MAX_STEER_RATE, apply_steer_req,
                                   self.steer_rate_counter, MAX_STEER_RATE_FRAMES)
          if not apply_steer_req:
            self.steer_angles.clear()

        can_sends.append(subarucan.create_steering_control(self.packer, apply_torque, apply_steer_req))

      self.apply_torque_last = apply_torque

    # *** longitudinal ***
    long_active = CC.longActive and not CS.out.gasPressed and not CS.out.brakePressed
    stopping = actuators.longControlState == LongControlState.stopping

    # Mirror of panda's stock AEB latch (safety/modes/subaru.h): while set, panda forwards the camera's
    # ES_Distance/ES_Brake/ES_Status and refuses ours, so we zero throttle/RPM to never drive against AEB.
    cam_brake = 0
    cam_acc_braking = False
    stock_aeb_disabled = bool(self.CP.flags & SubaruFlags.DISABLE_EYESIGHT) or \
                         bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB)
    if self.CP.openpilotLongitudinalControl and not (self.CP.flags & SubaruFlags.PREGLOBAL):
      cam_brake_active = bool(CS.es_brake_msg["Cruise_Brake_Active"])
      cam_precharge = cam_brake_active and not CS.es_brake_msg["Cruise_Activated"] and not CS.out.cruiseState.enabled
      cam_brake = CS.es_brake_msg["Brake_Pressure"]
      cam_aeb = CS.es_brake_msg["AEB_Status"] != 0 or CS.out.stockFcw or \
                CS.es_lkas_state_msg["LKAS_Alert"] == 5 or CS.es_lkas_state_msg["LKAS_Alert_Msg"] == 6 or cam_precharge
      op_brake = self.brake_last if long_active else 0
      if stock_aeb_disabled:
        self.stock_aeb = False
      elif self.stock_aeb:
        self.stock_aeb = cam_brake > 0 and (cam_aeb or cam_brake > op_brake)
      else:
        self.stock_aeb = cam_aeb and cam_brake > 0 and cam_brake >= op_brake
      # Exclude active stock_aeb (including post-AEB wind-down) so mirror_cam cannot poison safety.subaru_brake
      cam_acc_braking = cam_brake_active and not cam_aeb and not self.stock_aeb

    # Unified bounded standstill hold-release state (updated at 100 Hz, shared with CameraCopiesController):
    # keyed on longitudinal intent so downhill pull-away isn't trapped by mirror_cam, and bounded by speed/time/AEB.
    if not self.camera_echo or not long_active or not cam_acc_braking or self.stock_aeb or CS.out.stockFcw or \
       stopping or actuators.accel <= -0.1 or CS.out.vEgo >= GAS_TAP_MAX_SPEED:
      self.leaving_hold = False
      self.gas_tap_frames = 0
    elif self.gas_tap_frames >= GAS_TAP_MAX_FRAMES:
      # Timed out while EyeSight still holds: yield back to mirror_cam without resetting gas_tap_frames (no loop)
      self.leaving_hold = False
    elif CS.out.standstill and actuators.accel > 0.0:
      self.leaving_hold = True

    if not long_active:
      self.cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
      self.cruise_rpm = CarControllerParams.RPM_MIN
      self.cruise_brake = CarControllerParams.BRAKE_MIN
      self.brake_last = 0
      self.throttle_last = CarControllerParams.THROTTLE_INACTIVE
      self.braking = False
      self.leaving_hold = False
      self.standstill_hold = False
      self.standstill_hold_hill = 0.
    elif self.frame % 5 == 0:
      if self.CP.carFingerprint in LONG_TABLE_CARS:
        if not stopping:
          self.standstill_hold_hill = 0.
        self.cruise_throttle, self.cruise_rpm, self.cruise_brake, self.braking, self.standstill_hold = get_long_command(
          actuators.accel, CS.hill_accel, CS.out.vEgo, self.braking,
          stopping=stopping, standstill_hold_prev=self.standstill_hold,
          min_hold_hill=self.standstill_hold_hill,
          car_fingerprint=self.CP.carFingerprint,
        )
        if self.standstill_hold:
          self.standstill_hold_hill = max(self.standstill_hold_hill, min(abs(CS.hill_accel), HILL_ACCEL_MAX))
        else:
          self.standstill_hold_hill = 0.
      else:
        apply_throttle = int(round(np.interp(actuators.accel, CarControllerParams.THROTTLE_LOOKUP_BP, CarControllerParams.THROTTLE_LOOKUP_V)))
        apply_rpm = int(round(np.interp(actuators.accel, CarControllerParams.RPM_LOOKUP_BP, CarControllerParams.RPM_LOOKUP_V)))
        apply_brake = int(round(np.interp(actuators.accel, CarControllerParams.BRAKE_LOOKUP_BP, CarControllerParams.BRAKE_LOOKUP_V)))

        thr_ceiling = min(float(np.interp(CS.out.vEgo, CarControllerParams.THROTTLE_MAX_BP, CarControllerParams.THROTTLE_MAX_V)),
                          CarControllerParams.THROTTLE_MAX)
        self.cruise_throttle = int(np.clip(apply_throttle, CarControllerParams.THROTTLE_MIN, thr_ceiling))
        self.cruise_rpm = int(np.clip(apply_rpm, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX))
        self.cruise_brake = int(np.clip(apply_brake, CarControllerParams.BRAKE_MIN, CarControllerParams.BRAKE_MAX))

      # Mirror the camera's own ACC brake when higher so EyeSight doesn't fault on an unhonored brake,
      # except while openpilot is actively pulling away from a standstill hold (camera_copies.py taps gas).
      if self.CP.openpilotLongitudinalControl and not (self.CP.flags & (SubaruFlags.PREGLOBAL | SubaruFlags.DISABLE_EYESIGHT)):
        mirror_cam = cam_acc_braking and cam_brake > self.cruise_brake and not self.leaving_hold
        if mirror_cam:
          self.cruise_brake = min(int(cam_brake), CarControllerParams.BRAKE_MAX)
          self.braking = True

        # Never drive against the camera's brake
        if self.stock_aeb or mirror_cam:
          self.cruise_throttle = CarControllerParams.THROTTLE_MIN
          self.cruise_rpm = CarControllerParams.RPM_MIN

    # Brake-lamp state machine: immediate illumination on hard braking (with hold hysteresis), debounced on light drag
    self.lamp_accel.update(CS.out.aEgo)
    self.lamp_frames = self.lamp_frames + 1 if self.cruise_brake >= CarControllerParams.BRAKE_LAMP_ON else 0
    crawl = CS.out.vEgo < CarControllerParams.BRAKE_LAMP_DECEL_V[int(self.brake_lamp)]
    hard_brake = self.cruise_brake >= BRAKE_LAMP_IMMEDIATE_PRESSURE or \
                 (self.cruise_brake >= CarControllerParams.BRAKE_LAMP_ON and self.lamp_accel.x <= BRAKE_LAMP_IMMEDIATE_DECEL)
    hard_hold = self.cruise_brake >= BRAKE_LAMP_IMMEDIATE_OFF or \
                (self.cruise_brake > CarControllerParams.BRAKE_LAMP_OFF and self.lamp_accel.x <= BRAKE_LAMP_IMMEDIATE_DECEL)
    if self.brake_lamp:
      self.brake_lamp = hard_hold or (self.cruise_brake > CarControllerParams.BRAKE_LAMP_OFF and
                                      (crawl or self.lamp_accel.x <= CarControllerParams.BRAKE_LAMP_DECEL_OFF))
    else:
      self.brake_lamp = hard_brake or (self.lamp_frames >= round(CarControllerParams.BRAKE_LAMP_DELAY / DT_CTRL) and
                                       (crawl or self.lamp_accel.x <= CarControllerParams.BRAKE_LAMP_DECEL_ON))

    # *** alerts and pcm cancel ***
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      if self.frame % 5 == 0:
        # 1 = main, 2 = set shallow, 3 = set deep, 4 = resume shallow, 5 = resume deep
        # disengage ACC when OP is disengaged
        if pcm_cancel_cmd:
          cruise_button = 1
        # turn main on if off and past start-up state
        elif not CS.out.cruiseState.available and CS.ready:
          cruise_button = 1
        else:
          cruise_button = CS.cruise_button

        # unstick previous mocked button press
        if cruise_button == 1 and self.cruise_button_prev == 1:
          cruise_button = 0
        self.cruise_button_prev = cruise_button

        can_sends.append(subarucan.create_preglobal_es_distance(self.packer, cruise_button, CS.es_distance_msg))

    else:
      if self.frame % 10 == 0:
        can_sends.append(subarucan.create_es_dashstatus(self.packer, self.frame // 10, CS.es_dashstatus_msg,
                                                        CC.enabled, self.CP.openpilotLongitudinalControl, long_active,
                                                        lead_visible, hud_control.leadDistanceBars,
                                                        self.brake_lamp, CS.out.brakePressed, CS.out.standstill,
                                                        stock_aeb_disabled))

        can_sends.append(subarucan.create_es_lkas_state(self.packer, self.frame // 10, CS.es_lkas_state_msg,
                                                        CC.enabled, CC.latActive, CS.out.cruiseState.available,
                                                        self.CP.openpilotLongitudinalControl, long_active,
                                                        CS.out.standstill, hud_control.visualAlert,
                                                        hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                                        hud_control.leftLaneDepart, hud_control.rightLaneDepart))

        if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
          can_sends.append(subarucan.create_es_infotainment(self.packer, self.frame // 10, CS.es_infotainment_msg, hud_control.visualAlert))

      bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main

      if self.CP.openpilotLongitudinalControl:
        if self.frame % 5 == 0:
          # Stock EyeSight sets ES_Status.Brake_Lights on any brake > 0 (verified across 75 Impreza segments),
          # whereas ES_Brake.Cruise_Brake_Lights and ES_DashStatus.Brake_Lights follow the brake_lamp rule.
          can_sends.append(subarucan.create_es_status(self.packer, self.frame // 5, CS.es_status_msg, bus,
                                                      self.CP.openpilotLongitudinalControl, long_active, self.cruise_rpm,
                                                      self.cruise_brake > 0))

          can_sends.append(subarucan.create_es_brake(self.packer, self.frame // 5, CS.es_brake_msg, bus,
                                                     self.CP.openpilotLongitudinalControl, long_active,
                                                     self.cruise_brake, self.brake_lamp))
          self.brake_last = self.cruise_brake
          self.throttle_last = self.cruise_throttle

          camera_stopped = bool(CS.es_dashstatus_msg["PCB_Off"] and CS.es_dashstatus_msg["LDW_Off"] and
                                CS.es_dashstatus_msg["Cruise_Soft_Disable"])
          can_sends.append(subarucan.create_es_distance(self.packer, self.frame // 5, CS.es_distance_msg, bus, pcm_cancel_cmd,
                                                        self.CP.openpilotLongitudinalControl,
                                                        self.cruise_brake > 0 or self.stock_aeb,
                                                        self.cruise_throttle, CS.brake_lights, camera_stopped))
      else:
        if pcm_cancel_cmd:
          if not (self.CP.flags & SubaruFlags.HYBRID):
            can_sends.append(subarucan.create_es_distance(self.packer, CS.es_distance_msg["COUNTER"] + 1, CS.es_distance_msg, bus, pcm_cancel_cmd))

      if self.CP.flags & SubaruFlags.DISABLE_EYESIGHT:
        # Tester present (keeps eyesight disabled)
        if self.frame % 100 == 0:
          can_sends.append(make_tester_present_msg(GLOBAL_ES_ADDR, CanBus.camera, suppress_response=True))

        # Create all of the other eyesight messages to keep the rest of the car happy when eyesight is disabled
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_highbeamassist(self.packer))

        if self.frame % 10 == 0:
          can_sends.append(subarucan.create_es_static_1(self.packer))

        if self.frame % 2 == 0:
          can_sends.append(subarucan.create_es_static_2(self.packer))

    can_sends.extend(SnGCarController.create_stop_and_go(self, self.packer, CC, CS, self.frame))
    can_sends.extend(CameraCopiesController.create_camera_copies(self, self.packer, CC, CS, self.frame))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.p.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    self.frame += 1
    return new_actuators, can_sends
