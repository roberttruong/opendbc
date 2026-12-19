#ifndef SAFETY_MODES_SUBARU_H
#define SAFETY_MODES_SUBARU_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/subaru_common.h"

#define SUBARU_STEERING_LIMITS_GENERATOR(steer_max, rate_up, rate_down)               \
  {                                                                                   \
    .max_torque = (steer_max),                                                        \
    .max_rt_delta = 940,                                                              \
    .max_rate_up = (rate_up),                                                         \
    .max_rate_down = (rate_down),                                                     \
    .driver_torque_multiplier = 50,                                                   \
    .driver_torque_allowance = 60,                                                    \
    .type = TorqueDriverLimited,                                                      \
    /* the EPS will temporary fault if the steering rate is too high, so we cut the   \
       the steering torque every 7 frames for 1 frame if the steering rate is high */ \
    .min_valid_request_frames = 7,                                                    \
    .max_invalid_request_frames = 1,                                                  \
    .min_valid_request_rt_interval = 144000,  /* 10% tolerance */                     \
    .has_steer_req_tolerance = true,                                                  \
  }

#define MSG_SUBARU_Brake_Status          0x13cU
#define MSG_SUBARU_CruiseControl         0x240U
#define MSG_SUBARU_Throttle              0x40U
#define MSG_SUBARU_Steering_Torque       0x119U
#define MSG_SUBARU_Wheel_Speeds          0x13aU
#define MSG_SUBARU_Brake_Pedal           0x139U

#define MSG_SUBARU_ES_LKAS               0x122U
#define MSG_SUBARU_ES_Brake              0x220U
#define MSG_SUBARU_ES_Distance           0x221U
#define MSG_SUBARU_ES_Status             0x222U
#define MSG_SUBARU_ES_DashStatus         0x321U
#define MSG_SUBARU_ES_LKAS_State         0x322U
#define MSG_SUBARU_ES_Infotainment       0x323U

#define MSG_SUBARU_ES_UDS_Request        0x787U

#define MSG_SUBARU_ES_HighBeamAssist     0x22AU
#define MSG_SUBARU_ES_STATIC_1           0x325U
#define MSG_SUBARU_ES_STATIC_2           0x121U

#define SUBARU_MAIN_BUS 0U
#define SUBARU_ALT_BUS  1U
#define SUBARU_CAM_BUS  2U

#define SUBARU_BASE_TX_MSGS(alt_bus, lkas_msg) \
  {(lkas_msg),                   SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_DashStatus,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_LKAS_State,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_Infotainment,   SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance, (alt_bus), 8, .check_relay = false}, \

#define SUBARU_STOP_AND_GO_TX_MSGS \
  {MSG_SUBARU_Throttle,          SUBARU_CAM_BUS,  8, .check_relay = true}, \
  {MSG_SUBARU_Brake_Pedal,       SUBARU_CAM_BUS,  8, .check_relay = true}, \

// openpilot's copies of car messages for the camera; each entry's relay check is what stops the
// car's own frame reaching the camera, so the copy is the only one it sees
#define SUBARU_CAMERA_ECHO_TX_MSGS \
  {MSG_SUBARU_Brake_Status,      SUBARU_CAM_BUS,  8, .check_relay = true}, \
  {MSG_SUBARU_Throttle,          SUBARU_CAM_BUS,  8, .check_relay = true}, \

#define SUBARU_COMMON_LONG_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance,       (alt_bus),       8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_ES_Brake,          (alt_bus),       8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_ES_Status,         (alt_bus),       8, .check_relay = true, .disable_static_blocking = true}, \

#define SUBARU_GEN2_LONG_ADDITIONAL_TX_MSGS() \
  {MSG_SUBARU_ES_UDS_Request,    SUBARU_CAM_BUS,  8, .check_relay = false}, \
  {MSG_SUBARU_ES_HighBeamAssist, SUBARU_MAIN_BUS, 8, .check_relay = false}, \
  {MSG_SUBARU_ES_STATIC_1,       SUBARU_MAIN_BUS, 8, .check_relay = false}, \
  {MSG_SUBARU_ES_STATIC_2,       SUBARU_MAIN_BUS, 8, .check_relay = false}, \

#define SUBARU_COMMON_RX_CHECKS(alt_bus)                                                                                                         \
  {.msg = {{MSG_SUBARU_Throttle,        SUBARU_MAIN_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Wheel_Speeds,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Brake_Status,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_CruiseControl,   (alt_bus),       8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_ES_LKAS_State,   SUBARU_CAM_BUS,  8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define SUBARU_LONG_RX_CHECKS(alt_bus) \
  SUBARU_COMMON_RX_CHECKS(alt_bus) \
  {.msg = {{MSG_SUBARU_ES_Brake,        SUBARU_CAM_BUS,  8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// Camera echo (safety_setup.subaru_camera_echo): accept any driver pedal value seen in the last 100 ms
// so copies built from parsed frames aren't rejected during fast pedal movement.
static bool subaru_seen_throttle_pedal(uint8_t pedal) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    if (safety.subaru_throttle_pedal[i] == pedal) {
      seen = true;
    }
  }
  return seen;
}

static bool subaru_seen_brake_pedal(bool pressed) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    if (safety.subaru_brake_pedal[i] == pressed) {
      seen = true;
    }
  }
  return seen;
}

static uint32_t subaru_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t subaru_get_counter(const CANPacket_t *msg) {
  return (uint8_t)(msg->data[1] & 0xFU);
}

static uint32_t subaru_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U);
  for (uint32_t i = 1U; i < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static void subaru_rx_hook(const CANPacket_t *msg) {
  const unsigned int alt_main_bus = safety_setup.subaru_gen2 ? SUBARU_ALT_BUS : SUBARU_MAIN_BUS;

  if (msg_matches(msg, MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS)) {
    int torque_driver_new = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7FFU, 11);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  if (msg_matches(msg, MSG_SUBARU_ES_LKAS_State, SUBARU_CAM_BUS)) {
    int lkas_hud = (msg->data[2] & 0x0CU) >> 2U;
    if (lkas_hud >= 1) {
      safety.mads_button_press = MADS_BUTTON_PRESSED;
    } else {
      safety.mads_button_press = MADS_BUTTON_NOT_PRESSED;
    }

    // LKAS_Alert is bits 32-36: 1 and 2 are the forward collision beeps, 5 pre-collision activated;
    // LKAS_Alert_Msg is bits 12-14, 6 being pre-collision braking
    uint8_t lkas_alert = msg->data[4] & 0x1FU;
    uint8_t lkas_alert_msg = (msg->data[1] >> 4U) & 0x7U;
    safety.subaru_collision_warning = (lkas_alert == 1U) || (lkas_alert == 2U) || (lkas_alert == 5U) || (lkas_alert_msg == 6U);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (msg_matches(msg, MSG_SUBARU_CruiseControl, alt_main_bus)) {
    bool cruise_engaged = GET_BIT(msg, 41U);
    pcm_cruise_check(cruise_engaged);
    safety.acc_main_on = GET_BIT(msg, 40U);
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_Wheel_Speeds, alt_main_bus)) {
    uint32_t fr = (GET_BYTES_LE(msg, 1, 3) >> 4) & 0x1FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 3, 3) >> 1) & 0x1FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 4, 3) >> 6) & 0x1FFFU;
    uint32_t fl = (GET_BYTES_LE(msg, 6, 2) >> 3) & 0x1FFFU;

    safety.vehicle_moving = (fr | rr | rl | fl) != 0U;

    uint32_t wheel_sum = fr + rr + rl + fl;
    UPDATE_VEHICLE_SPEED((float)wheel_sum / 4.0f * 0.057f * KPH_TO_MS);
  }

  if (msg_matches(msg, MSG_SUBARU_Brake_Status, alt_main_bus)) {
    safety.brake_pressed = GET_BIT(msg, 62U);
    safety.subaru_brake_pedal[safety.subaru_brake_pedal_idx] = safety.brake_pressed;
    safety.subaru_brake_pedal_idx = (safety.subaru_brake_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
  }

  // AEB_Status is bits 32-35: 8 is actuation, 4 and 12 its related states, 0 none;
  // bit 38 is Cruise_Brake_Active, bit 39 is Cruise_Activated.
  // Under ALT_EXP_DISABLE_STOCK_AEB the latch never opens and the camera's burst stays blocked whole.
  if (msg_matches(msg, MSG_SUBARU_ES_Brake, SUBARU_CAM_BUS) && ((safety_setup.alternative_experience & ALT_EXP_DISABLE_STOCK_AEB) == 0)) {
    bool cam_precharge = GET_BIT(msg, 38U) && !GET_BIT(msg, 39U) && !safety.cruise_engaged_prev;
    bool aeb_event = ((msg->data[4] & 0xFU) != 0U) || safety.subaru_collision_warning || cam_precharge;
    int stock_brake = (int)GET_BYTES_LE(msg, 2, 2);
    const int op_brake = get_longitudinal_allowed() ? safety.subaru_brake : 0;
    if (safety.subaru_stock_aeb) {
      safety.subaru_stock_aeb = (stock_brake > 0) && (aeb_event || (stock_brake > op_brake));
    } else {
      safety.subaru_stock_aeb = aeb_event && (stock_brake > 0) && (stock_brake >= op_brake);
    }
  }

  if (msg_matches(msg, MSG_SUBARU_Throttle, SUBARU_MAIN_BUS)) {
    safety.subaru_throttle_pedal[safety.subaru_throttle_pedal_idx] = msg->data[4];
    safety.subaru_throttle_pedal_idx = (safety.subaru_throttle_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
    safety.gas_pressed = msg->data[4] != 0U;
  }
}

static LongitudinalLimits subaru_long_limits(void) {
  // Speed-dependent gas ceiling (~+2.0 m/s^2 across speeds, capped at 4100 counts like stock EyeSight).
  const struct lookup_t SUBARU_MAX_GAS_LOOKUP = {
    {0.0f, 15.0f, 29.0f},          // m/s
    {2618.0f, 3514.0f, 4250.0f},   // counts
  };
  const float fudged_speed = vehicle_speed_ms(safety.vehicle_speed.max) + 1.0f;
  const int subaru_max_gas = safety_min_int((int)safety_interpolate(SUBARU_MAX_GAS_LOOKUP, fudged_speed), 4100);

  const LongitudinalLimits limits = {
    .min_gas = 808,        // appears to be engine braking
    .max_gas = subaru_max_gas,
    .inactive_gas = 1818,  // this is zero acceleration
    .max_brake = 600,      // approx -3.5 m/s^2

    .min_transmission_rpm = 0,
    .max_transmission_rpm = 3600,
    .inactive_transmission_rpm = 0,
  };
  return limits;
}

static bool subaru_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_STEERING_LIMITS      = SUBARU_STEERING_LIMITS_GENERATOR(2047, 50, 70);
  const TorqueSteeringLimits SUBARU_GEN2_STEERING_LIMITS = SUBARU_STEERING_LIMITS_GENERATOR(1500, 35, 50);
  const LongitudinalLimits SUBARU_LONG_LIMITS = subaru_long_limits();

  bool tx = true;
  bool violation = false;

  // steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 29U);

    const TorqueSteeringLimits limits = safety_setup.subaru_gen2 ? SUBARU_GEN2_STEERING_LIMITS : SUBARU_STEERING_LIMITS;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, limits);
  }

  // check es_brake brake_pressure and aeb_status limits
  if (msg->addr == MSG_SUBARU_ES_Brake) {
    int es_brake_pressure = (int)GET_BYTES_LE(msg, 2, 2);
    const bool aeb_claim = (msg->data[4] & 0x0FU) != 0U;
    const bool brake_invalid = longitudinal_brake_checks(es_brake_pressure, SUBARU_LONG_LIMITS) || aeb_claim;
    if (!brake_invalid) {
      safety.subaru_brake = es_brake_pressure;
    }
    violation = brake_invalid || safety.subaru_stock_aeb;
  }

  // check es_distance cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance) {
    uint32_t cruise_throttle = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    bool cruise_epb = GET_BIT(msg, 38U);

    if (safety_setup.subaru_longitudinal) {
      violation = longitudinal_gas_checks((int)cruise_throttle, SUBARU_LONG_LIMITS) || safety.subaru_stock_aeb || cruise_epb;
    } else {
      bool cruise_cancel = GET_BIT(msg, 56U);
      // If openpilot is not controlling long, only allow ES_Distance for cruise cancel requests,
      // (when Cruise_Cancel is true, and Cruise_Throttle is inactive)
      violation = (cruise_throttle != (uint32_t)SUBARU_LONG_LIMITS.inactive_gas) || !cruise_cancel ||
                  (cruise_epb && safety.vehicle_moving);
    }
  }

  // check es_status transmission_rpm limits
  if (msg->addr == MSG_SUBARU_ES_Status) {
    uint32_t transmission_rpm = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    violation = longitudinal_transmission_rpm_checks((int)transmission_rpm, SUBARU_LONG_LIMITS) || safety.subaru_stock_aeb;
  }

  // camera copies may echo ES braking and cruise throttle, never forge driver pedals
  // except the walking-speed standstill hold-release gas tap
  if (msg->addr == MSG_SUBARU_Brake_Status) {
    violation = !subaru_seen_brake_pedal(GET_BIT(msg, 62U));
  }
  if (msg->addr == MSG_SUBARU_Throttle) {
    bool hold_release_tap = (msg->data[4] == 5U) && safety.controls_allowed && !safety.brake_pressed &&
                            !safety.subaru_stock_aeb && !safety.subaru_collision_warning &&
                            (vehicle_speed_ms(safety.vehicle_speed.max) < 2.0f);
    violation = !(subaru_seen_throttle_pedal(msg->data[4]) || hold_release_tap);
  }

  if (msg->addr == MSG_SUBARU_ES_UDS_Request) {
    // tester present ('\x02\x3E\x80\x00\x00\x00\x00\x00') is allowed for gen2 longitudinal to keep eyesight disabled
    bool is_tester_present = (GET_BYTES_LE(msg, 0, 4) == 0x00803E02U) && (GET_BYTES_LE(msg, 4, 4) == 0x0U);

    // reading ES button data by identifier (b'\x03\x22\x11\x30\x00\x00\x00\x00') is also allowed (DID 0x1130)
    bool is_button_rdbi = (GET_BYTES_LE(msg, 0, 4) == 0x30112203U) && (GET_BYTES_LE(msg, 4, 4) == 0x0U);

    violation = !(is_tester_present || is_button_rdbi);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static bool subaru_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  // openpilot owns the ES longitudinal burst under gen1 longitudinal except while the camera's AEB
  // actuates; on gen2 the camera is disabled and its ES messages ride the alt bus
  const uint32_t es_addr = (uint32_t)addr;
  const bool es_long = (es_addr == MSG_SUBARU_ES_Distance) || (es_addr == MSG_SUBARU_ES_Brake) || (es_addr == MSG_SUBARU_ES_Status);
  if (((unsigned int)bus_num == SUBARU_CAM_BUS) && es_long) {
    block_msg = safety_setup.subaru_longitudinal && !safety_setup.subaru_gen2 && !safety.subaru_stock_aeb;
  }

  return block_msg;
}

static safety_config subaru_init(uint16_t param) {
  static const CanMsg SUBARU_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_LONG_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_LONG_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_LONG_ECHO_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_LONG_TX_MSGS(SUBARU_MAIN_BUS)
    SUBARU_CAMERA_ECHO_TX_MSGS
  };

  static const CanMsg SUBARU_GEN2_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_ALT_BUS)
  };

  static const CanMsg subaru_stop_and_go_tx_msgs[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
    SUBARU_STOP_AND_GO_TX_MSGS
  };

  static const CanMsg SUBARU_GEN2_LONG_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_LONG_TX_MSGS(SUBARU_ALT_BUS)
    SUBARU_GEN2_LONG_ADDITIONAL_TX_MSGS()
  };

  const uint16_t SUBARU_PARAM_GEN2 = 1;

  safety_setup.subaru_gen2 = GET_FLAG(param, SUBARU_PARAM_GEN2);

  subaru_common_init();
  const uint16_t SUBARU_PARAM_SP_CAMERA_ECHO = 2;
  safety_setup.subaru_camera_echo = GET_FLAG(safety_setup.current_safety_param_sp, SUBARU_PARAM_SP_CAMERA_ECHO);

#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PARAM_LONGITUDINAL = 2;
  safety_setup.subaru_longitudinal = GET_FLAG(param, SUBARU_PARAM_LONGITUDINAL);
#else
  safety_setup.subaru_longitudinal = false;
#endif

  safety_config ret;
  if (safety_setup.subaru_gen2) {
    static const RxCheck subaru_gen2_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS)
    };
    ret = safety_setup.subaru_longitudinal ? BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_LONG_TX_MSGS) : \
                                             BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_TX_MSGS);
  } else if (safety_setup.subaru_longitudinal) {
    static const RxCheck subaru_long_rx_checks[] = {
      SUBARU_LONG_RX_CHECKS(SUBARU_MAIN_BUS)
    };
    ret = safety_setup.subaru_camera_echo ? BUILD_SAFETY_CFG(subaru_long_rx_checks, SUBARU_LONG_ECHO_TX_MSGS) : \
                                            BUILD_SAFETY_CFG(subaru_long_rx_checks, SUBARU_LONG_TX_MSGS);
  } else {
    static const RxCheck subaru_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_MAIN_BUS)
    };
    ret = safety_setup.subaru_stop_and_go ? BUILD_SAFETY_CFG(subaru_rx_checks, subaru_stop_and_go_tx_msgs) : \
                                           BUILD_SAFETY_CFG(subaru_rx_checks, SUBARU_TX_MSGS);
  }
  return ret;
}

static const safety_hooks subaru_hooks = {
  .init = subaru_init,
  .rx = subaru_rx_hook,
  .tx = subaru_tx_hook,
  .fwd = subaru_fwd_hook,
  .get_counter = subaru_get_counter,
  .get_checksum = subaru_get_checksum,
  .compute_checksum = subaru_compute_checksum,
};

#endif  // SAFETY_MODES_SUBARU_H
