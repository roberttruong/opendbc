import numpy as np

from opendbc.car.subaru.values import CAR, CarControllerParams

# same FB20 engine and TR580 CVT; the data the tables were fitted on
LONG_TABLE_CARS = {CAR.SUBARU_IMPREZA, CAR.SUBARU_IMPREZA_2020}

# Feedforward fitted to stock EyeSight commands from 22 Impreza 2017-22 cars (2.5 h of ACC driving).
# Both tables are indexed by speed and (requested accel + road grade), and are bilinearly interpolated.
SPEED_BP = [0., 5., 10., 15., 20., 25., 30., 35.]   # m/s
ACCEL_BP = [-1.0, -0.5, 0., 0.25, 0.5, 1.0, 1.5, 2.0]  # m/s^2, requested accel + grade

THROTTLE = [
  [1520, 1660, 1810, 1960, 2130, 2310, 2500, 2700],
  [1460, 1700, 1940, 2180, 2410, 2640, 2870, 3090],
  [1400, 1740, 2070, 2400, 2690, 2960, 3220, 3450],
  [1320, 1770, 2210, 2620, 2970, 3270, 3500, 3665],
  [1230, 1810, 2380, 2870, 3230, 3500, 3660, 3780],
  [1140, 1830, 2530, 3100, 3450, 3660, 3810, 3940],
  [1060, 1860, 2680, 3300, 3570, 3780, 3930, 4050],
  [1010, 1950, 2860, 3490, 3710, 3890, 4010, 4100],
]

# Cruise_RPM is an engine speed target that the CVT follows
RPM = [
  [750, 800, 840, 850, 850, 850, 850, 850],
  [710, 840, 960, 1060, 1150, 1260, 1380, 1510],
  [690, 880, 1070, 1260, 1450, 1680, 1920, 2160],
  [690, 930, 1190, 1460, 1760, 2100, 2460, 2800],
  [750, 1020, 1310, 1690, 2110, 2550, 2990, 3430],
  [880, 1190, 1530, 1990, 2510, 3020, 3500, 3500],
  [1060, 1470, 1870, 2390, 2950, 3500, 3500, 3500],
  [1270, 1840, 2380, 2900, 3440, 3500, 3500, 3500],
]

# EyeSight brakes (with throttle at THROTTLE_ENGINE_BRAKE) once accel + grade drops below this, which gets
# lower with speed as drag does more of the slowing. Fitted as the point it brakes in half the samples.
BRAKE_START_BP = [0., 7.5, 12.5, 17.5, 22.5, 27.5, 33.]  # m/s
BRAKE_START_V = [-0.1, -0.1, -0.25, -0.3, -0.4, -0.5, -0.55]  # m/s^2
BRAKE_HYSTERESIS = 0.05  # m/s^2

# decel + grade ~= brake_gain * Brake_Pressure + brake_drag * vEgo + brake_offset
# (brake_gain, brake_drag, brake_offset, stop_hold_accel)
# SUBARU_IMPREZA_2020 empirically fitted across 8,941 steady-state braking samples (RMSE 0.17 m/s^2 vs G_Sensor;
# flat standstill ~122 counts matching EyeSight's ~117, smooth onset ~16 counts at 45-65 km/h).
# SUBARU_IMPREZA (2017-19) retains the original fleet fit until verified on-car.
BRAKE_PARAMS: dict[str, tuple[float, float, float, float]] = {
  CAR.SUBARU_IMPREZA: (0.0047, 0.0111, -0.088, -0.5),
  CAR.SUBARU_IMPREZA_2020: (0.0080, 0.0080, 0.020, -1.0),
}
BRAKE_GAIN, BRAKE_DRAG, BRAKE_OFFSET, STOP_HOLD_ACCEL = BRAKE_PARAMS[CAR.SUBARU_IMPREZA_2020]

RPM_STANDSTILL = 100  # what EyeSight sends while holding the car stopped
HILL_ACCEL_MAX = 2.0  # m/s^2 (~20% road grade clamp for G_Sensor - aEgo)
STANDSTILL_ENTER_SPEED = 0.05  # m/s
STANDSTILL_EXIT_SPEED = 0.25   # m/s
STOP_BLEND_SPEED = 0.5         # m/s, blend rolling stop decel into standstill hold


def interp2d(x: float, y: float, x_bp: list[float], y_bp: list[float], table: list[list[int]]) -> float:
  """Bilinear interpolation of table[x_index][y_index], clamped to the breakpoints."""
  column = [np.interp(y, y_bp, row) for row in table]
  return float(np.interp(x, x_bp, column))


def get_long_command(accel: float, hill: float, v_ego: float, braking_prev: bool,
                     stopping: bool = False, standstill_hold_prev: bool = False,
                     min_hold_hill: float = 0.,
                     car_fingerprint: str = CAR.SUBARU_IMPREZA_2020) -> tuple[int, int, int, bool, bool]:
  """Returns (Cruise_Throttle, Cruise_RPM, Brake_Pressure, braking, standstill_hold) for a requested accel."""
  brake_gain, brake_drag, brake_offset, stop_hold_accel = BRAKE_PARAMS.get(
    car_fingerprint, BRAKE_PARAMS[CAR.SUBARU_IMPREZA_2020]
  )
  v_ego = max(v_ego, 0.)
  hill = float(np.clip(hill, -HILL_ACCEL_MAX, HILL_ACCEL_MAX))

  # Latch once stopped for the entire stopping episode (clears immediately when stopping=False or disengage)
  standstill_hold = stopping and (v_ego <= STANDSTILL_ENTER_SPEED or standstill_hold_prev)

  if stopping:
    # At standstill, static friction must oppose gravity in BOTH uphill and downhill directions.
    # Monotonic min_hold_hill floor prevents unsigned rollback wheel-speed aEgo from decaying hold pressure.
    hold_hill = max(abs(hill), float(np.clip(min_hold_hill, 0., HILL_ACCEL_MAX))) if standstill_hold else abs(hill)
    hold_target = stop_hold_accel - hold_hill
    # While still rolling forward to a stop, uphill gravity assists deceleration without pulling into throttle.
    rolling_target = min(accel + hill, 0.)
    alpha = float(np.interp(v_ego, [STANDSTILL_ENTER_SPEED, STOP_BLEND_SPEED], [0., 1.]))
    blend_target = hold_target + alpha * (rolling_target - hold_target)
    if standstill_hold and v_ego < STANDSTILL_EXIT_SPEED:
      target = hold_target
    elif standstill_hold:
      # Slipped past exit hysteresis while still stopping: allow stronger braking (downhill),
      # but never drop below static hold across consecutive frames (uphill rollback).
      target = min(blend_target, hold_target)
    else:
      target = blend_target
    braking = True
  else:
    target = accel + hill
    brake_start = float(np.interp(v_ego, BRAKE_START_BP, BRAKE_START_V))
    braking = target < (brake_start + BRAKE_HYSTERESIS if braking_prev else brake_start)

  if braking:
    throttle = CarControllerParams.THROTTLE_ENGINE_BRAKE
    # Keep Brake_Pressure >= 1 whenever braking=True so Cruise_Throttle=808 always pairs with Cruise_Brake_Active=1
    brake = max((-target - brake_drag * v_ego - brake_offset) / brake_gain, 1.)
    # hold the CVT ratio needed to cruise at this speed, like EyeSight
    at_standstill = (standstill_hold and v_ego < STANDSTILL_EXIT_SPEED) or v_ego <= STANDSTILL_ENTER_SPEED
    rpm = RPM_STANDSTILL if at_standstill else interp2d(v_ego, 0., SPEED_BP, ACCEL_BP, RPM)
  else:
    throttle = interp2d(v_ego, target, SPEED_BP, ACCEL_BP, THROTTLE)
    rpm = interp2d(v_ego, target, SPEED_BP, ACCEL_BP, RPM)
    brake = CarControllerParams.BRAKE_MIN

  thr_ceiling = min(float(np.interp(v_ego, CarControllerParams.THROTTLE_MAX_BP, CarControllerParams.THROTTLE_MAX_V)),
                    CarControllerParams.THROTTLE_MAX)
  throttle = int(np.clip(round(throttle), CarControllerParams.THROTTLE_MIN, thr_ceiling))
  rpm = int(np.clip(round(rpm), CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX))
  brake = int(np.clip(round(brake), CarControllerParams.BRAKE_MIN, CarControllerParams.BRAKE_MAX))
  return throttle, rpm, brake, braking, standstill_hold
