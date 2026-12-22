from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.fisker.carcontroller import CarController
from opendbc.car.fisker.carstate import CarState
from opendbc.car.fisker.radar_interface import RADAR_HEADER, RadarInterface
from opendbc.car.fisker.values import CANBUS, TAKEOVER_HOLD_FRAMES, TAKEOVER_STEADY_FRAMES, CarControllerParams, FiskerSafetyFlags


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  def ready_to_take_over(self, CS: structs.CarState) -> bool:
    # Give the ADAS time to finish starting (values.TAKEOVER_HOLD_FRAMES), then take over while stopped or driving steadily
    assert isinstance(self.CS, CarState)
    return self.CS.updates >= TAKEOVER_HOLD_FRAMES and (CS.standstill or (CS.canValid and self.CS.steady_frames >= TAKEOVER_STEADY_FRAMES))

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    # the planner/PID must know the car's cap, or it winds up against the controller's clip
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw,
                  alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "fisker"
    # CarState reads the Ocean's OEM blind-spot alerts from the ADAS bus (has_bsm is always true for fisker)
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.fisker)]

    ret.steerControlType = structs.CarParams.SteerControlType.angle
    # Reduced from 0.20: the higher delay made MPC over-anticipate the commanded
    # angle, causing overshoot on curve entry/exit.
    ret.steerActuatorDelay = 0.15
    # steerSaturated ("Turn Exceeds Steering Limit") fires when the measured wheel angle
    # lags the command by >2.5 deg for this long. At 0.4 s it nagged during normal steering
    # (worse on left turns, where road crown demands a bit more angle so the EPS tracking lag
    # is larger) even though the car was tracking fine. 2.0 s requires a genuinely sustained
    # saturation. Advisory only -- does not change steering behavior or any safety limit.
    ret.steerLimitTimer = 2.0
    ret.steerAtStandstill = True

    # SecOC is mandatory on Ocean. The 16-byte AES key must be in params under "SecOCKey".
    ret.secOcRequired = True
    ret.safetyConfigs[0].safetyParam |= FiskerSafetyFlags.SECOC.value

    # No alpha longitudinal: the old one sent its own 0x117/0x118/0x121 next to the car's ACC module and faulted the
    # car. sunnypilot's longitudinal control is the FiskerAutospeed toggle instead (opendbc/sunnypilot/car/interfaces.py,
    # autospeed.py), with the car's ACC left running underneath.
    ret.alphaLongitudinalAvailable = False
    # The car takes 0x121 as a push with no allowance for the slope (the car's own ACC corrects for it itself):
    # on route 0000008d's climbs a hold request (~0) slowed the car at -0.18 m/s^2. An integral term on
    # a_target - aEgo (wheel speeds) makes up the difference, as on Ford.
    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.5]

    ret.minSteerSpeed = 0.0

    # The ADAS object list (ADAS_Obj0..7) has position + class but no relative velocity, so the
    # radar tracks come from the mid-range radar's private link on bus 1 (RadarInterface). Without
    # that tap (older harnesses/logs) bus 1 is silent and openpilot stays vision-only, like Tesla.
    ret.radarUnavailable = RADAR_HEADER not in fingerprint[CANBUS.radar]
    ret.radarDelay = 0.08   # measured -> published: radar MeasTime vs the cycle's last frame, median ~80 ms on bus 1

    # Lateral-only by default: the car's own ACC controls the speed unless FiskerAutospeed is on, and the fisker
    # panda safety mode without the Autospeed flag doesn't accept 0x121 candidates, so only steering goes out.
    # Engagement is additionally gated by secOcRequired + GW-sync key verification in the carcontroller
    # (wrong/absent key => no steering).
    ret.dashcamOnly = False
    return ret
