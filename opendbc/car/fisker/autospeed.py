"""
Autospeed: sunnypilot's longitudinal control (openpilot 1.0's Autospeed planner) on the Fisker, with the car's own
ACC (the "Hydra") left running underneath.

The Hydra's ACC brakes and accelerates through ADAS_0x121 alone. With FiskerAutospeed on the port is an openpilot
longitudinal car (CP.openpilotLongitudinalControl), and while sunnypilot controls the speed with the Hydra's ACC
Active, the carcontroller sends signed 0x121 candidates carrying the acceleration from Autospeed.update. Panda puts
one in place of the Hydra's own frame (fisker_autospeed_modify in safety/modes/fisker.h), up or down, within
CarControllerParams.ACCEL_MIN..ACCEL_MAX and 0.1 m/s² per frame, and never during an AEB, pre-fill, brake-jerk or
brake-assist request. The Hydra keeps sending its own status and AEB frames, so nothing else changes on the bus.

The request starts at the Hydra's own and moves to sunnypilot's at AUTOSPEED_JERK. When sunnypilot stops controlling
the speed with the Hydra still Active, it goes back to the Hydra's at AUTOSPEED_JERK and stops there. The pedals, an
emergency request or the ACC leaving Active hand back at once.

Stopping and holding: the Hydra holds the car at a standstill with ADAS_0x121 alone, asking for about -0.3 m/s²
(route 00000028 seg 8: 27 s behind a stopped lead, ADAS_ESP_StandstillReq never set), so Autospeed stops the car and
holds it the same way, through sunnypilot's stopping state (CP.stopAccel). After ~5 s at a standstill the Hydra goes
from Active to its standstill wait (ADAS_Sts_ACC_ICC 5, and 6 after another 25 s), where it would need the driver to move off (the car ignores
the roller press; routes 0000008b/8c). It still reports longitudinal control active to the VCU there, so Autospeed
keeps its request in place through the wait (carstate doesn't report it as cruise standstill) and moves off itself.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.fisker.values import CarControllerParams

AutospeedState = structs.CarStateSP.AutospeedState


class Autospeed:
  def __init__(self):
    self.accel: float | None = None   # what we ask for while active, None when the Hydra's own goes through

  def reset(self) -> None:
    self.accel = None

  @property
  def state(self) -> AutospeedState:
    return AutospeedState.off if self.accel is None else AutospeedState.active

  def update(self, allowed: bool, active: bool, target: float, hydra_accel: float) -> float | None:
    """The acceleration to ask the VCU for this frame, or None to leave the Hydra's own request alone.
    allowed: the Hydra's ACC is Active with a valid request, no emergency request, the driver is off the pedals.
    active: sunnypilot controls the speed (CC.longActive), target: its acceleration."""
    P = CarControllerParams
    if not allowed:
      self.reset()
      return None

    if self.accel is None:
      if not active:
        return None
      self.accel = hydra_accel

    goal = min(max(target, P.ACCEL_MIN), P.ACCEL_MAX) if active else hydra_accel
    step = P.AUTOSPEED_JERK * DT_CTRL
    self.accel = min(max(goal, self.accel - step), self.accel + step)

    if not active and abs(self.accel - hydra_accel) <= step:
      self.reset()
      return None
    return self.accel
