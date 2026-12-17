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

Coming to a stop below AUTOSPEED_HANDOFF_SPEED: if the Hydra is braking at least as hard (it is stopping behind a
lead and holds the car itself), its own request goes back at once. Otherwise the driver is asked to brake to finish
the stop, as the Hydra has never stopped and held the car on our request, and from then on the request never goes
back up by itself, so the car doesn't move off on its own: braking, the gas pedal or switching ACC off ends it.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.fisker.values import CarControllerParams

AutospeedState = structs.CarStateSP.AutospeedState


class Autospeed:
  def __init__(self):
    self.accel: float | None = None   # what we ask for while active, None when the Hydra's own goes through
    self.handed_off = False

  def reset(self) -> None:
    self.accel = None
    self.handed_off = False

  @property
  def state(self) -> AutospeedState:
    if self.accel is None:
      return AutospeedState.off
    return AutospeedState.brakeToStop if self.handed_off else AutospeedState.active

  def update(self, allowed: bool, active: bool, target: float, stopping: bool, hydra_accel: float, v_ego: float) -> float | None:
    """The acceleration to ask the VCU for this frame, or None to leave the Hydra's own request alone.
    allowed: the Hydra's ACC is Active with a valid request, no emergency request, the driver is off the pedals.
    active: sunnypilot controls the speed (CC.longActive), target: its acceleration, stopping: it wants to stop."""
    P = CarControllerParams
    if not allowed:
      self.reset()
      return None

    if self.accel is None:
      if not active:
        return None
      self.accel = hydra_accel

    if active and stopping and v_ego < P.AUTOSPEED_HANDOFF_SPEED:
      if hydra_accel <= self.accel:
        # the Hydra is stopping too, behind a lead: it finishes the stop and holds the car
        self.reset()
        return None
      self.handed_off = True

    target = min(max(target, P.ACCEL_MIN), P.ACCEL_MAX)
    if self.handed_off:
      if hydra_accel <= self.accel:
        self.reset()
        return None
      goal = min(target, self.accel) if active else self.accel
    elif active:
      goal = target
    else:
      goal = hydra_accel
    step = P.AUTOSPEED_JERK * DT_CTRL
    self.accel = min(max(goal, self.accel - step), self.accel + step)

    if not active and not self.handed_off and abs(self.accel - hydra_accel) <= step:
      self.reset()
      return None
    return self.accel
