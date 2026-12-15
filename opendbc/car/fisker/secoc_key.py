"""Bounded SecOC provisioning over the camera-splice ADAS diagnostic path.

Uses card's existing CAN callbacks while Panda is still in ELM327 safety. Bus 1
is the MRR private link; neither it nor OBD multiplexing is used for recovery.
"""
import time

from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.uds import CanClient, IsoTpMessage

DIAG_BUS = 0  # vehicle side of the ADAS splice
RADAR_ADDR = 0x781
RESPONSE_ADDR = 0x789
REQUEST = b"\x22\xef\xf5"
RESPONSE = b"\x62\xef\xf5"
RECOVERY_TIMEOUT = 3.0

# Onboarding fallbacks when the MRR does not answer: the four corner radars, which
# hold the same vehicle key. ADAS (0x7A6) and FCM (0x780) refuse EFF5 on 3.1.1, so
# they are never asked. All sit on the ADAS splice (DIAG_BUS).
FALLBACK_NODES = (
  ("CMRR_FR", 0x782, 0x78A),  # corner radar front-right
  ("CMRR_FL", 0x794, 0x79C),  # corner radar front-left
  ("CMRR_RL", 0x796, 0x79E),  # corner radar rear-left
  ("CMRR_RR", 0x7A7, 0x7AF),  # corner radar rear-right
)
FALLBACK_TIMEOUT = 1.5


def _read_eff5(can_recv: CanRecvCallable, can_send: CanSendCallable,
               req_addr: int, resp_addr: int, timeout: float) -> tuple[str, bytes | None]:
  """Read DID EFF5 from one node. Returns a status and, only for a positive 16-byte
  reply, the value bytes (never log them).

  status is one of: "key" (16-byte value in data), "short" (positive reply of the
  wrong length), "negative" (7F refusal; data holds the one NRC byte), "silent"
  (no reply before the deadline), "error" (exception while talking to the node).

  Nonblocking receive and a single absolute deadline bound repeated pending
  responses and incomplete multi-frame replies. No session changes or retries.
  """
  def recv():
    return [msg for packet in can_recv(wait_for_one=False) for msg in packet]

  def send(addr, data, bus):
    can_send([CanData(addr, data, bus)])

  # Suppress payloads at both CAN and ISO-TP layers, including LOGPRINT=DEBUG.
  client = CanClient(send, recv, req_addr, resp_addr, DIAG_BUS, log_data=False)
  message = IsoTpMessage(client, timeout=0, separation_time=0.01)
  deadline = time.monotonic() + timeout
  try:
    can_recv(wait_for_one=False)  # discard stale diagnostic replies
    message.send(REQUEST)
    while time.monotonic() < deadline:
      data, _ = message.recv()
      if data is not None:
        if data.startswith(b"\x7f\x22"):
          if len(data) >= 3 and data[2] == 0x78:
            # Response pending. IsoTpMessage accepts a new first frame after a
            # complete pending reply and sends flow control before assembling the
            # consecutive frames, so keep waiting within the deadline.
            continue
          # Any other 7F is a refusal (e.g. securityAccessDenied). Keep the NRC
          # byte only; it carries no payload.
          return "negative", bytes(data[2:3])
        if data.startswith(RESPONSE):
          value = data[len(RESPONSE):]
          return ("key", value) if len(value) == 16 else ("short", None)
        # Unexpected positive reply to a different DID/service.
        return "short", None
      time.sleep(0.01)
  except Exception:
    # Exception text/locals may contain ECU payloads. Do not log them.
    return "error", None
  return "silent", None


def recover_secoc_key(can_recv: CanRecvCallable, can_send: CanSendCallable) -> bytes | None:
  """Read exactly 16 bytes from DID EFF5, MRR first, then each corner radar; GW-sync
  verification remains mandatory. One request per node, no session changes.

  Probed on a 3.1.1 car (Dec 2026): the MRR and all four corner radars return the
  same vehicle key, while ADAS and FCM refuse EFF5, so a dead MRR no longer blocks
  onboarding as long as one corner radar answers.
  """
  status, value = _read_eff5(can_recv, can_send, RADAR_ADDR, RESPONSE_ADDR, RECOVERY_TIMEOUT)
  if status == "key":
    return value
  for name, req_addr, resp_addr in FALLBACK_NODES:
    status, value = _read_eff5(can_recv, can_send, req_addr, resp_addr, FALLBACK_TIMEOUT)
    if status == "key":
      carlog.warning(f"Fisker SecOC key read from {name}; MRR did not answer")
      return value
  carlog.warning("Fisker SecOC recovery failed; controls remain unavailable")
  return None
