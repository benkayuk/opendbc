import unittest
from unittest.mock import patch

from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.fisker.secoc_key import SECOC_NODES, probe_secoc_nodes, recover_secoc_key

# Synthetic bytes only; never a vehicle key.
KEY = bytes(range(16))


class Radar:
  def __init__(self, payload=b'\x62\xef\xf5' + KEY, pending=True, complete=True, bus=0, bad_sequence=False):
    self.payload = payload
    self.pending = pending
    self.complete = complete
    self.bus = bus
    self.bad_sequence = bad_sequence
    self.queue = []
    self.sent = []

  def recv(self, wait_for_one=False):
    assert not wait_for_one
    frames, self.queue = self.queue, []
    return [frames] if frames else []

  def send(self, messages):
    self.sent.extend(messages)
    for addr, data, bus in messages:
      if (addr, bus) != (0x781, 0):
        continue  # only the MRR answers here; corner-radar fallbacks stay silent
      if data[:4] == b'\x03\x22\xef\xf5':
        if self.pending:
          self.queue.append(CanData(0x789, b'\x03\x7f\x22\x78\x00\x00\x00\x00', self.bus))
        self.queue.append(CanData(0x789, (bytes([0x10, len(self.payload)]) + self.payload[:6]).ljust(8, b'\x00'), self.bus))
      elif data[0] == 0x30 and self.complete:
        for seq, offset in enumerate(range(6, len(self.payload), 7), 1):
          index = seq + int(self.bad_sequence)
          self.queue.append(CanData(0x789, (bytes([0x20 | index]) + self.payload[offset:offset + 7]).ljust(8, b'\x00'), self.bus))


class TestSecocRecovery(unittest.TestCase):
  def recover(self, radar):
    # Exercise the actual ISO-TP implementation, with a short deadline for failures.
    with patch('opendbc.car.fisker.secoc_key.RECOVERY_TIMEOUT', 0.05), \
         patch('opendbc.car.fisker.secoc_key.FALLBACK_TIMEOUT', 0.02):
      return recover_secoc_key(radar.recv, radar.send)

  def test_pending_multiframe_and_flow_control(self):
    radar = Radar()
    self.assertEqual(self.recover(radar), KEY)
    self.assertEqual([m.dat[0] for m in radar.sent], [0x03, 0x30])

  def test_exact_length_and_did(self):
    for payload in (b'\x62\xef\xf5' + KEY[:-1], b'\x62\xef\xf5' + KEY + b'\x00', b'\x62\xef\xf4' + KEY):
      with self.subTest(length=len(payload)):
        self.assertIsNone(self.recover(Radar(payload=payload)))

  def test_missing_consecutive_frames(self):
    self.assertIsNone(self.recover(Radar(complete=False)))

  def test_wrong_bus(self):
    self.assertIsNone(self.recover(Radar(bus=1)))

  def test_bad_sequence(self):
    self.assertIsNone(self.recover(Radar(bad_sequence=True)))

  def test_silent_bus_and_repeated_pending(self):
    for frames in ([], [CanData(0x789, b'\x03\x7f\x22\x78\x00\x00\x00\x00', 0)]):
      self.assertIsNone(recover_secoc_key_with_deadline(frames))

  def test_transport_error_is_safe(self):
    def fail(**kwargs):
      raise RuntimeError('sensitive ECU response')
    with self.assertLogs(carlog, level='DEBUG') as logs:
      self.assertIsNone(recover_secoc_key(fail, lambda msgs: None))
    self.assertNotIn('sensitive', '\n'.join(logs.output))

  def test_debug_logs_do_not_expose_payloads(self):
    with self.assertLogs(carlog, level='DEBUG') as logs:
      self.assertEqual(self.recover(Radar()), KEY)
    text = '\n'.join(logs.output)
    self.assertNotIn(KEY.hex(), text)
    self.assertNotIn('000102', text)
    self.assertNotIn('03040506070809', text)
    self.assertNotIn('0a0b0c0d0e0f', text)


def recover_secoc_key_with_deadline(frames):
  with patch('opendbc.car.fisker.secoc_key.RECOVERY_TIMEOUT', 0.02), \
       patch('opendbc.car.fisker.secoc_key.FALLBACK_TIMEOUT', 0.02):
    return recover_secoc_key(lambda **kwargs: [frames], lambda msgs: None)


OTHER = bytes(range(16, 32))  # a second synthetic key, never a vehicle key


class Bus:
  """Several EFF5 nodes on the ADAS splice. plan maps response addr -> (mode, key):
  mode 'key' answers with key, 'refuse' with 7F 22 33, 'silent' never answers."""
  def __init__(self, plan):
    self.plan = plan
    self.req_to_resp = {req: resp for _, req, resp in SECOC_NODES}
    self.queue = []
    self.payloads = {}

  def recv(self, wait_for_one=False):
    frames, self.queue = self.queue, []
    return [frames] if frames else []

  def send(self, messages):
    for addr, data, bus in messages:
      resp = self.req_to_resp.get(addr)
      if resp not in self.plan or bus != 0:
        continue
      mode, key = self.plan[resp]
      if data[:4] == b'\x03\x22\xef\xf5':
        if mode == 'refuse':
          self.queue.append(CanData(resp, b'\x03\x7f\x22\x33\x00\x00\x00\x00', 0))
        elif mode == 'key':
          payload = b'\x62\xef\xf5' + key
          self.payloads[resp] = payload
          self.queue.append(CanData(resp, (bytes([0x10, len(payload)]) + payload[:6]).ljust(8, b'\x00'), 0))
      elif data[0] == 0x30 and resp in self.payloads:
        payload = self.payloads.pop(resp)
        for seq, offset in enumerate(range(6, len(payload), 7), 1):
          self.queue.append(CanData(resp, (bytes([0x20 | seq]) + payload[offset:offset + 7]).ljust(8, b'\x00'), 0))


class TestSecocFallback(unittest.TestCase):
  def recover(self, plan):
    bus = Bus(plan)
    with patch('opendbc.car.fisker.secoc_key.RECOVERY_TIMEOUT', 0.05), \
         patch('opendbc.car.fisker.secoc_key.FALLBACK_TIMEOUT', 0.05):
      return recover_secoc_key(bus.recv, bus.send)

  def test_mrr_first(self):
    self.assertEqual(self.recover({0x789: ('key', KEY), 0x78A: ('key', OTHER)}), KEY)

  def test_dead_mrr_uses_corner_radar(self):
    self.assertEqual(self.recover({0x79E: ('key', KEY)}), KEY)  # only CMRR_RL answers

  def test_refusing_corner_radar_is_skipped(self):
    self.assertEqual(self.recover({0x78A: ('refuse', None), 0x79C: ('key', KEY)}), KEY)

  def test_adas_and_fcm_never_used(self):
    self.assertIsNone(self.recover({0x7AE: ('key', KEY), 0x788: ('key', KEY)}))


class TestSecocProbe(unittest.TestCase):
  def probe(self, plan, reference):
    bus = Bus(plan)
    with patch('opendbc.car.fisker.secoc_key.PROBE_TIMEOUT', 0.05):
      return {r['name']: r for r in probe_secoc_nodes(bus.recv, bus.send, reference)}

  def test_classifies_every_node(self):
    plan = {0x789: ('key', KEY), 0x78A: ('key', KEY), 0x79C: ('key', OTHER),
            0x7AE: ('refuse', None), 0x788: ('refuse', None)}  # CMRR_RL/RR silent
    res = self.probe(plan, KEY)
    self.assertEqual(list(res), [n for n, _, _ in SECOC_NODES])  # every node, in order
    self.assertEqual((res['MRR']['status'], res['MRR']['matches_reference']), ('key', True))
    self.assertEqual((res['CMRR_FR']['status'], res['CMRR_FR']['matches_reference']), ('key', True))
    self.assertEqual((res['CMRR_FL']['status'], res['CMRR_FL']['matches_reference']), ('key', False))
    for name in ('CMRR_RL', 'CMRR_RR'):
      self.assertEqual((res[name]['status'], res[name]['matches_reference']), ('silent', None))
    for name in ('ADAS', 'FCM'):
      self.assertEqual((res[name]['status'], res[name]['matches_reference']), ('negative', None))

  def test_no_reference_reports_unknown_not_mismatch(self):
    # Dead-MRR car has no trusted key: a returned key is "unknown", never "wrong".
    res = self.probe({0x78A: ('key', KEY)}, None)
    self.assertEqual((res['CMRR_FR']['status'], res['CMRR_FR']['matches_reference']), ('key', None))

  def test_never_returns_or_logs_key_bytes(self):
    with self.assertLogs(carlog, level='DEBUG') as logs:
      res = self.probe({0x789: ('key', KEY), 0x78A: ('key', OTHER)}, KEY)
    text = '\n'.join(logs.output) + repr(res)
    for key in (KEY, OTHER):
      self.assertNotIn(key.hex(), text)
      self.assertNotIn(repr(key), text)


if __name__ == '__main__':
  unittest.main()
