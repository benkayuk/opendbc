import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

# every Fisker safety test, run again checking after each one that the two safety copies agree
FISKER_TEST_MODULES = [
  "opendbc.safety.tests.test_fisker",
  "opendbc.safety.tests.test_fisker_adasis_meta",
  "opendbc.safety.tests.test_fisker_bsd_filter",
  "opendbc.safety.tests.test_fisker_dash_filter",
  "opendbc.safety.tests.test_fisker_lka_filter",
  "opendbc.safety.tests.test_fisker_mfs",
  "opendbc.safety.tests.test_fisker_roll_resume",
  "opendbc.safety.tests.test_fisker_secoc_candidate",
  "opendbc.safety.tests.test_fisker_autospeed",
  "opendbc.safety.tests.test_fisker_boundaries",
]


class TestFiskerRedundancy(unittest.TestCase):
  """The hooks run on both safety copies (B, then A). Fisker keeps its own state per copy, so after any
  sequence of hooks the two Fisker states must be byte-identical and no hook may have disagreed."""

  def test_copies_agree(self):
    lib = libsafety_py.libsafety
    bad = []

    class Check(unittest.TestResult):
      def stopTest(self, test):
        if lib.safety_redundancy_fault:
          bad.append(f"redundancy fault: {test.id()}")
        if not lib.fisker_states_equal():
          bad.append(f"fisker states differ: {test.id()}")
        lib.safety_redundancy_fault = False
        super().stopTest(test)

    result = Check()
    unittest.defaultTestLoader.loadTestsFromNames(FISKER_TEST_MODULES).run(result)
    self.assertTrue(result.testsRun > 100)
    self.assertEqual(result.errors + result.failures, [])
    self.assertEqual(bad, [])

  def test_each_copy_has_its_own_state(self):
    self.assertEqual(libsafety_py.libsafety.fisker_state_offset(), 1)

  def test_different_forwarded_frames_are_a_fault(self):
    # one copy swaps in Autospeed's 0x121 and the other doesn't: the same verdict, but not the same frame
    lib = libsafety_py.libsafety

    def frame(raw, tag):
      return bytes([0, 0x10, raw >> 8, raw & 0xFF, 0, 0, tag, 0])
    for differ in (False, True):
      with self.subTest(differ=differ):
        lib.set_safety_hooks(CarParams.SafetyModel.fisker, 4)
        lib.init_tests()
        lib.set_timer(1_000_000)
        lib.safety_rx_hook(libsafety_py.make_CANPacket(0x313, 2, bytes([0, 0, 0, 0, 3, 0, 0, 0])))
        lib.safety_fwd_modify_hook(libsafety_py.make_CANPacket(0x121, 2, frame(32000, 1)))
        lib.safety_tx_hook(libsafety_py.make_CANPacket(0x521, 1, frame(32000, 2)))
        lib.safety_redundancy_fault = False
        if differ:
          lib.safety_b.state.controls_allowed = False
        lib.safety_fwd_modify_hook(libsafety_py.make_CANPacket(0x121, 2, frame(32000, 1)))
        self.assertEqual(lib.safety_redundancy_fault, differ)
    lib.set_safety_hooks(CarParams.SafetyModel.fisker, 0)   # the copies agree again
    lib.init_tests()
    lib.safety_redundancy_fault = False


if __name__ == "__main__":
  unittest.main()
