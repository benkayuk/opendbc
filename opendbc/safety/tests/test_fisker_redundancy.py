import unittest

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
  "opendbc.safety.tests.test_fisker_stop_assist",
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


if __name__ == "__main__":
  unittest.main()
