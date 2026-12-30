"""Check the aggregate Build gate without running the workflow."""
from pathlib import Path
import subprocess
import unittest

import yaml


class BuildGateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        workflow = Path(__file__).resolve().parents[2] / ".github/workflows/build.yml"
        cls.jobs = yaml.safe_load(workflow.read_text())["jobs"]
        cls.gate = cls.jobs["build-gate"]

    def test_gate_needs_every_other_job(self):
        self.assertCountEqual(self.gate["needs"], self.jobs.keys() - {"build-gate"})
        self.assertEqual(self.gate["if"], "always()")

    def test_gate_rejects_unsuccessful_job_results(self):
        step, = self.gate["steps"]
        self.assertEqual(step["env"]["NEEDS_RESULTS"], "${{ join(needs.*.result, ' ') }}")
        successes = ["success"] * len(self.gate["needs"])
        cases = [(successes, 0), ([], 1)]
        for result in ("failure", "cancelled", "skipped"):
            for index in range(len(successes)):
                results = successes.copy()
                results[index] = result
                cases.append((results, 1))
        for results, expected in cases:
            with self.subTest(results=results):
                verdict = subprocess.run(
                    ["/bin/bash", "-c", step["run"]],
                    env={"NEEDS_RESULTS": " ".join(results)},
                    capture_output=True, text=True, timeout=5, check=False,
                )
                self.assertEqual(verdict.returncode, expected, verdict.stdout + verdict.stderr)
