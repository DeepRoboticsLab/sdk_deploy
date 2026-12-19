"""Boundary and failure cases for archived milliseconds and high-resolution runs."""
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from timing import report


class TimingTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.log = Path(work.name) / 'pair.log'
        self.log.write_text("original clean 1000 ms\ncandidate clean 200 ms\n"
                            "original gains 1000 ms\ncandidate gains 100 ms\n")
        self.metrics = []
        for line in self.log.read_text().splitlines():
            side, mode, ms, _ = line.split()
            file = self.log.parent / side / (mode + '.json')
            file.parent.mkdir(exist_ok=True)
            file.write_text(json.dumps(dict(exit_code=0, elapsed_ns=int(ms)*1_000_000)))
            self.metrics.append(file)

    def check_pair(self):
        with redirect_stdout(StringIO()):
            return report(self.log)

    def test_exact_boundaries_and_archive(self):
        self.assertTrue(self.check_pair())
        for file in self.metrics:
            file.unlink()
        self.assertTrue(self.check_pair())

    def test_one_nanosecond_over(self):
        for file in self.metrics[1::2]:
            with self.subTest(scenario=file.stem):
                original = file.read_text()
                values = json.loads(original)
                values['elapsed_ns'] += 1
                file.write_text(json.dumps(values))
                self.assertFalse(self.check_pair())
                file.write_text(original)

    def test_incomplete_metrics(self):
        self.metrics[0].unlink()
        with self.assertRaises(FileNotFoundError):
            self.check_pair()

    def test_mismatched_log_or_failed_build(self):
        for status, ns in [(1, 1_000_000_000), (0, 800_000_000)]:
            self.metrics[0].write_text(json.dumps(dict(exit_code=status, elapsed_ns=ns)))
            with self.assertRaises(ValueError):
                self.check_pair()

    def test_incomplete_or_duplicate_log(self):
        original = self.log.read_text()
        for invalid in (original.split('\n', 1)[1], original + original):
            self.log.write_text(invalid)
            with self.assertRaises(ValueError):
                self.check_pair()


if __name__ == '__main__':
    unittest.main()
