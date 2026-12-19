from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from series import series


class SeriesTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.logs = [self.pair(1, 'original candidate'), self.pair(2, 'candidate original')]

    def pair(self, number, order, clean=150_000_000, gains=20_000_000):
        root = self.root / str(number)
        log = root / 'pair.log'
        lines = ['a'*64 + '  /tmp/s10-build.patch', 'ROS humble, -j8, CCACHE_DISABLE=1',
                 'Build order: ' + order]
        for side in order.split():
            (root/side).mkdir(parents=True)
            for mode, ns in [('clean', clean), ('gains', gains)]:
                if side == 'original':
                    ns = 1_000_000_000
                lines.append(f'{side} {mode} {ns//1_000_000} ms')
                (root/side/(mode+'.json')).write_text(json.dumps(
                    dict(start_ns=10*number + len(lines), elapsed_ns=ns, exit_code=0)))
        log.write_text('\n'.join(lines))
        return log

    def check(self, logs):
        out = StringIO()
        with redirect_stdout(out):
            passed = series(logs, 2)
        return passed, out.getvalue()

    def test_limits(self):
        passed, report = self.check(self.logs)
        self.assertTrue(passed)
        self.assertIn('clean reduction >= 85% in 2/2', report)
        self.assertIn('clean reduction >= 90% in 0/2', report)
        self.assertIn('gains reduction >= 98% in 2/2', report)

    def test_one_miss_fails_series(self):
        miss = self.pair(3, 'candidate original', clean=200_000_001)
        self.assertFalse(self.check([self.logs[0], miss])[0])

    def test_missing_duplicate_or_single_order(self):
        other = self.pair(3, 'original candidate')
        for logs in (self.logs[:1], [self.logs[0]]*2, [self.logs[0], other]):
            with self.assertRaises(ValueError):
                self.check(logs)

    def test_mixed_source_or_settings(self):
        log = self.logs[1]
        original = log.read_text()
        for old, new in (('a'*64, 'b'*64), ('-j8', '-j6')):
            log.write_text(original.replace(old, new))
            with self.assertRaises(ValueError):
                self.check(self.logs)

    def test_missing_metadata(self):
        (self.logs[1].parent/'candidate/clean.json').unlink()
        with self.assertRaises(FileNotFoundError):
            self.check(self.logs)


if __name__ == '__main__':
    unittest.main()
