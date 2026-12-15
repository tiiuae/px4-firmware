"""UTC epoch conversion, calendar validation and command-line behavior."""

from pathlib import Path
import subprocess
import sys
import unittest

from production_test.epoc2time import convert


class Epoc2TimeTests(unittest.TestCase):
    def test_both_directions(self):
        for epoch, date in (
            ("0", "19700101-000000"),
            ("1", "19700101-000001"),
            ("-1", "19691231-235959"),
            ("1794214114", "20261109-084834"),
            ("2147483648", "20380119-031408"),
            ("4294967295", "21060207-062815"),
            ("951868799", "20000229-235959"),
            ("-62135596800", "00010101-000000"),
        ):
            with self.subTest(epoch=epoch):
                self.assertEqual(convert(epoch), date)
                self.assertEqual(convert(date), epoch)

    def test_invalid_input(self):
        for value in ("", "1.5", " 0", "0 ", "2026-12-15", "20261215-12345",
                      "20260229-120000", "20261215-240000", "20261215-126000",
                      "20261215-125960", "00000101-000000", "9" * 100):
            with self.subTest(value=value):
                with self.assertRaises((ValueError, OverflowError)):
                    convert(value)

    def test_cli(self):
        script = str(Path(__file__).with_name("epoc2time.py"))
        for value, expected in (("0", "19700101-000000\n"), ("19700101-000000", "0\n")):
            result = subprocess.run([sys.executable, script, value], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(result.stdout, expected)
            self.assertEqual(result.stderr, "")
        result = subprocess.run([sys.executable, script, "20260229-120000"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertEqual(result.stdout, "")
        self.assertIn("error:", result.stderr)


if __name__ == "__main__":
    unittest.main()
