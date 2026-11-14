import tempfile
import unittest
from pathlib import Path
from demo import generate
from model import RECORD, export_csv, fit, read_log


class IdentificationTests(unittest.TestCase):
    def test_quantized_step_and_ramp(self):
        for mode in ("step", "ramp", "multistep"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as temp:
                path = Path(temp)/"capture.bin"
                generate(path, mode)
                rows = read_log(path)
                for motor, expected_gain, expected_tau in [(0, 2400, .18), (1, -1900, .32)]:
                    model = fit(rows, motor)
                    self.assertAlmostEqual(model["gain"]/expected_gain, 1, delta=.02)
                    self.assertAlmostEqual(model["tau_s"], expected_tau, delta=.025)
                    self.assertGreater(model["r_squared"], .98)
                    rpm = fit(rows, motor, 1200)
                    self.assertAlmostEqual(rpm["gain"], model["gain"]*.05, delta=.01)
                export_csv(rows, Path(temp)/"response.csv")
                self.assertEqual(len((Path(temp)/"response.csv").read_text().splitlines()), 1401)

    def test_reject_bad_log(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"bad.bin"
            for data in (b"", b"x", RECORD.pack(10, 0, 0, 0, 0, 0, 0, 0),
                         RECORD.pack(100, 100, 0, 0, 0, 0, 0, 0)):
                path.write_bytes(data)
                with self.assertRaises(ValueError):
                    read_log(path)

    def test_missing_encoder(self):
        rows = [(i, 10, 800 if i > 1000 else 0, 800 if i > 1000 else 0,
                 0, 0, 0, 0) for i in range(10, 3000, 10)]
        with self.assertRaisesRegex(ValueError, "No encoder"):
            fit(rows, 0)


if __name__ == "__main__":
    unittest.main()

