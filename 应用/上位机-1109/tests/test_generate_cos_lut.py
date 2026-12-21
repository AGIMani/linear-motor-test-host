"""离线测试：位置 COS 补偿表生成脚本。"""
import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path

MODULE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(MODULE_DIR))

import generate_cos_lut as gen  # noqa: E402


class InterpolationTests(unittest.TestCase):
    def test_interpolate_and_extrapolate(self):
        points = [(0.0, 0.0), (1.0, 10.0)]
        self.assertEqual(gen.interp_extrap(points, 0.5), 5.0)
        self.assertEqual(gen.interp_extrap(points, -1.0), -10.0)
        self.assertEqual(gen.interp_extrap(points, 2.0), 20.0)

    def test_build_average_of_directions(self):
        groups = {
            "outbound": [(-2.0, 300.0), (-1.0, 200.0), (0.0, 100.0)],
            "return": [(-2.0, 310.0), (-1.0, 210.0), (0.0, 110.0)],
        }
        values, warnings = gen.build_cos_lut(groups, start_mm=0.0, step_mm=1.0, points=3)
        self.assertEqual(values, [105.0, 205.0, 305.0])
        self.assertTrue(any("不一致" in warning for warning in warnings))

    def test_endpoint_extrapolation(self):
        groups = {"outbound": [(-2.0, 300.0), (-1.0, 200.0), (0.0, 100.0)]}
        values, warnings = gen.build_cos_lut(groups, start_mm=0.0, step_mm=1.0, points=4)
        self.assertEqual(values, [100.0, 200.0, 300.0, 400.0])
        self.assertTrue(any("外推" in warning for warning in warnings))

    def test_nonmonotonic_rejected(self):
        groups = {"outbound": [(-1.0, 100.0), (0.0, 200.0)]}
        with self.assertRaises(ValueError):
            gen.build_cos_lut(groups, start_mm=0.0, step_mm=1.0, points=2)
        values, _ = gen.build_cos_lut(
            groups, start_mm=0.0, step_mm=1.0, points=2, allow_nonmonotonic=True
        )
        self.assertEqual(values, [200.0, 100.0])


class FileTests(unittest.TestCase):
    def test_load_csv_and_write_outputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            csv_path = root / "霍尔两路原始ADC.csv"
            with csv_path.open("w", encoding="utf-8-sig", newline="") as fp:
                writer = csv.writer(fp)
                writer.writerow(["方向", "工件位置mm", "Sin原始counts", "Cos原始counts"])
                for direction, offset in (("outbound", 0.0), ("return", 10.0)):
                    for position, cos_counts in ((-2.0, 300.0), (-1.0, 200.0), (0.0, 100.0)):
                        writer.writerow([direction, position, 0, cos_counts + offset])
            groups = gen.load_hall_csv(csv_path)
            values, warnings = gen.build_cos_lut(
                groups, start_mm=0.0, step_mm=1.0, points=3
            )
            json_path, out_csv_path, svg_path = gen.write_outputs(
                root / "out",
                values,
                groups,
                start_mm=0.0,
                step_mm=1.0,
                motor_serial="TEST",
                motor_id=5,
                motor_size="中电机",
                source=csv_path.name,
                warnings=warnings,
            )
            self.assertTrue(json_path.is_file())
            self.assertTrue(out_csv_path.is_file())
            self.assertIsNotNone(svg_path)
            self.assertTrue(svg_path.is_file())
            document = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(document["values"], values)
            self.assertEqual(document["point_count"], 3)

    def test_cli_runs(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            csv_path = root / "霍尔两路原始ADC.csv"
            with csv_path.open("w", encoding="utf-8-sig", newline="") as fp:
                writer = csv.writer(fp)
                writer.writerow(["方向", "工件位置mm", "Cos原始counts"])
                for position, cos_counts in ((-2.0, 300.0), (-1.0, 200.0), (0.0, 100.0)):
                    writer.writerow(["outbound", position, cos_counts])
                    writer.writerow(["return", position, cos_counts + 10.0])
            exit_code = gen.main([
                "--input", str(csv_path),
                "--output-dir", str(root / "out"),
                "--start-mm", "0",
                "--step-mm", "1",
                "--points", "3",
                "--motor-serial", "TEST",
                "--no-svg",
            ])
            self.assertEqual(exit_code, 0)
            self.assertTrue((root / "out" / "位置COS补偿表.json").is_file())


if __name__ == "__main__":
    unittest.main()
