"""Regression checks for independently configured top-drive RPM magnitudes.

Run from the repository root:
    python -m unittest discover -s Tests -p test_top_drive_inputs.py -v
"""

import math
from pathlib import Path
import sys
import tempfile
import unittest

import openpyxl


REPOSITORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPOSITORY / "drillsim-main"))

from drillsim.constants import B1, B2, B4, B5, RPM_VAL_1, RPM_VAL_2
from drillsim.initialize import initialize_driver
from drillsim.inputs import top_drive_input


class TopDriveInputTests(unittest.TestCase):
    def test_rpm_magnitudes_are_loaded_and_used_independently(self):
        for first, second in [(60, 120), (40, 40), (120, 0)]:
            with self.subTest(first=first, second=second):
                with tempfile.TemporaryDirectory() as directory:
                    workbook = openpyxl.load_workbook(
                        REPOSITORY / "EM_drill_sim_input_sheet.xlsx"
                    )
                    values = {
                        "Top Drive RPM Magnitude 1 (RPM)": first,
                        "Top Drive RPM Magnitude 2 (RPM)": second,
                    }
                    for row in workbook["Top_drive_inputs"].iter_rows():
                        if row[0].value in values:
                            row[1].value = values[row[0].value]
                    path = Path(directory) / "independent_rpm.xlsx"
                    workbook.save(path)
                    parameters, _ = initialize_driver(str(path))

                self.assertEqual(parameters[RPM_VAL_1], first)
                self.assertEqual(parameters[RPM_VAL_2], second)
                first_plateau = (parameters[B1] + parameters[B2]) / 2
                reverse_plateau = (parameters[B4] + parameters[B5]) / 2
                first_speed = top_drive_input(first_plateau, parameters)[1]
                reverse_speed = top_drive_input(reverse_plateau, parameters)[1]
                self.assertAlmostEqual(first_speed * 60 / (2 * math.pi), first)
                self.assertAlmostEqual(reverse_speed * 60 / (2 * math.pi), -second)


if __name__ == "__main__":
    unittest.main()
