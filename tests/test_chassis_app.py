from project_paths import module_include_flags, source_path
import pathlib
import re
import shutil
import subprocess
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
HAL_STUB = """#pragma once
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
"""


class ChassisAppContractTest(unittest.TestCase):
    def test_start_and_stop_in_route_profile(self):
        """Execute the real application state machine against fake peripherals."""
        gcc = shutil.which("gcc")
        self.assertIsNotNone(gcc, "a runnable host GCC is required for the C contract")
        headers = ROOT / "Core" / "Inc"
        profile = (headers / "main.h").read_text(encoding="utf-8")
        for use_mission in (True,):
            with self.subTest(use_mission=use_mission), tempfile.TemporaryDirectory() as directory:
                temp = pathlib.Path(directory)
                (temp / "stm32f4xx_hal.h").write_text(HAL_STUB, encoding="utf-8")
                selected = profile
                for name, value in (
                    ("APP_PROFILE_CM_ROUTE_TEST", int(use_mission)),
                ):
                    selected = re.sub(
                        rf"(^#define[ \t]+{name}[ \t]+)[01]U$",
                        rf"\g<1>{value}U",
                        selected,
                        flags=re.MULTILINE,
                    )
                (temp / "main.h").write_text(selected, encoding="utf-8")
                executable = temp / "chassis_app_contract.exe"
                result = subprocess.run(
                    [
                        gcc, *module_include_flags(ROOT), "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), "-I", str(headers),
                        str(ROOT / "Core" / "Modules" / "app" / "chassis_app.c"),
                        str(ROOT / "tests" / "chassis_app_contract.c"),
                        "-o", str(executable),
                    ],
                    capture_output=True, text=True, check=False,
                )
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                result = subprocess.run([str(executable)], capture_output=True, text=True, check=False)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
