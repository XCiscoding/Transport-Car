from project_paths import module_include_flags, source_path
"""Execute the actual distance runner with a deterministic clock and STEP plant."""
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]

class ChassisRunnerBehaviorTest(unittest.TestCase):
    """Cover normal braking, short legs, signs, failure and retained two-leg results."""
    def test_runtime_cases(self):
        """Compile real runner/distance/route code; no serial port or hardware access."""
        with tempfile.TemporaryDirectory() as directory:
            temp = pathlib.Path(directory)
            (temp / "stm32f4xx_hal.h").write_text(
                "#pragma once\n#include <stdint.h>\ntypedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;\nuint32_t HAL_GetTick(void);\n", encoding="utf-8")
            exe = temp / "runner.exe"
            command = [shutil.which("gcc"), *module_include_flags(ROOT), "-std=c11", "-Wall", "-Wextra", "-Werror",
                       "-I", str(temp), "-I", str(ROOT / "Core/Inc")]
            command += [str(source_path(ROOT, name)) for name in
                        ("chassis_route_runner.c", "chassis_route.c", "chassis_distance.c")]
            command += [str(ROOT / "tests/chassis_runner_contract.c"), "-lm", "-o", str(exe)]
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            for case in ("normal", "short", "negative", "xnegative", "invalid", "busy", "imu", "timeout", "fault", "submit"):
                with self.subTest(case=case):
                    result = subprocess.run([str(exe), case], capture_output=True, text=True, timeout=10)
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
