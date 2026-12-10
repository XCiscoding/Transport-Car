from project_paths import module_include_flags, source_path
"""Exercise real motor and route code with a natural-rollover timer model."""
import pathlib
import shutil
import subprocess
import tempfile
import unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class MotorRunnerIntegrationTest(unittest.TestCase):
    """Catch CNT resets that independent driver/ideal-speed tests miss."""
    def test_low_speed_route_finishes_with_real_motor(self):
        """Four signed/short routes must complete and settle with outputs off."""
        with tempfile.TemporaryDirectory() as directory:
            temp=pathlib.Path(directory)
            (temp/"stm32f4xx_hal.h").write_bytes((ROOT/"tests/motor_hal.h").read_bytes()+b"\nuint32_t HAL_GetTick(void);\n")
            exe=temp/"integration.exe"
            command=[shutil.which("gcc"), *module_include_flags(ROOT),"-std=c11","-Wall","-Wextra","-Werror","-I",str(temp),"-I",str(ROOT/"Core/Inc")]
            command += [str(source_path(ROOT, n)) for n in ("motor.c","chassis_route_runner.c","chassis_route.c","chassis_distance.c")]
            command += [str(ROOT/"tests/motor_runner_contract.c"),"-lm","-o",str(exe)]
            result=subprocess.run(command,capture_output=True,text=True,timeout=45)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            for case in ("y","x","negative","short"):
                with self.subTest(case=case):
                    result=subprocess.run([str(exe),case],capture_output=True,text=True,timeout=10)
                    self.assertEqual(result.returncode,0,result.stdout+result.stderr)
