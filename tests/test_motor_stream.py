from project_paths import module_include_flags, source_path
"""Exercise real motor.c through a narrow register/HAL fake, without a device."""
import pathlib
import shutil
import subprocess
import tempfile
import unittest
ROOT = pathlib.Path(__file__).resolve().parents[1]

class MotorStreamBehaviorTest(unittest.TestCase):
    """Protect continuous low-speed updates, zero-crossing and coherent snapshots."""
    def test_real_motor_transactions(self):
        """Same-direction low-speed commands keep CNT, EN and the PWM stream intact."""
        with tempfile.TemporaryDirectory() as directory:
            temp=pathlib.Path(directory)
            (temp/"stm32f4xx_hal.h").write_bytes((ROOT/"tests/motor_hal.h").read_bytes())
            exe=temp/"motor.exe"
            cmd=[shutil.which("gcc"), *module_include_flags(ROOT),"-std=c11","-Wall","-Wextra","-Werror",
                 "-I",str(temp),"-I",str(ROOT/"Core/Inc"),str(ROOT/"Core/Modules/motor/motor.c"),
                 str(ROOT/"tests/motor_stream_contract.c"),"-lm","-o",str(exe)]
            result=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            result=subprocess.run([str(exe)],capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
