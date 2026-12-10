from project_paths import module_include_flags, source_path
"""Execute retained real mixer/HOLD behavior with inert hardware."""
from pathlib import Path
import shutil,subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
class RetainedControlTests(unittest.TestCase):
    def test_real_mixer_and_hold_contracts(self):
        """Verify mapping, saturation, stop, HOLD values and fault latches."""
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            (folder/'stm32f4xx_hal.h').write_bytes((ROOT/'tests/motor_hal.h').read_bytes()+b'\nuint32_t HAL_GetTick(void);\n')
            exe=folder/'control.exe'
            cmd=[shutil.which('gcc'), *module_include_flags(ROOT),'-std=c11','-Wall','-Wextra','-Werror','-I',str(folder),'-I',str(ROOT/'Core/Inc')]
            cmd += [str(source_path(ROOT, n)) for n in ('chassis.c','chassis_heading.c','pid_position.c')]
            cmd += [str(ROOT/'tests/retained_control_contract.c'),'-lm','-o',str(exe)]
            r=subprocess.run(cmd,capture_output=True,text=True,timeout=45)
            self.assertEqual(r.returncode,0,r.stdout+r.stderr)
            for case in ('mixer','hold','stale','gap','error'):
                with self.subTest(case=case):
                    r=subprocess.run([str(exe),case],capture_output=True,text=True,timeout=10)
                    self.assertEqual(r.returncode,0,r.stdout+r.stderr)
