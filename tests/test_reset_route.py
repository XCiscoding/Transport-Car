from project_paths import module_include_flags, source_path
"""Run real app + mission through boot, completion, reset and failure, without hardware."""
from pathlib import Path
import shutil,subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
class ResetRouteContractTest(unittest.TestCase):
    """The acceptance contract starts from the user's reset, not a debugger RAM write."""
    def test_real_app_and_mission_reset_lifecycle(self):
        """Two resets each run the current X+ segment once; failures remain latched."""
        gcc=shutil.which("gcc");self.assertIsNotNone(gcc)
        with tempfile.TemporaryDirectory(prefix="reset-route-") as directory:
            temp=Path(directory)
            (temp/"stm32f4xx_hal.h").write_text("#pragma once\n#include <stdint.h>\ntypedef enum {HAL_OK,HAL_ERROR} HAL_StatusTypeDef;\n",encoding="utf-8")
            exe=temp/"reset-route.exe"
            command=[gcc, *module_include_flags(ROOT),"-std=c11","-Wall","-Wextra","-Werror","-I",str(temp),"-I",str(ROOT/"Core/Inc")]
            command += [str(ROOT/p) for p in ["Core/Modules/app/chassis_app.c","Core/Modules/app/mission.c","tests/reset_route_contract.c"]]
            result=subprocess.run(command+["-o",str(exe)],capture_output=True,text=True,timeout=30)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            for case in ["reset-twice","init-fail","reject","motion-fail"]:
                with self.subTest(case=case):
                    result=subprocess.run([str(exe),case],capture_output=True,text=True,timeout=10)
                    self.assertEqual(result.returncode,0,result.stdout+result.stderr)
