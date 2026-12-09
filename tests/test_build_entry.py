"""Run the real bundled Make against failure and spaced-artifact contracts."""
from pathlib import Path
import importlib.util
import os
import shutil
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location("build_program_tool",ROOT/"tools/program_wireless_dap_route.py")
tool=importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)

class BuildEntryContractTests(unittest.TestCase):
    """Exercise the command processor, not just Makefile text."""
    def environment(self):
        """Use the same installed Make and ARM utilities as this CubeIDE."""
        make,=tool.PLUGINS.glob("com.st.stm32cube.ide.mcu.externaltools.make*/tools/bin/make.exe")
        arm,=tool.PLUGINS.glob("com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1*/tools/bin")
        env=dict(os.environ)
        # Match the project build environment before starting native Make.
        env.pop("SHELL",None)
        env["PATH"]=str(arm)+os.pathsep+str(make.parent)+os.pathsep+env["PATH"]
        return make,env

    def include(self,name):
        """Escape spaces for GNU Make's include parser."""
        return (ROOT/name).as_posix().replace(" ",chr(92)+" ")

    def test_command_failure_cannot_be_masked_by_later_echo(self):
        """A failed recipe stops before the success-looking line."""
        make,env=self.environment()
        source="include "+self.include("makefile.init")+"\ntest:\n\t$(SHELL) /c exit 7\n\t@echo MUST_NOT_RUN_AFTER_FAILURE\n"
        result=subprocess.run([str(make),"-f","-","test"],input=source,capture_output=True,text=True,encoding="utf-8",errors="replace",env=env,timeout=15)
        self.assertNotEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertIn("Error 7",result.stderr)
        self.assertNotIn("MUST_NOT_RUN_AFTER_FAILURE",result.stdout)

    def test_real_secondary_tools_accept_spaced_elf_name(self):
        """Real size and objdump must process the one complete ELF filename."""
        make,env=self.environment()
        image=ROOT/"Debug/Transfer Car.elf"
        self.assertTrue(image.is_file(),"Build Debug before testing the ELF secondary tools")
        with tempfile.TemporaryDirectory(prefix="build-entry-") as directory:
            folder=Path(directory)/"folder with spaces"
            folder.mkdir()
            shutil.copyfile(image,folder/"Transfer Car.elf")
            source=("include "+self.include("makefile.init")+"\n"
                    "BUILD_ARTIFACT := Transfer Car.elf\n"
                    "EXECUTABLES := Transfer\\ Car.elf\n"
                    "SIZE_OUTPUT := default.size.stdout\n"
                    "OBJDUMP_LIST := Transfer\\ Car.list\n"
                    "all: default.size.stdout Transfer\\ Car.list\n"
                    "default.size.stdout: $(EXECUTABLES)\n"
                    "\tarm-none-eabi-size $(EXECUTABLES)\n"
                    "Transfer\\ Car.list: $(EXECUTABLES)\n"
                    "\tarm-none-eabi-objdump -h -S $(EXECUTABLES) > \"Transfer Car.list\"\n"
                    "include "+self.include("makefile.targets")+"\n")
            result=subprocess.run([str(make),"-f","-","-j4","all"],cwd=folder,input=source,capture_output=True,text=True,encoding="utf-8",errors="replace",env=env,timeout=30)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            self.assertIn("Transfer Car.elf",result.stdout)
            self.assertGreater((folder/"Transfer Car.list").stat().st_size,1000)
