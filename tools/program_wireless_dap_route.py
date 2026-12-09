"""Program the current reset-start test firmware; the PC never writes a route request."""
from pathlib import Path
import argparse
import hashlib
from itertools import chain
import subprocess

PROJECT = Path(__file__).resolve().parents[1]
ELF = PROJECT / "Debug" / "Transfer Car.elf"
OPENOCD = Path('D:\\STM32\\STM32CubeIDE_1.19.0\\STM32CubeIDE\\plugins\\com.st.stm32cube.ide.mcu.externaltools.openocd.win32_2.4.200.202505051030\\tools\\bin\\openocd.exe')
DAP_OPTIONS = ['-s', 'D:\\STM32\\STM32CubeIDE_1.19.0\\STM32CubeIDE\\plugins\\com.st.stm32cube.ide.mcu.debug.openocd_2.3.100.202501240831\\resources\\openocd\\st_scripts', '-f', 'interface/cmsis-dap.cfg', '-c', 'adapter serial 132765404768', '-c', 'cmsis-dap backend hid', '-c', 'transport select swd', '-c', 'adapter speed 100', '-c', 'set CLOCK_FREQ 100', '-f', 'target/stm32f4x.cfg']
PLUGINS = OPENOCD.parents[3]
SYMBOL_TYPES = {
    "ChassisApp_Service": "T",
    "chassis_app_start_request": "B",
    "app_runtime_profile_marker": "B",
    "chassis_app_start_accepted_count": "B",
}

def read_symbols(tool, image):
    """Require stable application identity and startup-acceptance symbols."""
    output = subprocess.run(
        [str(tool), "--format=posix", "--defined-only", str(image)],
        check=True, capture_output=True, text=True, timeout=20,
    ).stdout
    symbols = {}
    for line in output.splitlines():
        fields = line.split()
        if not fields or fields[0] not in SYMBOL_TYPES:
            continue
        if len(fields) < 3 or fields[0] in symbols or fields[1] not in SYMBOL_TYPES[fields[0]]:
            raise RuntimeError(f"Unexpected ELF symbol: {line}")
        symbols[fields[0]] = int(fields[2], 16)
    if symbols.keys() != SYMBOL_TYPES.keys():
        raise RuntimeError("The ELF is missing the current route or one-shot start symbols.")
    return symbols

def route_script(image, service, request, accepted, request_run=True):
    """Verify, then observe the firmware's one reset-start; program-only leaves CPU halted."""
    path=image.as_posix()
    if any(c in path for c in "{}\r\n"):
        raise ValueError("The ELF path contains unsupported Tcl characters.")
    if not 0x08000000 <= service < 0x08080000 or service & 1:
        raise ValueError("Invalid flash address for the application entry.")
    if not 0x20000000 <= request < 0x20020000:
        raise ValueError("Invalid SRAM address for the route request.")
    if not 0x20000000 <= accepted <= 0x2001fffc or accepted % 4 or accepted <= request < accepted + 4:
        raise ValueError("Invalid startup acknowledgement address.")
    commands=["if {[catch {", "    init", "    reset init",
              "    flash write_image erase {"+path+"}", "    verify_image {"+path+"}",
              "    echo {Transfer Car image verified.}", "    reset halt"]
    if request_run:
        commands += [
            f"    bp 0x{service:08x} 2 hw", "    resume", "    wait_halt 7000",
            "    set pc [dict get [get_reg -force {pc}] pc]",
            f"    if {{($pc & 0xfffffffe) != 0x{service:08x}}} {{ error {{Did not stop at initialized ChassisApp_Service.}} }}",
            f"    rbp 0x{service:08x}",
            f"    if {{[lindex [read_memory 0x{request:08x} 8 1] 0] != 1}} {{ error {{Reset-start request absent; use the current autonomous test firmware.}} }}",
            f"    if {{[lindex [read_memory 0x{accepted:08x} 32 1] 0] != 0}} {{ error {{Startup acceptance counter was not cleared by initialization.}} }}",
            "    resume", "    set accepted_count 0",
            "    for {set attempt 0} {$attempt < 20 && $accepted_count == 0} {incr attempt} {",
            "        sleep 25",
            f"        set accepted_count [lindex [read_memory 0x{accepted:08x} 32 1] 0]", "    }",
            "    if {$accepted_count != 1} { error {Firmware reset-start acceptance was not confirmed; preserve the first failure.} }",
            f"    if {{[lindex [read_memory 0x{request:08x} 8 1] 0] != 0}} {{ error {{Firmware accepted startup but request was not cleared.}} }}",
            "    echo {Transfer Car route accepted by firmware.}",
        ]
    else:
        commands += ["    echo {Transfer Car programmed; CPU halted. Reset or resume starts one automatic route.}"]
    commands += ["} issue]} {", "    echo $issue", "    shutdown error", "} else {", "    shutdown", "}"]
    return "\n".join(commands)


def check_freshness():
    if not ELF.is_file():
        raise FileNotFoundError(f"Missing built ELF: {ELF}")
    firmware = (p for folder in ("Core", "Drivers") for p in (PROJECT / folder).rglob("*")
                if p.suffix.lower() in {".c", ".h", ".s"})
    elf_time = ELF.stat().st_mtime_ns
    build_inputs = (
        ".project", ".cproject", "makefile.init", "makefile.defs",
        "makefile.targets", "STM32F407VETX_FLASH.ld", "STM32F407VETX_RAM.ld",
    )
    for path in chain(firmware, (PROJECT / name for name in build_inputs)):
        if path.is_file() and path.stat().st_mtime_ns > elf_time:
            raise RuntimeError(f"Rebuild Transfer Car before programming; newer build input: {path}")

def main():
    """Program/run autonomous firmware or leave the CPU halted; never retry motion."""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--program-and-run", action="store_true")
    mode.add_argument("--program-only", action="store_true")
    args = parser.parse_args()
    try:
        check_freshness()
        nm, = PLUGINS.glob("com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1*/tools/bin/arm-none-eabi-nm.exe")
        symbols = read_symbols(nm, ELF)
        service = symbols["ChassisApp_Service"] & ~1
        request = symbols["chassis_app_start_request"]
        script = route_script(ELF, service, request, symbols["chassis_app_start_accepted_count"], request_run=not args.program_only)
        print(f"ELF: {ELF}\nSHA256: {hashlib.sha256(ELF.read_bytes()).hexdigest()}", flush=True)
        if args.dry_run:
            print(f"Dry run only. Application entry 0x{service:08x}, request 0x{request:08x}.")
            return 0
        print("Programming; " + ("CPU will remain halted; reset/resume starts one route." if args.program_only else "firmware starts one route after reset."), flush=True)
        return subprocess.run([str(OPENOCD), *DAP_OPTIONS, "-c", script], cwd=PROJECT).returncode
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as issue:
        print(f"Transfer Car launch stopped: {issue}", flush=True)
        return 1

if __name__ == "__main__":
    raise SystemExit(main())
