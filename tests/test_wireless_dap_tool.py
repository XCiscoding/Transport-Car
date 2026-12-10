"""Replay the actual OpenOCD Tcl; reset starts firmware and the PC never writes a start."""
from pathlib import Path
import importlib.util,unittest,tkinter
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location("wireless_dap_tool",ROOT/"tools/program_wireless_dap_route.py")
tool=importlib.util.module_from_spec(spec);spec.loader.exec_module(tool)
class WirelessDapToolTest(unittest.TestCase):
    """Check motion ownership and no double-start across the real launcher script."""
    def replay(self,mode="accept",run=True):
        """Model initialization at the breakpoint and observe every script side effect."""
        t=tkinter.Tcl();t.setvar("mode",mode)
        t.eval("""
            set request_value 0;set accepted_value 0;set resumes 0;set sleeps 0
            set shutdown_result {};set messages {};set last_reset {}
            proc init {} {}
            proc reset {args} {set ::last_reset $args;set ::request_value 0;set ::accepted_value 0}
            proc flash {args} {if {$::mode eq "flash-fail"} {error {Flash failed}}}
            proc verify_image {args} {}
            proc bp {args} {};proc rbp {args} {};proc wait_halt {args} {}
            proc get_reg {args} {if {$::mode eq "wrong-pc"} {return [dict create pc 0x08002000]};return [dict create pc 0x08001000]}
            proc read_memory {address width count} {
                if {$address==0x20000000} {return $::request_value}
                if {$address==0x20000004} {return $::accepted_value}
                error {Unexpected read}
            }
            proc write_memory {args} {error {Computer must never write the reset-start request}}
            proc resume {} {
                incr ::resumes
                if {$::resumes==1} {
                    if {$::mode ne "legacy-wait"} {set ::request_value 1}
                } elseif {$::mode eq "accept"} {set ::request_value 0;set ::accepted_value 1
                } elseif {$::mode eq "reject"} {set ::request_value 0}
            }
            proc sleep {ms} {incr ::sleeps}
            proc echo {message} {lappend ::messages $message}
            proc shutdown {args} {set ::shutdown_result $args}
        """)
        script=tool.route_script(Path("D:/test/firmware.elf"),0x08001000,0x20000000,0x20000004,request_run=run)
        t.eval(script)
        return dict(resumes=int(t.getvar("resumes")),sleeps=int(t.getvar("sleeps")),shutdown=str(t.getvar("shutdown_result")),messages=str(t.getvar("messages")),reset=t.eval("join $last_reset"))
    def test_run_script_has_no_computer_start_write(self):
        """Normal download/run resumes the firmware-owned pending request exactly once."""
        script=tool.route_script(Path("D:/test/firmware.elf"),0x08001000,0x20000000,0x20000004)
        self.assertNotIn("write_memory",script)
        r=self.replay();self.assertEqual((r["resumes"],r["sleeps"],r["shutdown"]),(2,1,""))
        self.assertIn("route accepted by firmware",r["messages"])
    def test_program_only_halts_without_starting_initialization(self):
        """Program-only must not resume autonomous firmware or promise running wait mode."""
        r=self.replay(run=False)
        self.assertEqual((r["resumes"],r["sleeps"],r["reset"]),(0,0,"halt"))
        self.assertEqual(r["shutdown"],"");self.assertIn("halted",r["messages"])
        self.assertNotIn("route accepted",r["messages"])
    def test_unaccepted_or_rejected_boot_never_reports_success(self):
        """No repeated requests or resets hide missing firmware acceptance."""
        for mode in ["pending","reject"]:
            with self.subTest(mode=mode):
                r=self.replay(mode);self.assertEqual((r["resumes"],r["sleeps"]),(2,20))
                self.assertIn("error",r["shutdown"]);self.assertNotIn("route accepted",r["messages"])
    def test_legacy_waiting_firmware_is_rejected_before_run_resume(self):
        """The old no-auto-start image cannot pass the new acceptance contract."""
        r=self.replay("legacy-wait");self.assertEqual(r["resumes"],1)
        self.assertIn("error",r["shutdown"]);self.assertNotIn("route accepted",r["messages"])
    def test_flash_or_breakpoint_failure_never_reaches_route_resume(self):
        """Stop at the first wrong image or wrong initialized execution boundary."""
        for mode,maximum in [("flash-fail",0),("wrong-pc",1)]:
            with self.subTest(mode=mode):
                r=self.replay(mode);self.assertEqual(r["resumes"],maximum)
                self.assertIn("error",r["shutdown"])
    def test_ack_address_must_be_aligned_and_disjoint(self):
        """An invalid address cannot masquerade as accepted startup."""
        for address in [0x08000000,0x20000001,0x20000000,0x2001ffff]:
            with self.subTest(address=address),self.assertRaises(ValueError):
                tool.route_script(Path("D:/test/firmware.elf"),0x08001000,0x20000000,address)
    def test_only_stable_application_symbols_required(self):
        """Preserve the previous ELF identity regression without requiring a private mission table."""
        import types
        from unittest import mock
        output="ChassisApp_Service T 08001000 2\nchassis_app_start_request B 20000000 1\napp_runtime_profile_marker B 20000004 4\nchassis_app_start_accepted_count B 20000008 4\n"
        with mock.patch.object(tool.subprocess,"run",return_value=types.SimpleNamespace(stdout=output)):
            symbols=tool.read_symbols("unused-nm",Path("unused.elf"))
        self.assertEqual(symbols["ChassisApp_Service"],0x08001000)
        self.assertNotIn("route_test_plan",symbols)
