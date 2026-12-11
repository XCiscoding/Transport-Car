"""Guard the read-only diagnostic boundary and stale-image rejection."""
import importlib.util
from pathlib import Path
import struct
import sys
import unittest
TOOLS=Path(__file__).resolve().parents[1]/'tools'
sys.path.insert(0,str(TOOLS))
spec=importlib.util.spec_from_file_location('read_outputs',TOOLS/'read_chassis_outputs.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class OutputDiagnosisTests(unittest.TestCase):
    def test_elf_load_address_not_runtime_ram(self):
        b=bytearray(88)
        b[:7]=b'\x7fELF\x01\x01\x01'
        struct.pack_into('<I',b,28,52)
        struct.pack_into('<HH',b,42,32,1)
        struct.pack_into('<8I',b,52,1,84,0x20000000,0x08001000,4,8,6,4)
        b[84:88]=b'abcd'
        self.assertEqual(module.flash_segments(b),[(0x08001000,b'abcd')])
    def test_no_reset_halt_write_or_verify_algorithm(self):
        text=module.read_script([(0x08000000,b'abc')],{'motor_output_diag':(0x20000000,120)})
        for forbidden in ('reset','halt','resume','verify_image','write_memory','flash write',' bp '):
            self.assertNotIn(forbidden,text)
    def test_readback_mismatch_and_short_data_fail_closed(self):
        segments=[(0x08000000,b'ab')]
        loc={'motor_output_diag':(0x20000000,2)}
        with self.assertRaises(ValueError): module.parse_reads('D_FLASH_0=97 99',segments,loc)
        with self.assertRaises(ValueError): module.parse_reads('D_FLASH_0=97 98\nD_motor_output_diag=1',segments,loc)
        self.assertEqual(module.parse_reads('D_FLASH_0=97 98\nD_motor_output_diag=1 2',segments,loc)['D_motor_output_diag'],[1,2])
    def test_output_count_is_not_motor_response(self):
        words=[0]*(module.STRIDE*4)
        words[2]=1800
        words[5]=2
        d=module.interpret(words)[0]
        self.assertEqual(d['faults'],['CC1E_OFF'])
        self.assertFalse(d['pin_seen_high_and_low'])
