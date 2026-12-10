"""Execute the actual firmware formatter/queue against a stalled/ready UART."""
from pathlib import Path
import json,shutil,subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
class TelemetryContractTest(unittest.TestCase):
 def test_nonblocking_wire_reset_and_overflow(self):
  with tempfile.TemporaryDirectory(prefix='gcs-telemetry-') as directory:
   exe=Path(directory)/'telemetry.exe'
   command=[shutil.which('gcc'),'-std=c11','-Wall','-Wextra','-Werror','-DCHASSIS_TELEMETRY_HOST_TEST','-I',str(ROOT/'Core/Modules/app'),str(ROOT/'Core/Modules/app/chassis_telemetry.c'),str(ROOT/'tests/telemetry_contract.c'),'-o',str(exe)]
   result=subprocess.run(command,capture_output=True,text=True,timeout=30)
   self.assertEqual(result.returncode,0,result.stdout+result.stderr)
   result=subprocess.run([str(exe)],capture_output=True,text=True,timeout=5)
   self.assertEqual(result.returncode,0,result.stderr)
   lines=result.stdout.splitlines();self.assertEqual(len(lines),5)
   self.assertTrue(all(line.startswith('GCS1 ') for line in lines))
   frames=[json.loads(line[5:]) for line in lines]
   self.assertEqual([f['type'] for f in frames],['boot','segment','segment','boot','segment'])
   self.assertEqual([frames[i]['segment'] for i in (1,2,4)],[1,2,1])
   self.assertEqual(frames[1]['xcal_ppm'],850000)
   self.assertEqual(frames[1]['steps'],[1733,-1733,-1733,1733])
   self.assertEqual(frames[2]['direction'],'Y-');self.assertFalse(frames[2]['completed'])
   self.assertEqual(frames[2]['stop_reason'],7)
   result=subprocess.run([str(exe),'overflow'],capture_output=True,text=True,timeout=5)
   self.assertEqual(result.returncode,0,result.stderr)
