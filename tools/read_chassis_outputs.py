"""Read running/stopped chassis evidence without reset, halt, writes or motion."""
from pathlib import Path
import argparse
import hashlib
import json
import struct
import subprocess
from program_wireless_dap_route import ELF, OPENOCD, DAP_OPTIONS, PLUGINS

SNAPSHOT = ('cr1','ccer','ccmr1','psc','arr','ccr1','step_mode','step_af',
            'enable_mode','enable_odr','enable_idr','step_idr')
COUNTERS = ('start_count','sample_count','update_count','step_high_samples','step_low_samples','fault_bits')
STRIDE = len(COUNTERS) + 2 * len(SNAPSHOT)
FAULTS = {1:'CEN_OFF',2:'CC1E_OFF',4:'NOT_PWM1',8:'STEP_MUX',16:'EN_MODE',32:'EN_LEVEL',64:'PWM_PERIOD'}

def flash_segments(image):
    """Extract ELF32 little-endian file-backed physical Flash load segments."""
    if image[:7] != b'\x7fELF\x01\x01\x01':
        raise ValueError('Expected ELF32 little-endian image')
    offset = struct.unpack_from('<I', image, 28)[0]
    size, count = struct.unpack_from('<HH', image, 42)
    result=[]
    for i in range(count):
        kind, pos, _, addr, length, _, _, _ = struct.unpack_from('<8I', image, offset+i*size)
        if kind != 1 or not length: continue
        if not 0x08000000 <= addr < addr+length <= 0x08080000:
            raise ValueError('Load segment outside F407VE Flash')
        data=image[pos:pos+length]
        if len(data)!=length: raise ValueError('Truncated load segment')
        result.append((addr,data))
    if not result: raise ValueError('No Flash load segments')
    return result

def symbols(image):
    """Bind observed RAM layout to the exact selected ELF."""
    nm, = PLUGINS.glob('com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1*/tools/bin/arm-none-eabi-nm.exe')
    result=subprocess.run([str(nm),'--format=posix','--defined-only',str(image)],check=True,capture_output=True,text=True,timeout=20)
    wanted={'motor_output_diag':STRIDE*4*4,'app_runtime_profile_marker':4,'chassis_route_history_count':4,'chassis_app_start_accepted_count':4,'chassis_app_start_rejected_count':4}
    found={}
    for line in result.stdout.splitlines():
        f=line.split()
        if f and f[0] in wanted:
            if len(f)!=4 or f[1]!='B' or int(f[3],16)!=wanted[f[0]]:
                raise ValueError('Unexpected RAM symbol layout: '+line)
            addr=int(f[2],16)
            if not 0x20000000 <= addr < addr+wanted[f[0]] <= 0x20020000:
                raise ValueError('Invalid RAM address')
            found[f[0]]=(addr,wanted[f[0]]//4)
    if found.keys()!=wanted.keys(): raise ValueError('Build the output-diagnostic firmware first')
    return found

def read_script(segments, locations):
    """Only target reads. Flash comparison is performed on the host, never by a target algorithm."""
    commands=['init']
    for i,(addr,data) in enumerate(segments):
        commands.append(f'echo "D_FLASH_{i}=[read_memory 0x{addr:08x} 8 {len(data)}]"')
    for name,(addr,count) in locations.items():
        commands.append(f'echo "D_{name}=[read_memory 0x{addr:08x} 32 {count}]"')
    commands.append('shutdown')
    return '; '.join(commands)

def parse_reads(output, segments, locations):
    """Reject a stale ELF, missing reads or partial RAM data before interpretation."""
    reads={}
    for line in output.splitlines():
        if line.startswith('D_'):
            key,value=line.split('=',1)
            if key in reads: raise ValueError('Duplicate target read')
            reads[key]=[int(x,0) for x in value.split()]
    for i,(_,data) in enumerate(segments):
        if bytes(reads.get(f'D_FLASH_{i}',[]))!=data:
            raise ValueError('TARGET_FLASH_DOES_NOT_MATCH_SELECTED_ELF')
    for name,(_,count) in locations.items():
        if len(reads.get('D_'+name,[]))!=count: raise ValueError('Incomplete RAM read: '+name)
    return reads

def interpret(words):
    """Keep output observations separate from physical motor/ground feedback."""
    if len(words)!=STRIDE*4: raise ValueError('Unexpected output diagnostics length')
    motors=[]
    for i in range(4):
        w=words[i*STRIDE:(i+1)*STRIDE]
        d=dict(zip(COUNTERS,w[:6]))
        d['motor']=i+1
        d['faults']=[name for bit,name in FAULTS.items() if d['fault_bits'] & bit]
        d['pin_seen_high_and_low']=bool(d['step_high_samples'] and d['step_low_samples'])
        d['first_start']=dict(zip(SNAPSHOT,w[6:18]))
        d['first_fault']=dict(zip(SNAPSHOT,w[18:30])) if d['fault_bits'] else None
        motors.append(d)
    return motors

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run',action='store_true',help='Validate the ELF and read plan without opening the probe')
    args=parser.parse_args()
    try:
        image=ELF.read_bytes()
        segments=flash_segments(image)
        locations=symbols(ELF)
        if args.dry_run:
            print(json.dumps({'device_opened':False,'elf_sha256':hashlib.sha256(image).hexdigest(),'flash_bytes':sum(len(d) for _,d in segments),'locations':locations}))
            return 0
        options=list(DAP_OPTIONS)
        options[options.index('cmsis-dap backend hid')]='cmsis-dap backend usb_bulk'
        command='gdb_port disabled; tcl_port disabled; telnet_port disabled; '+read_script(segments,locations)
        result=subprocess.run([str(OPENOCD),*options,'-c',command],capture_output=True,text=True,timeout=120)
        if result.returncode: raise RuntimeError(result.stdout+'\n'+result.stderr)
        reads=parse_reads(result.stdout+'\n'+result.stderr,segments,locations)
        print(json.dumps({'elf_sha256':hashlib.sha256(image).hexdigest(),'flash_matches_elf':True,
            'profile_marker':hex(reads['D_app_runtime_profile_marker'][0]),
            'completed_history_entries':reads['D_chassis_route_history_count'][0],
            'start_accepted_count':reads['D_chassis_app_start_accepted_count'][0],
            'start_rejected_count':reads['D_chassis_app_start_rejected_count'][0],
            'motors':interpret(reads['D_motor_output_diag']),
            'limit':'MCU-side samples; not a waveform or motor-motion verification'},indent=2))
        return 0
    except (OSError,ValueError,RuntimeError,struct.error,subprocess.SubprocessError) as error:
        print('Read-only diagnosis failed: '+str(error))
        return 1

if __name__=='__main__': raise SystemExit(main())
