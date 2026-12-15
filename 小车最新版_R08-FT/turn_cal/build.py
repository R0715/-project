"""Build only the separate calibration image. Never flashes hardware."""
from pathlib import Path
import argparse, subprocess, tempfile, shutil
here=Path(__file__).resolve().parent
src=here.parent/'src'
args=argparse.ArgumentParser()
args.add_argument('--toolchain',type=Path)
args.add_argument('--check',action='store_true',help='compile Cortex-M3 objects with clang only')
modes=['PIVOT_L','PIVOT_R','ARC_L','ARC_R','STRAIGHT']
args.add_argument('--mode',choices=modes)
opt=args.parse_args()
if not opt.check and not opt.mode:
    args.error('select a single fixed --mode')
def tool(name):
    return str(opt.toolchain.resolve()/name) if opt.toolchain else name
common=[src/(n+'.c') for n in 'main startup sys_tick debug_uart vision_uart'.split()]
files=common+[src/(n+'.c') for n in 'motor_stm32 pwm gray line_follow pa6_sonar'.split()]
files.extend([here/'cal.c',here/'app.c'])
flags=['-mcpu=cortex-m3','-mthumb','-std=c11','-Os','-ffreestanding','-ffunction-sections',
       '-fdata-sections','-Wall','-Wextra','-Wconversion','-Werror',
       '-DMOTOR_PINOUT=3','-DMOTOR_PWM_LIMIT=300','-DMOTOR_BRAKE_ON_STOP=1','-DMOTOR_SLOW_DECAY=1','-I',src]
with tempfile.TemporaryDirectory() as d:
    def run(*cmd): subprocess.run(cmd,cwd=d,check=True)
    def profile(mode):
        straight=mode=='STRAIGHT'
        sources=common if straight else files
        return [*flags,'-DPA6_AVOIDANCE='+str(int(not straight))], [*sources,here/'modes'/(mode+'.c')]
    if opt.check:
        for mode in ([opt.mode] if opt.mode else modes):
            opts,units=profile(mode)
            run('clang','--target=arm-none-eabi',*opts,'-c',*units)
            print('PASS Cortex-M3',mode,len(units),'objects (no link)')
    else:
        opts,units=profile(opt.mode)
        if not shutil.which(tool('arm-none-eabi-gcc')):
            args.error('Arm GNU Toolchain required. Set --toolchain /path/to/bin or use --check for compile only.')
        run(tool('arm-none-eabi-gcc'),*opts,'-nostdlib','-T',src/'stm32f103c8.ld',
            '-Wl,--gc-sections',*units,'-lgcc','-o','turn.elf')
        run(tool('arm-none-eabi-objcopy'),'-O','ihex','turn.elf','turn.hex')
        dest=here/'build'/f'CAL2_{opt.mode}.hex'
        dest.parent.mkdir(exist_ok=True)
        shutil.copyfile(Path(d)/'turn.hex',dest)
        print(dest)
