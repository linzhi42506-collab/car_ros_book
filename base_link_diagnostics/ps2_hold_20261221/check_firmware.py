"""Host syntax check, with case-insensitive Keil includes adapted in a temporary directory."""
import subprocess,tempfile,pathlib,re,os
from pathlib import Path
os.chdir(Path(__file__).resolve().parent/'STM32')
with tempfile.TemporaryDirectory() as t:
    aliases=Path(t)
    headers={h.name.lower():h.resolve() for h in Path('.').rglob('*.h')}
    for f in [*headers.values(),Path('APP/app.c'),Path('APP/bsp_timer.c')]:
        for h in re.findall(r'#\s*include\s*["<]([^">/\\]+)',f.read_bytes().decode('latin1')):
            if h.lower() in headers and not (aliases/h).exists():
                (aliases/h).symlink_to(headers[h.lower()])
    flags=['-I'+str(aliases),'-DSTM32F10X_HD','-DUSE_STDPERIPH_DRIVER','-D__align(x)=','-D__weak=','-D__packed=','-D__forceinline=inline','-D__INLINE=inline']
    subprocess.run(['gcc','-std=gnu99','-fsyntax-only',*flags,'APP/app.c','APP/bsp_timer.c','APP/hc-sr04.c','APP/pstwo.c'],check=True)
    shim=aliases/'mock.h'
    shim.write_text('#include "stm32f10x.h"\nextern TIM_TypeDef fake_timers[9];\n'+
        ''.join('#undef TIM%d\n#define TIM%d (&fake_timers[%d])\n'%(i,i,i) for i in range(1,9)))
    subprocess.run(['gcc','-std=gnu99','-O1','-fcommon','-ffunction-sections','-fdata-sections',
        '-Wl,--gc-sections','-include',str(shim),*flags,'-IAPP','APP/app.c','APP/bsp_timer.c',
        'APP/PID.c','../test_firmware.c','-lm','-o',str(aliases/'test')],check=True)
    subprocess.run([str(aliases/'test')],check=True)
