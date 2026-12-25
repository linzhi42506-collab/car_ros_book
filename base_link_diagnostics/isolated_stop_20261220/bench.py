#!/usr/bin/env python3
"""Operator-run STM32 bench test. No ROS node. No command on invocation without a mode."""
import os, sys, time, struct, subprocess, pathlib, functools, operator, math
from time import monotonic as now

def xor(b):
    return functools.reduce(operator.xor,b,0)

def packet(x):
    b=struct.pack('<BBBfff',204,16,1,x,0,0)
    return b+bytes([xor(b)])

def samples(buf):
    while len(buf)>=3:
        n=buf[1]
        if buf[0]!=170 or not 5<=n<=100:
            del buf[0]
            continue
        if len(buf)<n: return
        if xor(buf[:n]):
            del buf[0]
            continue
        if n==16 and buf[2]==1:
            row=struct.unpack_from('<fff',buf,3)
            if not all(map(math.isfinite,row)): raise RuntimeError("反馈值无效")
            yield row
        del buf[:n]

def run(dev,mode):
    buf=bytearray()
    def tx(speed):
        if dev.write(packet(speed))!=16: raise RuntimeError("串口写入不完整")
    def stage(duration, speed, require_rx=True):
        start=last=due=now()
        rows=[]
        while now()-start<duration:
            t=now()
            if t>=due and speed is not None:
                if speed and t-due>.035: raise RuntimeError("调度延迟过大，终止")
                tx(speed)
                due=t+.05
            buf.extend(dev.read(min(4096,dev.in_waiting)))
            for v in samples(buf):
                last=now()
                rows.append((last-start,*v))
            if require_rx and now()-last>.13: raise RuntimeError("轮速反馈中断，终止。请立即切断驱动电源")
            time.sleep(.003)
        return rows
    def quiet(r):
        return abs(r[1])<.015 and abs(r[2])<.015 and abs(r[3])<.08
    try:
        if mode=='check':
            r=stage(1.2,None,False)
            print('只读反馈帧数',len(r),'末帧 vx,vy,w',r[-1][1:] if r else '无')
            if len(r)<30 or not all(quiet(x) for x in r[-15:]):
                raise RuntimeError('未确认静止及有效反馈，勿继续')
            return
        pre=stage(.7,0.)
        if len(pre)<20 or not all(quiet(x) for x in pre[-15:]):
            raise RuntimeError('未确认静止及有效反馈，勿继续')
        print('低速阶段 0.08 m/s，持续约 0.6 秒',flush=True)
        move=stage(.6,.08)
        if mode=='gap':
            # Silence begins immediately after final forward packet. Never send replay here.
            tx(.08)
        r=stage(.80, None if mode=='gap' else 0.)
        tx(0.)
        print('停止阶段', '静默 800 ms，随后补零' if mode=='gap' else '主动发零 800 ms')
        print('运动阶段有效反馈数',len(move),'最大前向反馈',round(max([x[1] for x in move]+[0]),3))
        for i in range(8):
            block=[x for x in r if i<=x[0]*10<i+1]
            print('%d–%d ms 平均 vx:'%(100*i,100*(i+1)),round(sum(x[1] for x in block)/len(block),3) if block else '无反馈')
        if len(r)<20 or not all(quiet(x) for x in r if x[0]>.60) or not r or r[-1][0]<.73:
            raise RuntimeError('末段没有持续静止证据，请切断驱动电源，勿继续')
        if sum(x[1]>.025 for x in move)<3:
            print('没有测到足够的车轮运动，不能判定停车。动力隔离时请以 PWM 波形为准。')
        else:
            print('末段轮速反馈接近零，仍须核对四轮和 PWM。')
    finally:
        if mode!='check':
            for _ in range(8):
                try: tx(0.)
                except Exception: break
                time.sleep(.05)

def remote(mode):
    import serial,fcntl,termios
    port=pathlib.Path('/dev/ttyAMA0').resolve(strict=True)
    driver=(pathlib.Path('/sys/class/tty')/port.name/'device/driver').resolve()
    if port.name!='ttyUSB0' or driver.name!='ftdi_sio': sys.exit('FTDI 设备不匹配，退出')
    for node in ['fy_base_node','move_base','book_base_gate','auto_global_loc','rosmaster']:
        if subprocess.run(['pgrep','-x',node]).returncode!=1:sys.exit('ROS 正在运行或无法检查，退出')
    if subprocess.run(['fuser',str(port)]).returncode!=1: sys.exit('串口被占用，退出')
    with serial.Serial(str(port),115200,timeout=0,write_timeout=.04,exclusive=True) as dev:
        fcntl.ioctl(dev.fileno(),termios.TIOCEXCL)
        try: run(dev,mode)
        finally: fcntl.ioctl(dev.fileno(),termios.TIOCNXCL)

if __name__=='__main__':
    if len(sys.argv)!=2 or sys.argv[1] not in ('check','stop','gap'):
        sys.exit('指定 check（只读）、stop（主动停车）或 gap（停止发包）。')
    mode=sys.argv[1]
    if __file__=='<stdin>':
        remote(mode)
    else:
        if mode!='check':
            print('运动实验！仅限固定台架，四轮悬空或动力隔离，独立断电措施就绪。不得落地。')
            if not sys.stdin.isatty() or input('确认后输入 '+mode+' 并回车：')!=mode: sys.exit('退出')
        args=['ssh','-o','BatchMode=yes','-o','UpdateHostKeys=no','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=5',
              '-i',os.path.expanduser('~/.ssh/id_ed25519_car'),'firefly@192.168.31.241','python3','-B','-u','-',mode]
        sys.exit(subprocess.run(args,input=pathlib.Path(__file__).read_bytes()).returncode)
