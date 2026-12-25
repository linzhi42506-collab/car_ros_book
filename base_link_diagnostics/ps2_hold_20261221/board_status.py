"""Read-only diagnostics. No ROS launch or transmitted serial frames."""
import collections, functools, operator, os, pathlib, select, struct, subprocess, sys, termios, time

def frames(buf):
    while len(buf)>=3:
        if buf[0]!=0xaa or not 5<=buf[1]<=100:
            del buf[0]
            continue
        n=buf[1]
        if len(buf)<n: return
        if functools.reduce(operator.xor,buf[:n]):
            del buf[0]
            continue
        yield bytes(buf[2:n-1])
        del buf[:n]

def decode(frame):
    if len(frame)==9 and frame[:2]==b'\xa2\x31':
        fault,armed,key,demand,uw,ir,applied=frame[2:]
        reason={0:'无',1:'串口速度超时',2:'控制任务超时',3:'超声报警',4:'红外报警',5:'PS2 轮询超时'}
        source=('手柄键 %d'%key if key else '串口') if armed else '空闲'
        return '锁停原因 %s，控制源 %s，运动请求 %d，控制任务已接收 %d，超声报警 %d，红外报警 %d'%(
            reason.get(fault,'未知 %d'%fault),source,demand,applied,uw,ir)

def report(packets):
    if not packets: sys.exit('没有校验通过的反馈。请检查供电、串口和固件。')
    status=[]
    for frame in packets:
        line=decode(frame)
        if line and (not status or line!=status[-1]):status.append(line)
    for cmd,label in ((2,'超声阈值 mm'),(8,'最近测距 cm')):
        values=[struct.unpack('<ff',r[1:]) for r in packets if r[0]==cmd and len(r)==9]
        if values:print(label,'左 %.1f 右 %.1f'%values[-1])
    keys=collections.Counter(r[1] for r in packets if r[0]==12 and len(r)==7)
    print('速度帧',sum(r[0]==1 for r in packets),'手柄键值及帧数',dict(keys))
    if not status:sys.exit('未收到新固件的 A2 状态帧，不能判断是否锁停。')
    for line in status: print(line)

def remote():
    port=os.path.realpath('/dev/ttyAMA0')
    if port!='/dev/ttyUSB0' or subprocess.run(['fuser',port]).returncode!=1:
        sys.exit('串口被占用或映射异常。请先退出底盘驱动。')
    fd=os.open(port,os.O_RDONLY|os.O_NOCTTY|os.O_NONBLOCK)
    try:
        saved=termios.tcgetattr(fd)
        cur=termios.tcgetattr(fd)
        cur[0]=cur[1]=cur[3]=0
        cur[2]=termios.CS8|termios.CREAD|termios.CLOCAL
        cur[4]=cur[5]=termios.B115200
        cur[6][termios.VMIN]=1
        cur[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,cur)
        try:
            end=time.monotonic()+3
            packets=[];buf=bytearray()
            while time.monotonic()<end:
                if select.select([fd],[],[],.15)[0]:
                    data=os.read(fd,8192)
                    if not data:break
                    buf.extend(data)
                    packets.extend(frames(buf))
        finally:termios.tcsetattr(fd,termios.TCSANOW,saved)
    finally:os.close(fd)
    report(packets)

if __name__=='__main__':
    if __file__=='<stdin>':remote()
    else:
        args=['ssh','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','UpdateHostKeys=no',
              '-o','ConnectTimeout=5','-i',os.path.expanduser('~/.ssh/id_ed25519_car'),
              'firefly@192.168.31.241','python3','-B','-']
        sys.exit(subprocess.run(args,input=pathlib.Path(__file__).read_bytes(),timeout=15).returncode)
