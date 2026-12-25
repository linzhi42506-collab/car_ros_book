"""PTY-only simulated zero / motion / signal loss through the operator harness."""
import os,pty,tty,time,struct,functools,operator,threading,sys
from driver_bench import run
def xor(b):return functools.reduce(operator.xor,b,0)
fd,slave=pty.openpty()
os.set_blocking(fd,False)
tty.setraw(slave)
done=threading.Event()
history=[]
def simulate():
    buf=bytearray()
    v=0.
    while not done.is_set():
        try: buf.extend(os.read(fd,4096))
        except BlockingIOError: pass
        while len(buf)>=16:
            packet=bytes(buf[:16]);del buf[:16]
            assert packet[:3]==bytes([204,16,1]) and xor(packet)==0
            v=struct.unpack_from('<f',packet,3)[0]
            history.append((time.monotonic(),v))
        data=struct.pack('<BBBfff',170,16,1,v,0.,0.)
        try: os.write(fd,data+bytes([xor(data)]))
        except BlockingIOError:pass
        time.sleep(.012)
mode=sys.argv[1]
thread=threading.Thread(target=simulate,daemon=True)
thread.start()
try:
    run(mode,os.ttyname(slave))
finally:
    done.set();thread.join()
    os.close(fd);os.close(slave)
assert history and history[-1][1]==0
if mode=='check':assert not any(v for _,v in history)
else:
    i=max(i for i,x in enumerate(history) if x[1])
    gap=history[i+1][0]-history[i][0]
    print('last movement to first zero seconds',gap)
    assert (.17<gap<.25) if mode=='gap' else (gap<.11)
