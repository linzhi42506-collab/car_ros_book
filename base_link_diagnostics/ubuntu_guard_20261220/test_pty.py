"""Isolated ROS1 master, synthetic feedback, private test topic and newly allocated PTY only."""
import os,pty,time,struct,socket,subprocess,signal,xmlrpc.client,functools,operator
from pathlib import Path
clock=time.monotonic
with socket.socket() as sock:
    sock.bind(('127.0.0.1',0))
    port=sock.getsockname()[1]
assert port!=11311
uri='http://127.0.0.1:%d'%port
os.environ.update(ROS_MASTER_URI=uri,ROS_IP='127.0.0.1',ROS_HOSTNAME='127.0.0.1',
                  ROS_HOME=str(Path.cwd()/'sandbox'),ROS_LOG_DIR=str(Path.cwd()/'sandbox/log'))
master=subprocess.Popen(['rosmaster','--core','-p',str(port)],stdout=subprocess.DEVNULL)
def finish(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try: proc.wait(timeout=4)
        except subprocess.TimeoutExpired: proc.kill(); proc.wait()
def xor(d): return functools.reduce(operator.xor,d,0)
def frame(b):return b+bytes([xor(b)])
speed=frame(bytes([170,16,1])+struct.pack('<fff',.16,-.1,-.05))
bad=speed[:-1]+bytes([speed[-1]^1])
noise=frame(bytes([170,5,6,1]))
zero=(0.,0.,0.)
run=(.167023,-.1,-.049376)
try:
    rpc=xmlrpc.client.ServerProxy(uri)
    for _ in range(100):
        try:
            if rpc.getPid('/probe')[2]==master.pid:break
        except OSError:pass
        time.sleep(.05)
    else:raise RuntimeError("isolated master unavailable")
    import rospy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    rospy.init_node('isolated_test',disable_rosout=True,disable_signals=True)
    pub=rospy.Publisher('/guard_test/input',Twist,queue_size=1)
    def send(v):
        m=Twist()
        m.linear.x,m.linear.y,m.angular.z=v
        pub.publish(m)
    def trial(case,delay):
        fd,slave=pty.openpty()
        os.set_blocking(fd,False)
        path=os.ttyname(slave)
        assert path.startswith('/dev/pts/')
        assert os.path.samefile(os.ttyname(slave),path)
        with open(case+'.log','w') as log:
            driver=subprocess.Popen(['./guard_test','_pty_only:=true','_port:='+path,'__name:=guard_'+case,'/cmd_vel:=/guard_test/input'],stdout=log,stderr=log)
        buf=bytearray()
        def phase(seconds,rx,cmd):
            records=[]
            start=clock();last=start-.1
            while clock()-start<seconds:
                assert driver.poll() is None,case
                if rx:os.write(fd,rx)
                if cmd is not None and clock()-last>=.05:
                    send(cmd);last=clock()
                time.sleep(.01)
                try:buf.extend(os.read(fd,4096))
                except BlockingIOError:pass
                while len(buf)>=16:
                    pkt=bytes(buf[:16]);del buf[:16]
                    assert pkt[:3]==bytes([204,16,1]) and not xor(pkt)
                    records.append((clock()-start,struct.unpack_from('<fff',pkt,3)))
            return records
        try:
            for _ in range(200):
                if pub.get_num_connections()==1 and driver.poll() is None:break
                time.sleep(.01)
            else:raise RuntimeError("no connection")
            boot=phase(.22,None,run)
            assert boot and all(v==zero for t,v in boot)
            assert all(v==zero for t,v in phase(.18,speed,run))
            phase(.25,speed,zero)
            ok=phase(.35,speed,run)
            assert len(ok)>=4 and all(abs(v[0]-run[0])<1e-5 for t,v in ok[-4:])
            if case=='stall':
                os.kill(driver.pid,signal.SIGSTOP)
                try:phase(.45,speed,run)
                finally:os.kill(driver.pid,signal.SIGCONT)
            test=phase(delay,{'feedback':None,'bad':bad+noise,'cmd':speed,'stall':speed}[case],None if case=='cmd' else run)
            first=next(t for t,v in test if v==zero)
            assert first<.28 and all(v==zero for t,v in test if t>=first)
            for _ in range(50): send(run)
            after=phase(.5,speed,run)+phase(.2,speed,zero)+phase(.25,speed,run)
            assert len(after)>8 and all(v==zero for t,v in after)
            state=rospy.wait_for_message('/guard_'+case+'/guard_state',String,timeout=2).data
            assert state.startswith('LOCKED:'),state
            print(state,case,'gap',delay,'first zero ms',round(first*1000),'zero frames',sum(v==zero for _,v in test),'restart burst nonzero 0',flush=True)
        finally:
            finish(driver)
            os.close(fd);os.close(slave)
            time.sleep(.2)
    for name,duration in [('bad',.6),('cmd',.6),('stall',.6),('feedback',46.66)]:
        trial(name,duration)
finally:
    finish(master)
