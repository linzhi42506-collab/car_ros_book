#!/usr/bin/env python3
"""Single short straight-line ground check on a private ROS1 master. No navigation launch.
Run from the Ubuntu workstation. Without --hardware the driver can only open a PTY.
"""
import argparse
import contextlib
import datetime
import functools
import hashlib
import math
import operator
import os
from pathlib import Path
import pty
import select
import signal
import shlex
import termios
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
import xmlrpc.client

now = time.monotonic
ZERO = (0., 0., 0.)
# ROS base frame x forward, y left, z counterclockwise viewed from above.
TARGETS = {'check': ZERO, 'forward': (.08,0.,0.), 'back': (-.08,0.,0.)}
SIGNS = dict(check='0000', forward='++++', back='----')
READY = 'GROUND_READY'
MODES = tuple(TARGETS)
DRIVER_SHA = '0c2243f6ced2bb5b6bd888fd1eee9e0fdf26122927f58d88bea2b766d4d9bcbc'
GATE_SHA = '0c7d9e338a9352c92b192bd9f841c344a54a020843dee92504bf1dac2e94f183'
INPUT = '/book_navigation/cmd_vel'
OUTPUT = '/cmd_vel'

def matches(values, target):
    return len(values)==3 and all(abs(x-y)<1e-5 for x,y in zip(values,target))


def still(values):
    return all(abs(v)<lim for v,lim in zip(values,(.015,.015,.08)))


def validate_sample(values, target):
    require(all(math.isfinite(v) for v in values),'反馈无效')
    if target==ZERO:
        require(still(values),'静止检查中有运动反馈 '+str(values))
        return
    for value,cmd,cap,noise in zip(values,target,(.18,.18,.75),(.045,.045,.18)):
        if cmd:
            require(abs(value)<cap and value*math.copysign(1,cmd)>-noise,
                    '主轴反馈超限或反向 '+str(values))
        else:
            require(abs(value)<noise,'非目标轴反馈偏大 '+str(values))


def evaluate(moving, after, out, event, target):
    axis=next(i for i,v in enumerate(target) if v)
    sign=math.copysign(1,target[axis])
    for r in moving+after:
        validate_sample(r[1:],target)
    require(all(matches(r[1:],target) or r[1:]==ZERO for r in out),'门控速度异常')
    active=[i for i,r in enumerate(out) if r[1:]!=ZERO]
    require(len(active)>=5 and active==list(range(active[0],active[-1]+1)),
            '门控输出缺失、中断或重放')
    require(active[-1]+1<len(out),'门控未清零')
    dt=out[active[-1]+1][0]-event
    require(0<=dt<.18,'门控清零时序异常')
    steady=[r for r in moving if r[0]>=event-.25]
    require(len(steady)>=8 and len(after)>=35,'反馈采样不足')
    mean=tuple(sum(r[i] for r in steady)/len(steady) for i in (1,2,3))
    print('运动末 250 ms 平均值 vx vy wz',tuple(round(v,4) for v in mean))
    print('停车请求至门控首条零速 %.0f ms，末帧'%(dt*1000),after[-1][1:])
    require(sign*mean[axis]>=abs(target[axis])*.4,'主轴速度过低或方向不符，不能判定通过')
    require(all(abs(v)<limit for i,(v,limit) in enumerate(zip(mean,(.02,.02,.09))) if i!=axis),
            '非目标轴均值过大，检查轮向及轮速')
    last=max((i for i,r in enumerate(after) if not still(r[1:])),default=-1)
    require(last+1<len(after) and after[-1][0]-after[last+1][0]>=.30,'末段未持续静止')
    print('反馈持续接近零的起点约 %.0f ms，之后未见超阈值反馈'%((after[last+1][0]-event)*1000))



def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def finish(proc):
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def xor(data):
    return functools.reduce(operator.xor, data, 0)


@contextlib.contextmanager
def transport(hardware, mode):
    if hardware:
        device = '/dev/ttyAMA0'
        for name in ('rosmaster', 'roslaunch', 'move_base', 'fy_base_node', 'base_velocity_g', 'book_base_gate'):
            require(subprocess.run(['pgrep','-x',name]).returncode == 1,
                    '检测到已有 ROS 进程或检查失败 ' + name)
        require(os.path.realpath(device) == '/dev/ttyUSB0' and os.access(device,os.R_OK|os.W_OK),
                '底盘串口映射或权限异常')
        require(subprocess.run(['fuser', device]).returncode == 1, '串口已占用或检查失败')
        yield device
        return

    # The simulator returns the decoded command as feedback, not a motor dynamics model.
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    stop = threading.Event()
    packets, errors = [], []

    def emulate():
        buf = bytearray()
        velocity = ZERO
        try:
            while not stop.is_set():
                try:
                    buf.extend(os.read(master,4096))
                except BlockingIOError:
                    pass
                while len(buf) >= 16:
                    b = bytes(buf[:16])
                    del buf[:16]
                    require(b[:3] == bytes([204,16,1]) and not xor(b),'模拟串口帧损坏')
                    velocity=struct.unpack_from('<fff',b,3)
                    require(velocity==ZERO or matches(velocity,TARGETS[mode]),'模拟端收到意外速度')
                    packets.append((now(),velocity!=ZERO))
                b = struct.pack('<BBBfff',170,16,1,*velocity)
                try:
                    os.write(master,b+bytes([xor(b)]))
                except BlockingIOError:
                    pass
                stop.wait(.012)
        except Exception as exc:
            errors.append(str(exc))

    thread=threading.Thread(target=emulate,daemon=True)
    thread.start()
    try:
        yield os.ttyname(slave)
    finally:
        stop.set()
        thread.join()
        os.close(slave)
        os.close(master)
    require(not errors and packets and packets[-1][1]==0,'模拟串口未确认零速 '+str(errors))
    active=[i for i,(_,x) in enumerate(packets) if x]
    if mode=='check':
        require(not active,'静止阶段出现非零输出')
    else:
        require(active and active==list(range(active[0],active[-1]+1)),'未运动或出现重放')
        i=active[-1]
        dt=packets[i+1][0]-packets[i][0]
        print('模拟串口末条运动帧至首条零速帧 %.0f ms，之后未见非零帧'%(dt*1000))


def trial(mode, hardware):
    root=Path.home()
    driver=root/'fyrobot_ws/devel/lib/fyrobot/fy_base_node'
    gate=root/'car_ros_book/arm_view_ws/devel/lib/book_arm_viewer/base_velocity_gate23'
    for binary,digest in ((driver,DRIVER_SHA),(gate,GATE_SHA)):
        require(hashlib.sha256(binary.read_bytes()).hexdigest()==digest,'版本不匹配 '+str(binary))
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0))
        port=sock.getsockname()[1]
    require(port!=11311,'禁止使用默认 master')
    with tempfile.TemporaryDirectory(prefix='speed_chain_') as tmp, transport(hardware,mode) as dev:
        uri='http://127.0.0.1:%d'%port
        os.environ.update(ROS_MASTER_URI=uri,ROS_IP='127.0.0.1',ROS_HOSTNAME='127.0.0.1',
                          ROS_HOME=tmp,ROS_LOG_DIR=tmp+'/log',ROS_NAMESPACE='/')
        master=base=relay=pub=None
        try:
            master=subprocess.Popen(['rosmaster','--core','-p',str(port)],stdout=subprocess.DEVNULL)
            rpc=xmlrpc.client.ServerProxy(uri)
            for _ in range(100):
                try:
                    if master.poll() is None and rpc.getPid('/bench_probe')[2]==master.pid:
                        break
                except OSError:
                    pass
                time.sleep(.05)
            else:
                raise RuntimeError('独立 ROS master 未就绪')
            import rospy
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            from std_msgs.msg import String,Bool
            rospy.init_node('chain_operator',disable_signals=True,disable_rosout=True)
            speeds,outputs,states,holds=[],[],[],[]

            def state(msg):
                states.append((now(),msg.data))
                print('驱动',msg.data,flush=True)

            def row(msg):
                return (now(),msg.linear.x,msg.linear.y,msg.angular.z)

            subs=[
                rospy.Subscriber('/raw_odom',Odometry,lambda m:speeds.append(row(m.twist.twist)),queue_size=30),
                rospy.Subscriber(OUTPUT,Twist,lambda m:outputs.append(row(m)),queue_size=10),
                rospy.Subscriber('/fy_base_node/guard_state',String,state,queue_size=4),
                rospy.Subscriber('/book_base/held',Bool,lambda m:holds.append((now(),m.data)),queue_size=4)]
            pub=rospy.Publisher(INPUT,Twist,queue_size=1)
            def start_gate():
                return subprocess.Popen([str(gate),'__name:=book_base_gate','_command_timeout_s:=0.15'],stdout=subprocess.DEVNULL)
            relay=start_gate()
            base=subprocess.Popen([str(driver),'__name:=fy_base_node','/tf:=/fyrobot/raw_tf',
                                   '_port:='+dev,'_pty_only:='+('false' if hardware else 'true')],
                                  stdout=subprocess.DEVNULL)
            for _ in range(100):
                require(base.poll() is None and relay.poll() is None,'驱动或门控未启动')
                if (len(speeds)>=10 and len(outputs)>=4 and holds and states and
                    states[-1][1]=='ARMED' and pub.get_num_connections()==1):
                    break
                time.sleep(.05)
            else:
                raise RuntimeError('门控或驱动未就绪；检查主机串口与反馈')
            pubs,subscribers,_=rpc.getSystemState('/chain_operator')[2]
            require(dict(pubs).get(INPUT)==['/chain_operator'] and dict(pubs).get(OUTPUT)==['/book_base_gate']
                    and dict(subscribers).get(INPUT)==['/book_base_gate']
                    and set(dict(subscribers).get(OUTPUT,[]))=={'/fy_base_node','/chain_operator'},
                    '实际话题连接与预期不符')
            require(not holds[-1][1],'门控启动时已锁定，退出')
            target=TARGETS[mode]
            seen=len(speeds)
            sent=len(outputs)

            deadline=None
            def phase(seconds,cmd,allowed):
                nonlocal seen,sent
                idx=len(speeds)
                start=due=now()
                msg=Twist()
                msg.linear.x,msg.linear.y,msg.angular.z=cmd
                while now()-start<seconds:
                    t=now()
                    if cmd!=ZERO:
                        require(t<deadline,'启动授权超时，停止')
                        require(not select.select([sys.stdin],[],[],0)[0],'连接已关闭或收到多余输入')
                    require(master.poll() is None and base.poll() is None,'主机或驱动退出')
                    require(relay.poll() is None and pub.get_num_connections()==1,'门控断开')
                    require(not holds[-1][1] and states[-1][1]=='ARMED','门控或驱动锁停 '+states[-1][1])
                    require(t-speeds[-1][0]<.13 and t-outputs[-1][0]<.15,'反馈或门控输出中断')
                    for r in speeds[seen:]:
                        seen+=1
                        validate_sample(r[1:],allowed)
                        if cmd!=ZERO:
                            require(r[1]*math.copysign(1,cmd[0])>-.02,'方向异常，停止')
                            require(abs(r[1])<.14,'速度超出本轮检查范围')
                    for r in outputs[sent:]:
                        sent+=1
                        require(r[1:]==ZERO or matches(r[1:],allowed),'门控速度异常 '+str(r))
                    t=now()
                    if t-start>=seconds:
                        break
                    if t>=due:
                        require(cmd==ZERO or t-due<.035,'发送调度超时')
                        pub.publish(msg)
                        due=t+.05
                    time.sleep(.004)
                return speeds[idx:]

            pre=phase(1.,ZERO,ZERO)
            require(len(pre)>=30 and len(outputs)>=15 and all(r[1:]==ZERO for r in outputs),
                    '静止或门控检查未通过')
            print('静止反馈 %d 帧，门控全零，末帧'%len(pre),pre[-1][1:],flush=True)
            if mode=='check':
                return
            # Keep sending zero until a fresh, single-use operator response.
            limit=now()+15.
            print(READY,mode,flush=True)
            reply=b''
            while not reply.endswith(b'\n'):
                phase(.05,ZERO,ZERO)
                require(now()<limit,'等待确认超时，未发送运动指令')
                if select.select([sys.stdin],[],[],0)[0]:
                    b=os.read(0,32)
                    require(b and len(reply)+len(b)<=16,'取消或断开')
                    reply+=b
            require(reply==(mode+'\n').encode(),'未确认方向')
            phase(.12,ZERO,ZERO)
            deadline=now()+.70
            print('单次 0.60 s，目标 vx vy wz',target,'M1 到 M4',SIGNS[mode],flush=True)
            index=len(outputs)
            moving=phase(.60,target,target)
            event=now()
            pub.publish(Twist())
            after=phase(1.25,ZERO,target)
            # Defer console and SSH output until the stop interval has elapsed.
            for k in range(-6,12):
                rows=[r for r in moving+after if k<=10*(r[0]-event)<k+1]
                if rows:
                    print('%+5d ms n=%2d 平均 vx vy wz'%(k*100,len(rows)),
                          *(round(sum(r[i] for r in rows)/len(rows),4) for i in (1,2,3)))
            for label,rows in [('运动末段',[r for r in moving if r[0]>=event-.25]),
                               ('停车请求后首100ms',[r for r in after if r[0]<event+.1])]:
                if rows:
                    m2=sum(x-y-.21125*w for _,x,y,w in rows)/len(rows)
                    m3=sum(x+y-.21125*w for _,x,y,w in rows)/len(rows)
                    print('%s 编码器反推 M2 %.4f M3 %.4f m/s'%(label,m2,m3))
            evaluate(moving,after,outputs[index:],event,target)
            require(all(still(r[1:]) for r in after if r[0]>=event+.65),'减速时间过长或再次运动')
            require(all(r[1]*math.copysign(1,target[0])>-.02 and abs(r[1])<.14
                        for r in moving+after),'速度或方向异常')
        finally:
            if pub is not None:
                for _ in range(8):
                    try:
                        pub.publish(Twist())
                        time.sleep(.05)
                    except Exception:
                        break
            finish(base)
            finish(relay)
            finish(master)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=MODES)
    parser.add_argument('--hardware',action='store_true',help='落地短直线，必须现场确认')
    args=parser.parse_args()
    label='实车落地' if args.hardware else '虚拟串口'
    if __name__=='__ground_remote__':
        # Real runs require a local terminal confirmation AND an explicit SSH environment flag.
        require(not args.hardware or os.getenv('FY_GROUND_OPERATOR')==args.mode,'缺少操作员确认')
        print(label,args.mode,flush=True)
        trial(args.mode,args.hardware)
        print('反馈检查通过',label,args.mode,'。请核对实际方向、车身偏转和是否已完全停稳。' if args.hardware else '')
        return
    if args.hardware:
        require(sys.stdin.isatty(),'必须现场交互确认')
        print('仅限平整封闭空地，四周无人无障碍，已验证独立急停，操作者在场。')
        print('仅发零速。' if args.mode=='check' else '单次直线点动，0.08 m/s，约 0.60 s，不含停车时间。没有避障。')
        termios.tcflush(sys.stdin,termios.TCIFLUSH)
        if input('确认现场具备条件，输入 ready 并回车 ')!='ready':
            sys.exit('已取消')
    payload=Path(__file__).read_bytes()
    # Read exactly the script bytes, reserving stdin for the later start signal.
    bootstrap="import sys;__name__='__ground_remote__';exec(compile(sys.stdin.buffer.read(%d),'ground_trial.py','exec'))"%len(payload)
    env='export PYTHONDONTWRITEBYTECODE=1'
    if args.hardware: env+=' FY_GROUND_OPERATOR='+args.mode
    command=env+' && . /opt/ros/noetic/setup.bash && python3 -B -u -c '+shlex.quote(bootstrap)+' '+args.mode
    if args.hardware: command+=' --hardware'
    ssh=['ssh','-o','BatchMode=yes','-o','UpdateHostKeys=no','-o','StrictHostKeyChecking=yes',
         '-o','ConnectTimeout=5','-i',os.path.expanduser('~/.ssh/id_ed25519_car'),
         'firefly@192.168.31.241',command]
    logdir=Path(__file__).resolve().parent/'ground_logs'
    logdir.mkdir(exist_ok=True)
    name=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f_')+('real_' if args.hardware else 'sim_')+args.mode+'.log'
    print('本机记录',logdir/name,flush=True)
    with (logdir/name).open('xb') as log, subprocess.Popen(ssh,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                                          stderr=subprocess.STDOUT) as proc:
        confirmed=False
        try:
            proc.stdin.write(payload)
            proc.stdin.flush()
            for line in proc.stdout:
                log.write(line)
                log.flush()
                print(line.decode(errors='replace'),end='',flush=True)
                if line.strip()==(READY+' '+args.mode).encode():
                    require(not confirmed and args.mode!='check','重复或意外请求')
                    if args.hardware:
                        termios.tcflush(sys.stdin,termios.TCIFLUSH)
                        print('再次确认前后无人且独立急停就绪，10 秒内输入 '+args.mode+' 并回车才会运动，其他输入取消。',flush=True)
                        if not select.select([sys.stdin],[],[],10)[0] or sys.stdin.readline().strip()!=args.mode:
                            print('已取消。')
                            proc.stdin.close()
                            continue
                    confirmed=True
                    proc.stdin.write((args.mode+'\n').encode())
                    proc.stdin.flush()
            sys.exit(proc.wait())
        finally:
            proc.stdin.close()


if __name__ in ('__main__','__ground_remote__'):
    try:
        main()
    except (Exception,KeyboardInterrupt) as exc:
        sys.exit('测试中止，请确认停车。实车异常请立即独立切断动力。'+str(exc))
