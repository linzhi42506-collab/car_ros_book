#!/usr/bin/env python3
"""One bounded speed-chain trial on a private ROS1 master. No navigation launch.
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
import signal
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
MODES = ('check', 'stop', 'upstream', 'hold', 'gate_loss')
DRIVER_SHA = '0c2243f6ced2bb5b6bd888fd1eee9e0fdf26122927f58d88bea2b766d4d9bcbc'
GATE_SHA = '0c7d9e338a9352c92b192bd9f841c344a54a020843dee92504bf1dac2e94f183'
INPUT = '/book_navigation/cmd_vel'
OUTPUT = '/cmd_vel'
LOCKED = 'LOCKED: no fresh command'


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
        vx = 0.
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
                    vx,vy,w = struct.unpack_from('<fff', b,3)
                    require((vx==0 or abs(vx-.08)<1e-5) and vy==w==0,'模拟端收到意外速度')
                    packets.append((now(),vx))
                b = struct.pack('<BBBfff',170,16,1,vx,0,0)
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
        if mode=='gate_loss':
            require(.15<=dt<=.30,'驱动超时与预期不符')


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
            from std_srvs.srv import SetBool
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
                return subprocess.Popen([str(gate),'__name:=book_base_gate'],stdout=subprocess.DEVNULL)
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
            rospy.wait_for_service('/book_base/hold',timeout=2)
            hold=rospy.ServiceProxy('/book_base/hold',SetBool)

            def quiet(records):
                return len(records)>=12 and all(abs(v)<.015 and abs(y)<.015 and abs(w)<.08
                                                for _,v,y,w in records[-12:])

            def phase(seconds,x,loss=False):
                idx=len(speeds)
                t0=due=now()
                last=None
                while now()-t0<seconds:
                    t=now()
                    require(master.poll() is None and base.poll() is None,'主机或驱动退出')
                    require(t-speeds[-1][0]<.13,'轮速反馈中断')
                    require(all(math.isfinite(v) for v in speeds[-1][1:]),'反馈无效')
                    if not loss:
                        require(relay.poll() is None and pub.get_num_connections()==1,'门控断开')
                        require(states[-1][1]=='ARMED','非预期锁停 '+states[-1][1])
                        require(t-outputs[-1][0]<.15,'门控输出中断')
                    if x is not None and t>=due:
                        require(not x or t-due<.035,'发送调度超时')
                        m=Twist()
                        m.linear.x=x
                        pub.publish(m)
                        last=t
                        due=t+.05
                    time.sleep(.004)
                return speeds[idx:],last

            pre,_=phase(1.,0.)
            require(len(pre)>=30 and quiet(pre) and len(outputs)>=15 and
                    all(r[1:]==(0.,0.,0.) for r in outputs),'静止或门控检查未通过')
            print('静止反馈 %d 帧，门控输出全零，末帧'%len(pre),pre[-1][1:],flush=True)
            if mode=='check':
                return
            print('上游开始短时前进指令 0.08 m/s，约 0.6 s',flush=True)
            index=len(outputs)
            moving,last=phase(.60,.08)
            event=now()
            if mode=='gate_loss':
                # Terminate only this test's child, never a system-wide process.
                relay.terminate()
            elif mode=='hold':
                require(hold(True).success,'门控暂停请求失败')
            after,_=phase(1.25,0. if mode=='stop' else None,mode=='gate_loss')
            out=outputs[index:]
            require(sum(r[1]>.025 for r in moving)>=3,'缺少运动反馈，不能判定停车')
            require(sum(abs(r[1]-.08)<1e-5 for r in out)>=5,'门控未持续转发前进指令')
            require(all((r[1]==0. or abs(r[1]-.08)<1e-5) and r[2]==r[3]==0. for r in out),
                    '门控速度异常')
            require(len(after)>=35 and quiet(after),'末段轮速未归零')
            print('运动峰值 vx %.3f，末帧'%max(r[1] for r in moving),after[-1][1:])
            if mode=='gate_loss':
                require(relay.poll() is not None and states[-1][1]==LOCKED and
                        now()-out[-1][0]>.6,'门控退出或驱动锁停未确认')
                dt=states[-1][0]-out[-1][0]
                print('门控末帧至驱动锁停 %.0f ms'%(dt*1000))
                require(.12<dt<.38,'锁停时序异常')
                relay=start_gate()
                resumed=len(outputs)
                recovery,_=phase(1.5,None,True)
                require(relay.poll() is None and len(outputs[resumed:])>=5 and
                        all(r[1:]==(0.,0.,0.) for r in outputs[resumed:]) and
                        states[-1][1]==LOCKED and quiet(recovery),'门控恢复后状态异常')
                print('门控已在无上游指令下重启，输出零速，驱动仍锁停')
            else:
                nonzero=next(i for i,r in enumerate(out) if r[1])
                zero=next((i for i in range(nonzero+1,len(out)) if out[i][1]==0.),None)
                require(zero is not None and all(r[1]==0. for r in out[zero:]),'门控未清零或重放了旧速度')
                dt=out[zero][0]-(last if mode=='upstream' else event)
                print(('末条上游指令' if mode=='upstream' else '停车请求')+'至门控首条零速 %.0f ms'%(dt*1000))
                require((.30<dt<.50) if mode=='upstream' else (0<=dt<.18),'门控时序异常')
                if mode=='hold':
                    require(holds[-1][1] and hold(False).success,'暂停或解除失败')
                    released=len(outputs)
                    recovery,_=phase(.55,None)
                    require(not holds[-1][1] and len(outputs[released:])>=5 and
                            all(r[1]==0. for r in outputs[released:]) and quiet(recovery),'解除暂停后状态异常')
                    print('解除暂停后没有上游新指令，门控持续输出零速')
                require(states[-1][1]=='ARMED','驱动意外锁停')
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
    parser.add_argument('--hardware',action='store_true',help='真实固定台架，必须现场确认')
    args=parser.parse_args()
    label='实车台架' if args.hardware else '虚拟串口'
    if __file__=='<stdin>':
        # Real runs require a local terminal confirmation AND an explicit SSH environment flag.
        require(not args.hardware or os.getenv('FY_CHAIN_OPERATOR')==args.mode,'缺少操作员确认')
        print(label,args.mode,flush=True)
        trial(args.mode,args.hardware)
        print('通过：',label,args.mode,'。实车仍须确认四轮已停。' if args.hardware else '')
        return
    if args.hardware:
        print('仅固定台架，四轮离地，人员远离，备好独立断电。')
        print('仅发零速。' if args.mode=='check' else '有短时运动！上游中断测试会短暂保持上一条指令。')
        if not sys.stdin.isatty() or input('现场确认，输入 '+args.mode+'：')!=args.mode:
            sys.exit('已取消')
    env='export PYTHONDONTWRITEBYTECODE=1'
    if args.hardware: env+=' FY_CHAIN_OPERATOR='+args.mode
    command=env+' && . /opt/ros/noetic/setup.bash && python3 -B -u - '+args.mode
    if args.hardware: command+=' --hardware'
    ssh=['ssh','-o','BatchMode=yes','-o','UpdateHostKeys=no','-o','StrictHostKeyChecking=yes',
         '-o','ConnectTimeout=5','-i',os.path.expanduser('~/.ssh/id_ed25519_car'),
         'firefly@192.168.31.241',command]
    logdir=Path(__file__).resolve().parent/'chain_logs'
    logdir.mkdir(exist_ok=True)
    name=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f_')+('real_' if args.hardware else 'sim_')+args.mode+'.log'
    print('本机记录',logdir/name,flush=True)
    with (logdir/name).open('xb') as log, subprocess.Popen(ssh,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                                          stderr=subprocess.STDOUT) as proc:
        proc.stdin.write(Path(__file__).read_bytes())
        proc.stdin.close()
        for line in proc.stdout:
            log.write(line)
            log.flush()
            print(line.decode(errors='replace'),end='',flush=True)
        sys.exit(proc.wait())


if __name__=='__main__':
    try:
        main()
    except (Exception,KeyboardInterrupt) as exc:
        sys.exit('测试未通过，请确认已停，实车请切断动力。'+str(exc))
