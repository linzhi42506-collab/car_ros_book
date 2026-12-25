#!/usr/bin/env python3
"""Run on the operator's Ubuntu computer. Only explicit commands reach the car.
The SSH child owns one private loopback master and one guarded driver process.
"""
import hashlib, math, os, signal, socket, subprocess, sys, tempfile, time, xmlrpc.client
from pathlib import Path

EXPECTED = '0c2243f6ced2bb5b6bd888fd1eee9e0fdf26122927f58d88bea2b766d4d9bcbc'
now = time.monotonic

def finish(proc):
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=4)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()

def check(ok, message):
    if not ok:
        raise RuntimeError(message)

def run(mode, pty=None):
    real = pty is None
    binary = Path.home()/'fyrobot_ws/devel/lib/fyrobot/fy_base_node' if real else Path.cwd()/'guard_test'
    check(hashlib.sha256(binary.read_bytes()).hexdigest()==EXPECTED,'驱动版本不匹配，退出')
    device='/dev/ttyAMA0' if real else pty
    if real:
        for name in ('rosmaster','roslaunch','fy_base_node','move_base','book_base_gate'):
            check(subprocess.run(['pgrep','-x',name]).returncode==1,'已有 ROS 进程或检查失败，退出')
        check(subprocess.run(['fuser',device]).returncode==1,'串口已占用，退出')
    else:
        check(device.startswith('/dev/pts/'),'模拟模式只允许 PTY')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0))
        port=sock.getsockname()[1]
    check(port!=11311,'禁止使用默认 ROS master')
    with tempfile.TemporaryDirectory(prefix='fy_bench_') as tmp:
        uri='http://127.0.0.1:%d'%port
        os.environ.update(ROS_MASTER_URI=uri, ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1',
                          ROS_HOME=tmp, ROS_LOG_DIR=tmp+'/log', ROS_NAMESPACE='/')
        master=driver=pub=None
        try:
            master=subprocess.Popen(['rosmaster','--core','-p',str(port)],stdout=subprocess.DEVNULL)
            rpc=xmlrpc.client.ServerProxy(uri)
            for _ in range(100):
                try:
                    if rpc.getPid('/probe')[2]==master.pid: break
                except OSError: pass
                time.sleep(.05)
            else: raise RuntimeError('无法启动独立 master')
            import rospy
            from geometry_msgs.msg import Twist
            from std_msgs.msg import String
            from nav_msgs.msg import Odometry
            rospy.init_node('bench_operator',disable_signals=True,disable_rosout=True)
            rows=[]
            status=['STARTING']
            def on_state(msg):
                status[0]=msg.data
                print('驱动状态',msg.data,flush=True)
            def on_odom(msg):
                v=msg.twist.twist
                rows.append((now(),v.linear.x,v.linear.y,v.angular.z))
            sub=rospy.Subscriber('/fy_base_node/guard_state',String,on_state,queue_size=4)
            odom=rospy.Subscriber('/raw_odom',Odometry,on_odom,queue_size=20)
            pub=rospy.Publisher('/bench/input',Twist,queue_size=1)
            driver=subprocess.Popen([str(binary),'__name:=fy_base_node','/cmd_vel:=/bench/input',
                '/tf:=/fyrobot/raw_tf','_port:='+device,'_pty_only:='+('false' if real else 'true')],
                stdout=subprocess.DEVNULL)
            def phase(seconds,x,strict=False):
                start=due=now()
                idx=len(rows)
                while now()-start<seconds:
                    check(driver.poll() is None,'驱动已退出')
                    if strict:
                        check(rows and now()-rows[-1][0]<.13,'反馈中断，终止')
                        check(pub.get_num_connections()==1,'指令订阅连接异常')
                        if x is not None: check(status[0]=='ARMED','未处于 ARMED，终止')
                    if x is not None and now()>=due:
                        check(not x or now()-due<.035,'发送调度超时')
                        m=Twist()
                        m.linear.x=x
                        pub.publish(m)
                        due=now()+.05
                    time.sleep(.004)
                return rows[idx:]
            def stationary(records):
                return len(records)>=12 and all(abs(x)<.015 and abs(y)<.015 and abs(w)<.08
                                                   for _,x,y,w in records[-12:])
            for _ in range(80):
                if len(rows)>=8 and pub.get_num_connections()==1: break
                check(driver.poll() is None,'驱动启动失败')
                time.sleep(.05)
            check(len(rows)>=8 and pub.get_num_connections()==1,'没有轮速反馈或订阅连接失败')
            pre=phase(1.0,0.)
            print('静止检查帧数',len(pre),'末帧',pre[-1][1:] if pre else None,flush=True)
            check(len(pre)>=30 and stationary(pre) and status[0]=='ARMED','静止检查未通过')
            if mode=='check': return
            print('开始 0.08 m/s，约 0.6 秒',flush=True)
            moving=phase(.60,.08,True)
            start=now()
            after=phase(1.,None if mode=='gap' else 0.,True)
            print('运动阶段最大 vx',round(max((r[1] for r in moving),default=0.),3))
            for i in range(10):
                vals=[r[1] for r in after if i<=10*(r[0]-start)<i+1]
                print('%3d–%4d ms 平均 vx'%(100*i,100*i+100),
                      round(sum(vals)/len(vals),3) if vals else '无反馈')
            check(len(after)>=30 and stationary(after),'末段未确认静止，请切断动力')
            check(sum(r[1]>.025 for r in moving)>=3,'未确认运动，不能判定停车')
            expected='LOCKED: no fresh command' if mode=='gap' else 'ARMED'
            check(status[0]==expected,'状态与预期不符')
            print('状态和轮速符合预期，另请确认四轮已停。',flush=True)
        finally:
            if pub is not None:
                for _ in range(8):
                    try: pub.publish(Twist());time.sleep(.05)
                    except Exception: break
            finish(driver)
            finish(master)

if __name__=='__main__':
    if len(sys.argv)!=2 or sys.argv[1] not in ('check','stop','gap'):
        sys.exit('用法 python3 driver_bench.py check|stop|gap')
    mode=sys.argv[1]
    if __file__=='<stdin>':
        try: run(mode)
        except Exception as err: sys.exit('台架测试终止，请确认动力已切断。'+str(err))
    else:
        print('仅限固定台架。check 只发零速。stop 和 gap 含短时运动。')
        if not sys.stdin.isatty() or input('确认四轮离地、人员远离且可独立断电，输入 '+mode+'：')!=mode: sys.exit('已取消')
        args=['ssh','-o','BatchMode=yes','-o','UpdateHostKeys=no','-o','StrictHostKeyChecking=yes',
              '-o','ConnectTimeout=5','-i',os.path.expanduser('~/.ssh/id_ed25519_car'),
              'firefly@192.168.31.241','export PYTHONDONTWRITEBYTECODE=1 && . /opt/ros/noetic/setup.bash && python3 -B -u - '+mode]
        sys.exit(subprocess.run(args,input=Path(__file__).read_bytes()).returncode)
