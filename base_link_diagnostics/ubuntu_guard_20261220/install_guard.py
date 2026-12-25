"""Install two verified files, preserving catkin symlinks. Never starts a node."""
from pathlib import Path
import os,sys,hashlib,shutil,subprocess,tempfile
base=Path.home()/'fyrobot_ws'
backup=Path('/home/firefly/car_ros_book/backups/fy_base_node_before_guard_20261220_203927')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check(condition,message):
    if not condition:raise RuntimeError(message)
def idle():
    for proc in ('fy_base_node','move_base','book_base_gate','rosmaster','roslaunch','guard_test'):
        check(subprocess.run(['pgrep','-x',proc]).returncode==1,'active process: '+proc)
    check(subprocess.run(['fuser','/dev/ttyAMA0']).returncode==1,'chassis tty in use')
def swap(src,dst):
    with tempfile.NamedTemporaryFile(dir=dst.parent,delete=False) as tmp:
        tmp.write(src.read_bytes())
        os.fchmod(tmp.fileno(),dst.stat().st_mode & 0o777)
        tmp.flush()
        os.fsync(tmp.fileno())
    os.replace(tmp.name,dst)
    check(sha(dst)==sha(src),'copy failed')
idle()
subprocess.run(['sha256sum','-c','SHA256SUMS'],cwd=backup,check=True)
subprocess.run(['sha256sum','-c','VERIFIED_SOURCE'],check=True)
src=base/'src/fyrobot/src/fy_serial_node.cpp'
link=base/'devel/lib/fyrobot/fy_base_node'
exe=link.resolve(strict=True)
check(link.is_symlink() and str(exe)==(backup/'binary_path').read_text().strip(),'binary path changed')
check(sha(src)==sha(backup/src.name) and sha(exe)==sha(backup/exe.name),'original changed')
check(sha(Path('guard_test'))=='0c2243f6ced2bb5b6bd888fd1eee9e0fdf26122927f58d88bea2b766d4d9bcbc','tested executable changed')
for original in [base/'src/fyrobot/CMakeLists.txt',base/'src/fyrobot/launch/bringup_with_laser.launch']:
    check(sha(original)==sha(backup/original.name),'unexpected launch/build change')
check('not found' not in subprocess.check_output(['ldd','guard_test'],text=True),'library missing')
idle()
try:
    swap(Path(src.name),src)
    swap(Path('guard_test'),exe)
    check(sha(link)==sha(Path('guard_test')) and os.access(link,os.X_OK),'symlink failure')
    for f in (src,link):print(sha(f),f)
except BaseException:
    swap(backup/src.name,src)
    swap(backup/exe.name,exe)
    raise
