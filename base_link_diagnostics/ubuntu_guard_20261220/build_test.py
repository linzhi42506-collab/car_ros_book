"""Use existing catkin include/link flags, never a catkin build destination."""
import pathlib,subprocess,shlex
p=pathlib.Path.home()/'fyrobot_ws/build/fyrobot/CMakeFiles/fy_base_node.dir'
opts=[]
for line in (p/'flags.make').read_text().splitlines():
    if line.startswith('CXX_'):
        opts.extend(shlex.split(line.split('=',1)[1]))
libs=shlex.split((p/'link.txt').read_text())
libs=libs[libs.index('-o')+2:]
assert '-o' not in libs
subprocess.run(['/usr/bin/c++',*opts,'fy_serial_node.cpp','-o','./guard_test',*libs],check=True)
