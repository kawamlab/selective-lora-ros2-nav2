"""Local event trace for E3/E7. No packets or command decisions are altered."""
import json
import os
import re
import time
import threading
from pathlib import Path

def stamp_ns(stamp):
    return int(stamp.sec)*1_000_000_000+int(stamp.nanosec)

def pose_values(p):
    return dict(x=p.position.x,y=p.position.y,z=p.position.z,qx=p.orientation.x,qy=p.orientation.y,qz=p.orientation.z,qw=p.orientation.w)

def transform_values(t):
    return dict(x=t.translation.x,y=t.translation.y,z=t.translation.z,qx=t.rotation.x,qy=t.rotation.y,qz=t.rotation.z,qw=t.rotation.w)

def twist_values(t):
    return dict(vx=t.linear.x,vy=t.linear.y,vz=t.linear.z,wx=t.angular.x,wy=t.angular.y,wz=t.angular.z)

class EventLog:
    def __init__(self,node,role):
        self.node=node;self.role=role
        node.declare_parameter('session_id','')
        node.declare_parameter('log_dir',str(Path.home()/'experiment_logs'))
        self.session=node.get_parameter('session_id').value
        if not re.fullmatch(r'[A-Za-z0-9_.-]+',self.session or '') or self.session in ('.','..'):
            raise ValueError('Set session_id to a nonempty identifier (letters/digits/underscore/dot/hyphen)')
        d=Path(node.get_parameter('log_dir').value).expanduser()/self.session
        d.mkdir(parents=True,exist_ok=True)
        self.path=d/f'{role}_{time.time_ns()}_{os.getpid()}.jsonl'
        self.f=self.path.open('x',encoding='utf-8',buffering=1)
        self.lock=threading.Lock()
        self.n=0;self.failed=False;self.closed=False
        self.emit('session_start',schema='e3e7-v0.1',pid=os.getpid(),use_sim_time=node.get_parameter('use_sim_time').value)
        node.get_logger().info(f'Experiment log: {self.path}')
    def emit(self,event,**fields):
        # Timestamp on caller before waiting for lock; ordinal is file order.
        mono=time.monotonic_ns();wall=time.time_ns();ros=self.node.get_clock().now().nanoseconds
        with self.lock:
            if self.closed or self.failed:return
            self.n+=1
            try:self.f.write(json.dumps(dict(event=event,session_id=self.session,role=self.role,index=self.n,wall_ns=wall,mono_ns=mono,ros_ns=ros,**fields),ensure_ascii=False,allow_nan=False)+'\n')
            except (OSError,ValueError,TypeError) as e:
                self.failed=True
                self.node.get_logger().error(f'Experiment log FAILED; invalidate this recording: {e}')
    def close(self):
        self.emit('session_end')
        with self.lock:
            if not self.closed:self.f.close();self.closed=True
