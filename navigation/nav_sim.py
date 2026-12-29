"""Offline only. One Jazzy graph, shared memory transport, no robot bridge."""
import os
import sys
import json
import fcntl
from office_receiver import Receiver
import subprocess
import tempfile
import queue
import threading
from math import cos, sin, atan2, hypot, isfinite
from pathlib import Path
from time import monotonic

CONFIG = Path(__file__).resolve().parent / "config"
profile = str(CONFIG / "office_shm.xml")
os.environ.update(ROS_DOMAIN_ID="161", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                  FASTRTPS_DEFAULT_PROFILES_FILE=profile, FASTDDS_DEFAULT_PROFILES_FILE=profile,
                  ROS_AUTOMATIC_DISCOVERY_RANGE="SYSTEM_DEFAULT", OPENBLAS_NUM_THREADS="1")
for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
    os.environ.pop(key, None)

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.action import ActionClient
from geometry_msgs.msg import TransformStamped, Twist
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from nav_msgs.msg import OccupancyGrid, Odometry, Path as Route
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from lifecycle_msgs.srv import GetState
from scipy.ndimage import distance_transform_edt, binary_erosion


def params():
    def cost(local):
        name = "local_costmap" if local else "global_costmap"
        obstacle = dict(plugin="nav2_costmap_2d::ObstacleLayer", observation_sources="lidar",
                        lidar=dict(topic="/trial/cloud", data_type="PointCloud2", marking=True,
                                   clearing=True, obstacle_max_range=3., raytrace_max_range=3.2,
                                   min_obstacle_height=.08, max_obstacle_height=1.8))
        cfg = dict(global_frame="map", robot_base_frame="base_link", robot_radius=.30,
                   footprint_padding=0., resolution=.1, update_frequency=5., publish_frequency=5.,
                   always_send_full_costmap=True, transform_tolerance=.5,
                   plugins=["static_layer", "obstacle_layer", "inflation_layer"],
                   static_layer=dict(plugin="nav2_costmap_2d::StaticLayer",
                                     map_topic="/trial/map", map_subscribe_transient_local=True),
                   obstacle_layer=obstacle,
                   inflation_layer=dict(plugin="nav2_costmap_2d::InflationLayer",
                                        inflation_radius=.5, cost_scaling_factor=3.))
        if local:
            cfg.update(rolling_window=True, width=4, height=4, resolution=.025)
        return {name: {"ros__parameters": cfg}}

    bt = dict(global_frame="map", robot_base_frame="base_link", odom_topic="/trial/odom",
              navigators=["navigate_to_pose"], default_nav_to_pose_bt_xml=str(CONFIG/"office.xml"),
              navigate_to_pose=dict(plugin="nav2_bt_navigator::NavigateToPoseNavigator"))
    planner = dict(planner_plugins=["GridBased"],
                   GridBased=dict(plugin="nav2_navfn_planner::NavfnPlanner", tolerance=.05,
                                  use_astar=False, allow_unknown=False))
    return dict(controller_server={"ros__parameters": yaml.safe_load((CONFIG/"office_dwb.yaml").read_text())},
                planner_server={"ros__parameters": planner}, bt_navigator={"ros__parameters": bt},
                local_costmap=cost(True), global_costmap=cost(False))


def output(event, **data):
    print(json.dumps(dict(event=event, **data), allow_nan=False), flush=True)


class Trial(Node):
    def __init__(self, folder, start_y=3.15):
        super().__init__("office_trial")
        self.receiver = Receiver()
        self.action = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = TransformBroadcaster(self)
        self.fixed = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.rotation.w = 1.
        self.origin = t
        self.fixed.sendTransform(t)
        self.odom = self.create_publisher(Odometry, "/trial/odom", 1)
        self.cloud = self.create_publisher(PointCloud2, "/trial/cloud", 1)
        self.grid = self.create_publisher(OccupancyGrid, "/trial/map",
                                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, "/trial/velocity", self.velocity, 1)
        self.create_subscription(Route, "/plan", self.plan, 1)
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.local, 1)
        meta = yaml.safe_load((folder/"map.yaml").read_text())
        self.lo = np.array(meta["origin"][:2])
        assert meta["resolution"] == .1 and meta["origin"][2] == 0
        _, size, _, raw = (folder/"map.pgm").read_bytes().split(b"\n", 3)
        w, h = map(int, size.split())
        self.world = np.frombuffer(raw, np.uint8).reshape(h, w)[::-1]
        self.clearance = distance_transform_edt(self.world == 254)*.1
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.width, m.info.height, m.info.resolution = w, h, .1
        m.info.origin.position.x, m.info.origin.position.y = self.lo
        m.info.origin.orientation.w = 1.
        m.data = np.where(self.world == 254, 0, 100).flatten().tolist()
        self.grid.publish(m)
        self.pose = [-2.45, start_y, 0.]
        self.block = None
        if not self.safe(*self.pose[:2]):
            raise ValueError("Invalid office start")
        a = np.arange(360)*np.pi/180
        self.rays = np.stack([np.cos(a), np.sin(a)], axis=1)[:, None, :]*np.arange(.1, 3.31, .05)[None,:,None]
        self.goal = self.pending = self.goal_handle = None
        self.canceling = False
        self.ready = False
        self.lifecycle = self.create_client(GetState, "/bt_navigator/get_state")
        self.check = None
        self.active = False
        self.check_time = 0.
        self.fault = ""
        self.clock_tick = 0.
        self.last = monotonic()
        self.last_cloud = self.last_pose = self.last_cost = self.last_cmd = self.last_report = 0.
        self.raw = self.speed = (0., 0.)
        self.stop_since = 0.
        self.points = []
        self.hits = []
        self.sectors = {}
        self.clear = 0.
        self.restart = None
        self.restart_at = 0.
        self.create_timer(.033, self.step)

    def safe(self, x, y):
        i, j = np.floor((np.array([x,y])-self.lo)*10).astype(int)
        return (0 <= i < self.world.shape[1] and 0 <= j < self.world.shape[0]
                and self.clearance[j,i] >= .37 and
                (self.block is None or hypot(x-self.block[0], y-self.block[1]) > .45))

    def local(self, msg):
        self.last_cost = monotonic()
        i = msg.info
        lethal = np.array(msg.data).reshape(i.height,i.width) >= 99
        y,x = np.where(lethal & ~binary_erosion(lethal,border_value=1))
        self.points = np.column_stack(((x+.5)*i.resolution+i.origin.position.x,
                                        (y+.5)*i.resolution+i.origin.position.y)).round(3).tolist()

    def plan(self, msg):
        if self.goal and not self.canceling:
            output("path", points=[[p.pose.position.x,p.pose.position.y] for p in msg.poses])

    def scan(self, stamp):
        xy = self.rays + self.pose[:2]
        i,j = np.floor((xy-self.lo)*10).astype(int).transpose(2,0,1)
        h,w = self.world.shape
        cells = self.world[j.clip(0,h-1),i.clip(0,w-1)]
        cells[(i<0)|(j<0)|(i>=w)|(j>=h)] = 205
        if self.block:
            cells[np.sum((xy-self.block)**2,axis=2) <= .15**2] = 0
        hit = cells != 254
        hit[:,-1] = True
        k = (np.arange(360), hit.argmax(1))
        yaw = self.pose[2]
        rays = self.rays[k] @ np.array([[cos(yaw),-sin(yaw)],[sin(yaw),cos(yaw)]])
        dist = np.linalg.norm(rays,axis=1)
        front = (rays[:,0]>0) & (abs(rays[:,1])<.3)
        self.clear = float(dist[front].min(initial=3.))
        angle = np.arctan2(rays[:,1],rays[:,0])
        for name, center in zip(("front","left","right","rear"),(0,np.pi/2,-np.pi/2,np.pi)):
            sector = np.cos(angle-center) >= .7071
            def nearest(value):
                values = dist[sector & (cells[k]==value) & (dist<=3)]
                return round(float(values.min()),2) if values.size else None
            self.sectors[name] = dict(obstacle_m=nearest(0),unknown_m=nearest(205))
        # Unknown boundaries stay lethal in the static layer, never report them as objects.
        xyz = np.column_stack((rays, np.where(cells[k]==0,.4,0.))).astype(np.float32)
        self.hits=xyz[(cells[k]==0)&(dist<=3)].astype(float).round(3).tolist()
        self.cloud.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id="base_link"), xyz))
        self.last_cloud = monotonic()
        self.fixed.sendTransform(self.origin)

    def velocity(self, msg):
        if self.goal and self.goal_handle and not self.canceling:
            self.raw = (msg.linear.x,msg.angular.z)
            self.last_cmd = monotonic()

    def healthy(self, now):
        return (now-self.clock_tick<.25 and now-self.last_pose < .25 and now-self.last_cloud < .4
                and now-self.last_cost < .85 and self.action.server_is_ready())

    def step(self):
        now = monotonic()
        dt, self.last = now-self.last, now
        x,y,a = self.pose
        v,w = self.raw
        if self.goal and not self.canceling and (dt>.25 or not self.healthy(now)):
            self.stop("stale")
        if self.canceling and now-self.stop_since > 3:
            raise RuntimeError("Cancel receipt timeout")
        if not self.goal or self.canceling or now-self.last_cmd > .25 or not all(map(isfinite,(v,w))):
            v=w=0.
        elif abs(w)>.29 or v==0:
            v,w=0.,max(-.35,min(.35,w))
        else:
            v,w=max(0.,min(.25,v)),0.
        if self.goal and not self.canceling:
            try:
                if self.last_cmd and now-self.last_cmd>.35:
                    raise ValueError("STREAM_TIMEOUT")
                v,w=self.receiver.drive(v,w,a,dt,self.last_cloud,self.clock_tick,self.clear)
            except (ValueError,TimeoutError) as error:
                self.stop(str(error))
                v=w=0.
        nx,ny = x+v*dt*cos(a),y+v*dt*sin(a)
        if self.goal and not self.canceling and not self.safe(nx,ny):
            self.stop("blocked")
            nx,ny,v,w=x,y,0.,0.
        self.speed = (v,w)
        a += w*dt
        self.pose = [nx,ny,atan2(sin(a),cos(a))]
        stamp = self.get_clock().now().to_msg()
        if self.fault != "clock":
            self.clock_tick=now
        if self.fault != "pose":
            t = TransformStamped(header=Header(stamp=stamp,frame_id="odom"),child_frame_id="base_link")
            t.transform.translation.x,t.transform.translation.y = nx,ny
            t.transform.rotation.z,t.transform.rotation.w = sin(a/2),cos(a/2)
            self.tf.sendTransform(t)
            o = Odometry(header=t.header,child_frame_id=t.child_frame_id)
            o.pose.pose.position.x,o.pose.pose.position.y=nx,ny
            o.pose.pose.orientation=t.transform.rotation
            o.twist.twist.linear.x,o.twist.twist.angular.z=v,w
            self.odom.publish(o)
            self.last_pose = now
        if now-self.last_cloud>.095 and self.fault!="cloud":
            self.scan(stamp)
        if self.restart and now-self.restart_at>1.:
            self.stop("stale")
        if self.restart and self.healthy(now) and now-self.last_cost<.35:
            cmd,self.restart=self.restart,None
            self.request(cmd)
        if not self.ready and now-self.check_time>.25 and self.lifecycle.service_is_ready():
            self.check_time=now
            if self.check and self.check.done():
                self.active=self.check.result().current_state.id==3
                self.check=None
            if not self.active and not self.check:
                self.check=self.lifecycle.call_async(GetState.Request())
        if not self.ready and self.active and self.healthy(now):
            self.ready=True
            output("ready",pose=self.pose)
        if self.ready and now-self.last_report >= .12:
            self.last_report=now
            output("state",t=now,pose=self.pose,speed=self.speed,raw=self.raw,goal=self.goal,
                   local=self.points,hits=self.hits,sectors=self.sectors,healthy=self.healthy(now),block=self.block)


    def request(self, cmd):
        if cmd["op"]=="stop":
            self.stop("user")
            return
        if cmd["op"]=="block":
            self.block = None if self.block else [self.pose[0]+.85*cos(self.pose[2]),
                                                  self.pose[1]+.85*sin(self.pose[2])]
            return
        if cmd["op"] not in ("go","relative") or not self.ready or (not self.restart and not self.healthy(monotonic())):
            output("reject",reason="unavailable")
            return
        x,y,a = (float(cmd.get(k,0)) for k in ("x","y","yaw"))
        if cmd["op"]=="relative":
            px,py,b=self.pose
            x,y,a=px+x*cos(b)-y*sin(b),py+x*sin(b)+y*cos(b),a+b
        if not all(map(isfinite,(x,y,a))) or max(abs(x),abs(y))>1000 or not self.safe(x,y):
            output("reject",reason="unsafe")
            return
        goal=[x,y,a]
        def same(target):
            return target is not None and max(abs(v-u) for v,u in zip(goal,target))<1e-6
        if self.restart:
            if same([self.restart[k] for k in ("x","y","yaw")]):
                output("reject",reason="duplicate")
            else:
                self.restart=dict(op="go",x=x,y=y,yaw=a)
        elif same(self.goal) or same(self.pending):
            output("reject",reason="duplicate")
        elif self.goal:
            self.stop("replace")
            self.pending=goal
        else:
            self.send(goal)

    def send(self, goal):
        if not self.receiver.loco:
            self.receiver.start()
            self.restart_at=monotonic()
            self.restart=dict(op="go",x=goal[0],y=goal[1],yaw=goal[2])
            return
        self.last_cmd=0.
        self.goal=goal
        g=NavigateToPose.Goal()
        g.pose.header=Header(frame_id="map",stamp=self.get_clock().now().to_msg())
        p=g.pose.pose
        p.position.x,p.position.y=goal[:2]
        p.orientation.z,p.orientation.w=sin(goal[2]/2),cos(goal[2]/2)
        self.action.send_goal_async(g).add_done_callback(self.accept)
        output("sent",goal=goal)

    def accept(self, future):
        self.goal_handle=future.result()
        if not self.goal_handle.accepted:
            self.finish(0)
            return
        output("accepted",goal=self.goal)
        self.goal_handle.get_result_async().add_done_callback(lambda f:self.finish(f.result().status))
        if self.canceling:
            self.goal_handle.cancel_goal_async()

    def stop(self, why):
        self.speed=self.raw=(0.,0.)
        self.pending=self.restart=None
        self.receiver.stop()
        if self.goal and not self.canceling:
            self.canceling=True
            self.stop_since=monotonic()
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
        output("stop",reason=why,speed=self.speed)

    def finish(self,status):
        self.receiver.stop()
        target=self.goal
        pending=self.pending
        self.speed=self.raw=(0.,0.)
        self.goal=self.pending=self.goal_handle=None
        was_canceling=self.canceling
        self.canceling=False
        error=hypot(target[0]-self.pose[0],target[1]-self.pose[1])
        angle=target[2]-self.pose[2]
        yaw_error=abs(atan2(sin(angle),cos(angle)))
        output("result",status=status,goal=target,pose=self.pose,error=error,yaw_error=yaw_error,
               reached=status==4 and not was_canceling and error<=.09 and yaw_error<=.15 and self.healthy(monotonic()) and not self.fault,speed=self.speed)
        if status==5 and pending:
            self.request(dict(op="go",x=pending[0],y=pending[1],yaw=pending[2]))


def run(folder, log, tmp):
    cfg=Path(tmp)/"params.yaml"
    cfg.write_text(yaml.safe_dump(params()))
    commands=queue.Queue()
    def read():
        try:
            for line in sys.stdin:
                commands.put(json.loads(line))
        finally:
            commands.put(None)
    threading.Thread(target=read,daemon=True).start()
    children=[]
    rclpy.init(args=[])
    node=Trial(folder,3.55 if "--bend" in sys.argv and "--test" in sys.argv else 3.15)
    try:
        for package,name in (("controller","controller_server"),("planner","planner_server"),
                             ("bt_navigator","bt_navigator"),("lifecycle_manager","lifecycle_manager")):
            cmd=[f"/opt/ros/jazzy/lib/nav2_{package}/{name}","--ros-args","--params-file",str(cfg),
                 "-r","cmd_vel:=/trial/velocity","-r","odom:=/trial/odom"]
            if name=="lifecycle_manager":
                cmd+=["-p","autostart:=true","-p","node_names:=[controller_server,planner_server,bt_navigator]"]
            children.append(subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=log,stderr=log))
        start=monotonic()
        while rclpy.ok():
            if any(proc.poll() is not None for proc in children):
                raise RuntimeError("Nav2 node exited")
            if not node.ready and monotonic()-start>32:
                raise TimeoutError("Nav2 startup")
            rclpy.spin_once(node,timeout_sec=.02)
            if not commands.empty():
                c=commands.get()
                if c is None or c["op"]=="exit":
                    break
                if c["op"]=="fault" and "--test" in sys.argv:
                    node.fault=c["kind"]
                    if node.fault=="arm":
                        node.receiver.weight=.01
                    if node.fault=="yaw":
                        node.pose[2]+=.27
                    if node.fault=="node":
                        children[0].terminate()
                else:
                    node.request(c)
    finally:
        try:
            node.stop("shutdown")
        except (BrokenPipeError, OSError, ValueError):
            pass
        for proc in children:
            proc.terminate()
        for proc in children:
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=="__main__":
    folder=Path(sys.argv[1])
    with open(f"/tmp/rua-office-{os.getuid()}.lock","w") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with tempfile.TemporaryDirectory() as tmp, (folder/"nav2.log").open("w") as log:
            run(folder,log,tmp)
