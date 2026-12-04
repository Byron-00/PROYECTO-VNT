#!/usr/bin/env python3
"""Isolated four-car ROS 2 bridge, V5 controllers, and experiment supervisor."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

import gym
import numpy as np
import yaml
from PIL import Image
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from ackermann_msgs.msg import AckermannDriveStamped
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from rosgraph_msgs.msg import Clock as ClockMsg
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from race_core import RaceState, NAMES, HEADING, wrap
from race_visuals import RaceVisuals
from sakhir_four_gap import SakhirGapController

NS = ('ego_racecar','opp_racecar','opp2_racecar','opp3_racecar')
SCAN = ('/scan','/opp_scan','/opp2_scan','/opp3_scan')
DRIVE = ('/drive','/opp_drive','/opp2_drive','/opp3_drive')
COLORS = ((.15,.45,1.),(1.,.45,.05),(.1,.8,.25),(.7,.2,.95))
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent


class Controller(SakhirGapController):
    def __init__(self, i, state, speed):
        self.index, self.state, self.cruise = i,state,speed
        self.scan_ready = False
        values = {'use_sim_time':True,'max_speed':float(speed),
                  'max_lateral_accel':5.0,'brake_accel':7.0,'drive_accel':5.0,
                  'lookahead_base':1.0,'lookahead_gain':.08,'bubble_radius':.30,
                  'gap_weight':3.0}
        remaps = ['--ros-args','-r',f'/scan:={SCAN[i]}','-r',f'/drive:={DRIVE[i]}',
                  '-r',f'/ego_racecar/odom:=/{NS[i]}/odom']
        super().__init__(f'four_car_controller_{i}',cli_args=remaps,
                         parameter_overrides=[Parameter(k,value=v) for k,v in values.items()],
                         use_global_arguments=False)

    def publish_drive(self, speed, steering):
        if not self.state.started or self.state.finished:
            speed,steering = 0.0,0.0
        elif self.state.phase == 'NORMAL':
            speed = self.state.speed_limit(self.index,speed,self.cruise)
        self.last_command_speed = float(speed)
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = NS[self.index]+'/base_link'
        msg.drive.speed, msg.drive.steering_angle = float(speed),float(steering)
        self.publisher.publish(msg)

    def scan_callback(self, msg):
        self.last_scan = time.monotonic()
        self.scan_ready = True
        if not self.state.started or self.state.finished:
            self.publish_drive(0.,0.)
            return
        if self.state.phase == 'NORMAL':
            super().scan_callback(msg)
            return
        pose = self.state.poses[self.index]
        initial = self.state.initial[self.index]
        dx,dy = pose[0]-initial[0],pose[1]-initial[1]
        lateral = -math.sin(HEADING)*dx+math.cos(HEADING)*dy
        error = wrap(HEADING-pose[2])
        if abs(lateral)>.30 or abs(error)>.28:
            self.state.fail('INITIAL_LANE_DEVIATION: '+NAMES[self.index])
            self.publish_drive(0.,0.)
            return
        target_speed = 3.5 if self.index == 0 else 1.0
        steering = float(np.clip(1.0*error-math.atan2(.65*lateral,target_speed+.5),-.12,.12))
        data = self.preprocess_scan(msg)
        if data is None:
            self.state.fail('INVALID_INITIAL_SCAN: '+NAMES[self.index])
            self.publish_drive(0.,0.)
            return
        _,_,px,py = data
        clearance = self.trajectory_clearance(steering,px,py,self.current_speed())
        if math.isnan(clearance) or clearance < 1.3:
            self.state.fail('INITIAL_PATH_BLOCKED: '+NAMES[self.index])
            self.publish_drive(0.,0.)
            return
        target_speed = min(target_speed,math.sqrt(8*max(clearance-.8,0.0)))
        self.last_steering = steering
        self.publish_drive(target_speed,steering)


class Experiment(Node):
    def __init__(self,args,state):
        super().__init__('four_car_bridge',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.args,self.state = args,state
        self.wall_origin = time.monotonic()
        self.commands = np.zeros((4,2))
        self.command_times = [0.0]*4
        self.controllers = []
        self.ready_announced = False
        self.last_sensor = 0.0
        self.last_status = 0.0
        self.printed_events = 0
        self.done_announced = False
        self.history = [[] for _ in range(4)]
        self.map_base = ROOT/('maps/Sakhir_map' if args.map=='clean' else 'maps/part2/final-run/Sakhir_obstacles')
        if not Path(str(self.map_base)+'.png').is_file():
            raise FileNotFoundError(self.map_base)
        self.run_dir = Path.home()/'f1tenth_runs'/'four_cars'/args.map/time.strftime('%Y%m%d_%H%M%S')
        self.run_dir.mkdir(parents=True,exist_ok=False)
        self.event_file = (self.run_dir/'events.jsonl').open('w',encoding='utf-8')
        self.outer = gym.make('f110_gym:f110-v0',map=str(self.map_base),map_ext='.png',
                              num_agents=4,lidar_dist=.275)
        self.engine = self.outer.unwrapped
        reset = self.engine.reset(np.array(state.initial))
        self.obs = reset[0] if isinstance(reset,tuple) else reset
        self.read_observation(0.0)
        if state.finished:
            raise RuntimeError(state.reason)
        latch = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_pubs = [self.create_publisher(LaserScan,t,sensor) for t in SCAN]
        self.odom_pubs = [self.create_publisher(Odometry,f'/{ns}/odom',5) for ns in NS]
        self.clock_pub = self.create_publisher(ClockMsg,'/clock',10)
        self.status_pub = self.create_publisher(String,'/four_car/status',latch)
        self.event_pub = self.create_publisher(String,'/four_car/events',20)
        self.pass_pub = self.create_publisher(Bool,'/four_car/all_passed',latch)
        self.pass_pub.publish(Bool(data=False))
        self.markers_pub = self.create_publisher(MarkerArray,'/four_car/markers',5)
        self.map_pub = self.create_publisher(OccupancyGrid,'/map',latch)
        self.tf = TransformBroadcaster(self)
        self.subscriptions_drive = [self.create_subscription(AckermannDriveStamped,topic,
                     lambda msg,i=i:self.receive_drive(i,msg),5) for i,topic in enumerate(DRIVE)]
        self.start_service = self.create_service(Trigger,'/four_car/start',self.start_request)
        self.publish_map()
        self.visuals = RaceVisuals(self)
        wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.tick_timer = self.create_timer(.01,self.tick,clock=wall_clock)
        self.get_logger().info(f'FOUR CARS READY | map={args.map} | reports={self.run_dir}')

    def receive_drive(self,i,msg):
        speed,steering = float(msg.drive.speed),float(msg.drive.steering_angle)
        if not math.isfinite(speed) or not math.isfinite(steering):
            self.state.fail('NONFINITE_COMMAND: '+NAMES[i])
            return
        self.commands[i] = [max(-.418,min(.418,steering)),max(0.,min(7.,speed))]
        self.command_times[i] = time.monotonic()

    def ready(self):
        return len(self.controllers)==4 and all(c.scan_ready for c in self.controllers) and all(time.monotonic()-t < .7 for t in self.command_times)

    def start_request(self,request,response):
        if not self.ready():
            response.success,response.message = False,'Controllers not ready; wait for CONTROLLERS_READY.'
        else:
            response.success = self.state.start()
            response.message = 'STARTED' if response.success else 'Already started or finished.'
        return response

    def read_observation(self,now):
        o = self.obs
        poses = [(float(o['poses_x'][i]),float(o['poses_y'][i]),float(o['poses_theta'][i])) for i in range(4)]
        speeds = [math.hypot(float(o['linear_vels_x'][i]),float(o['linear_vels_y'][i])) for i in range(4)]
        self.state.update(poses,speeds,o['collisions'],now,time.monotonic())

    def tick(self):
        now_wall = time.monotonic()
        if self.ready() and not self.ready_announced:
            self.ready_announced = True
            self.get_logger().info('CONTROLLERS_READY | start with /four_car/start')
        if self.args.auto_start and not self.state.started and self.ready():
            self.state.start()
        if self.state.started and not self.state.finished:
            if any(now_wall-t>.8 for t in self.command_times):
                self.state.fail('CONTROLLER_COMMAND_TIMEOUT')
            else:
                # The legacy Gym done flag is not a ten-lap race result.
                self.obs = self.engine.step(self.commands.copy())[0]
                self.read_observation(self.state.now+.01)
        stamp = Time(sec=int(self.state.now),nanosec=int((self.state.now%1)*1e9))
        self.clock_pub.publish(ClockMsg(clock=stamp))
        if now_wall-self.last_sensor >= 1.0/self.args.sensor_hz:
            self.publish_sensors(stamp)
            self.last_sensor = now_wall
        while self.printed_events < len(self.state.events):
            event = self.state.events[self.printed_events]
            self.printed_events += 1
            value = json.dumps(event)
            if event['event']=='LAP':
                self.visuals.reset_path(NAMES.index(event['car']))
            self.event_file.write(value+'\n')
            self.event_file.flush()
            self.event_pub.publish(String(data=value))
            self.get_logger().info(value)
            if event['event']=='ALL_THREE_PASSED':
                self.pass_pub.publish(Bool(data=True))
                self.get_logger().info('ALL_THREE_OVERTAKES_CONFIRMED - NORMAL FOLLOWING')
            self.save_report()
        if now_wall-self.last_status>=1.0:
            self.status_pub.publish(String(data=json.dumps(self.state.summary())))
            self.last_status = now_wall
        if now_wall-getattr(self,"last_visual",0.0)>=.05:
            self.publish_markers(stamp)
            self.last_visual=now_wall
        if self.state.finished and not self.done_announced:
            self.done_announced = True
            self.commands[:] = 0.0
            self.save_report()
            self.get_logger().info('RESULT: '+self.state.phase+' | '+self.state.reason)
            self.get_logger().info('Report: '+str(self.run_dir/'report.json'))
    def publish_sensors(self,stamp):
        transforms = []
        for i,ns in enumerate(NS):
            x,y,yaw = self.state.poses[i]
            scan = LaserScan()
            scan.header.stamp,scan.header.frame_id = stamp,ns+'/laser'
            scan.angle_min,scan.angle_max = -2.35,2.35
            count = len(self.obs['scans'][i])
            scan.angle_increment = 4.7/(count-1)
            scan.range_min,scan.range_max = 0.,30.
            scan.scan_time = 1.0/self.args.sensor_hz
            scan.ranges = np.asarray(self.obs['scans'][i],dtype=float).tolist()
            self.scan_pubs[i].publish(scan)
            odom = Odometry()
            odom.header.stamp,odom.header.frame_id = stamp,'map'
            odom.child_frame_id = ns+'/base_link'
            odom.pose.pose.position.x,odom.pose.pose.position.y = x,y
            odom.pose.pose.orientation.z,odom.pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
            odom.twist.twist.linear.x = float(self.obs['linear_vels_x'][i])
            odom.twist.twist.linear.y = float(self.obs['linear_vels_y'][i])
            odom.twist.twist.angular.z = float(self.obs['ang_vels_z'][i])
            self.odom_pubs[i].publish(odom)
            t = TransformStamped()
            t.header.stamp,t.header.frame_id,t.child_frame_id = stamp,'map',ns+'/base_link'
            t.transform.translation.x,t.transform.translation.y = x,y
            t.transform.rotation = odom.pose.pose.orientation
            transforms.append(t)
            t = TransformStamped()
            t.header.stamp,t.header.frame_id,t.child_frame_id = stamp,ns+'/base_link',ns+'/laser'
            t.transform.translation.x,t.transform.rotation.w = .275,1.
            transforms.append(t)
        self.visuals.append_wheel_transforms(transforms,stamp)
        self.tf.sendTransform(transforms)

    def publish_map(self):
        meta = yaml.safe_load(Path(str(self.map_base)+'.yaml').read_text())
        pixels = np.array(Image.open(str(self.map_base)+'.png').convert('L'),dtype=float)
        occupancy = pixels/255. if meta.get('negate',0) else 1.-pixels/255.
        data = np.full(pixels.shape,-1,dtype=np.int8)
        data[occupancy<float(meta['free_thresh'])] = 0
        data[occupancy>float(meta['occupied_thresh'])] = 100
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = float(meta['resolution'])
        msg.info.height,msg.info.width = pixels.shape
        msg.info.origin.position.x,msg.info.origin.position.y = map(float,meta['origin'][:2])
        angle = float(meta['origin'][2])
        msg.info.origin.orientation.z,msg.info.origin.orientation.w = math.sin(angle/2),math.cos(angle/2)
        msg.data = np.flipud(data).reshape(-1).tolist()
        self.map_pub.publish(msg)

    def publish_markers(self,stamp):
        self.visuals.draw(stamp)
    def save_report(self):
        report = self.state.summary()
        report.update({'map':self.args.map,'initial_poses':self.state.initial,
                       'lap_finish_reference':list(self.state.initial[0]),
                       'normal_speed_mps':self.args.speed,'sensor_hz':self.args.sensor_hz,
                       'wall_seconds':time.monotonic()-self.wall_origin,
                       'map_sha256':hashlib.sha256(Path(str(self.map_base)+'.png').read_bytes()).hexdigest(),
                       'base_controller_sha256':hashlib.sha256((HERE/'sakhir_four_gap.py').read_bytes()).hexdigest()})
        (self.run_dir/'report.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
        for name,counter in zip(NAMES,self.state.laps):
            with (self.run_dir/(name+'_laps.csv')).open('w',newline='') as handle:
                writer = csv.DictWriter(handle,fieldnames=['lap','simulation_seconds','wall_seconds'])
                writer.writeheader()
                writer.writerows(counter.laps)

    def close_experiment(self):
        if self.state.started and not self.state.finished:
            self.state.fail('INTERRUPTED')
        while self.printed_events < len(self.state.events):
            self.event_file.write(json.dumps(self.state.events[self.printed_events])+'\n')
            self.printed_events += 1
        self.save_report()
        self.event_file.close()
        self.visuals.close()
        self.outer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map',choices=['clean','obstacles'],required=True)
    parser.add_argument('--check-pass',action='store_true',help='Stop after pass plus two simulation seconds; not a ten-lap result.')
    parser.add_argument('--auto-start',action='store_true',help='For short checks only; full races wait for /four_car/start.')
    parser.add_argument('--rviz',action='store_true')
    parser.add_argument('--speed',type=float,default=3.0)
    parser.add_argument('--sensor-hz',type=float,default=20.0)
    args = parser.parse_args()
    if not (0 < args.speed <= 7 and 10 <= args.sensor_hz <= 40):
        parser.error('speed must be in (0,7]; sensor-hz in [10,40].')
    if args.auto_start and not args.check_pass:
        parser.error('Full races must be started manually after recording is ready.')
    rclpy.init(args=[])
    state = RaceState(check_pass=args.check_pass)
    executor = SingleThreadedExecutor()
    bridge,controllers,rviz = None,[],None
    try:
        bridge = Experiment(args,state)
        controllers = [Controller(i,state,args.speed) for i in range(4)]
        bridge.controllers = controllers
        executor.add_node(bridge)
        for node in controllers:
            executor.add_node(node)
        if args.rviz:
            rviz = subprocess.Popen(['rviz2','-d',str(HERE/'four_cars.rviz'),'--ros-args','-p','use_sim_time:=true'],
                                    stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        while rclpy.ok():
            executor.spin_once(timeout_sec=.05)
            if args.check_pass and state.finished:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if bridge:
            bridge.close_experiment()
            print('FINAL_RESULT:',state.phase,'|',state.reason,flush=True)
            print('Confirmed overtakes:',state.passed,flush=True)
            print('Lap counts:',[len(c.laps) for c in state.laps],flush=True)
            print('Report:',bridge.run_dir/'report.json',flush=True)
        for node in controllers:
            node.destroy_node()
        if bridge:
            bridge.destroy_node()
        executor.shutdown()
        if rviz and rviz.poll() is None:
            rviz.terminate()
        rclpy.try_shutdown()
    return 0 if state.phase in ('CHECK_PASS_OK','COMPLETE') else 1


if __name__=='__main__':
    raise SystemExit(main())
