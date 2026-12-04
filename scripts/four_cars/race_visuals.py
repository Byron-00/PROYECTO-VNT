"""Original F1TENTH robot models, tracking frames, finish line and lap trails."""
import math
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import yaml
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Point, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray

NAMES=('blue','orange','green','purple')
NS=('ego_racecar','opp_racecar','opp2_racecar','opp3_racecar')
COLORS=((.15,.45,1.),(1.,.45,.05),(.1,.8,.25),(.7,.2,.95))


class RaceVisuals:
    def __init__(self,bridge):
        self.bridge=bridge
        self.last_paths=0.0
        self.force_paths=True
        self.removed_boxes=False
        self.processes=[]
        self.logs=[]
        self.error_shown=False
        model_dir=bridge.run_dir/'models'
        model_dir.mkdir()
        template=Path.home()/'F1Tenth-Repository/src/f1tenth_gym_ros/launch/ego_racecar.xacro'
        if not template.is_file():
            template=Path(get_package_share_directory('f1tenth_gym_ros'))/'launch/ego_racecar.xacro'
        binary=Path(get_package_prefix('robot_state_publisher'))/'lib/robot_state_publisher/robot_state_publisher'
        ET.register_namespace('xacro','http://www.ros.org/wiki/xacro')
        try:
            for i,(ns,color) in enumerate(zip(NS,COLORS)):
                tree=ET.parse(template)
                prop=tree.getroot().find("{http://www.ros.org/wiki/xacro}property[@name='car_name']")
                if prop is None:
                    raise RuntimeError('Original Xacro has no car_name property: '+str(template))
                prop.set('value',ns)
                material=tree.getroot().find("material[@name='blue']/color")
                if material is None:
                    raise RuntimeError('Original Xacro blue material not found: '+str(template))
                material.set('rgba',' '.join(str(v) for v in (*color,1.)))
                path=model_dir/(ns+'.xacro')
                tree.write(path,encoding='unicode')
                urdf=xacro.process_file(str(path)).toxml()
                (model_dir/(ns+'.urdf')).write_text(urdf,encoding='utf-8')
                params=model_dir/(ns+'.yaml')
                params.write_text(yaml.safe_dump({'/**':{'ros__parameters':{
                    'robot_description':urdf,'use_sim_time':True}}},sort_keys=False))
                log=(model_dir/(ns+'.log')).open('w')
                self.logs.append(log)
                self.processes.append(subprocess.Popen([
                    str(binary),'--ros-args','--params-file',str(params),
                    '-r',f'__node:=four_model_{i}',
                    '-r',f'robot_description:=/four_car/robot_description_{i}'],
                    stdout=log,stderr=log))
        except Exception:
            self.close()
            raise

    def close(self):
        for process in self.processes:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        for log in self.logs:
            if not log.closed:
                log.close()

    def reset_path(self,i):
        self.bridge.history[i].clear()
        self.force_paths=True

    def append_wheel_transforms(self,transforms,stamp):
        for i,ns in enumerate(NS):
            try:
                angle=float(self.bridge.engine.sim.agents[i].state[2])
            except (AttributeError,IndexError):
                angle=float(self.bridge.commands[i,0])
            for side in ('left','right'):
                t=TransformStamped()
                t.header.stamp,t.header.frame_id=stamp,ns+'/front_'+side+'_hinge'
                t.child_frame_id=ns+'/front_'+side+'_wheel'
                t.transform.rotation.z,t.transform.rotation.w=math.sin(angle/2),math.cos(angle/2)
                transforms.append(t)

    def marker(self,stamp,namespace,ident,kind,color=(1.,1.,1.)):
        m=Marker()
        m.header.frame_id,m.header.stamp='map',stamp
        m.ns,m.id,m.type,m.action=namespace,ident,kind,Marker.ADD
        m.pose.orientation.w=1.
        m.color.r,m.color.g,m.color.b,m.color.a=*color,1.
        return m

    def draw(self,stamp):
        bridge,state=self.bridge,self.bridge.state
        if not self.error_shown and any(p.poll() is not None for p in self.processes):
            self.error_shown=True
            state.fail('ROBOT_MODEL_PROCESS_EXITED: inspect models/*.log in run directory')
            bridge.get_logger().error(state.reason)
        result=MarkerArray()
        if not self.removed_boxes:
            for i in range(4):
                m=self.marker(stamp,'cars',i,Marker.CUBE)
                m.action=Marker.DELETE
                result.markers.append(m)
            self.removed_boxes=True
        now=time.monotonic()
        draw_paths=self.force_paths or now-self.last_paths>=.5
        for i,((x,y,yaw),color) in enumerate(zip(state.poses,COLORS)):
            label=self.marker(stamp,'labels',i,Marker.TEXT_VIEW_FACING,color)
            label.pose.position.x,label.pose.position.y,label.pose.position.z=x,y,.65
            label.scale.z=.20
            label.text=f'{NAMES[i]} {len(state.laps[i].laps)}/10'
            result.markers.append(label)
            history=bridge.history[i]
            if not history or math.hypot(x-history[-1][0],y-history[-1][1])>.20:
                history.append((x,y))
                if len(history)>3000:
                    del history[:200]
            if draw_paths:
                line=self.marker(stamp,'paths',i,Marker.LINE_STRIP,color)
                line.scale.x=.04
                points=[Point(x=xx,y=yy,z=.015) for xx,yy in history]
                line.points=points if len(points)>=2 else points+points
                result.markers.append(line)
            label=self.marker(stamp,'scoreboard',i,Marker.TEXT_VIEW_FACING,color)
            label.pose.position.x,label.pose.position.y,label.pose.position.z=-22.,25.-4.*i,.2
            label.scale.z=1.6
            label.text=f'{NAMES[i].upper()}  {len(state.laps[i].laps)}/10  {state.speeds[i]:.1f} m/s'
            result.markers.append(label)
        label=self.marker(stamp,'scoreboard',4,Marker.TEXT_VIEW_FACING)
        label.pose.position.x,label.pose.position.y,label.pose.position.z=-22.,37.,.2
        label.scale.z=1.6
        label.text=f'{bridge.args.map.upper()}\n{state.phase}\nPASSES {sum(state.passed)}/3\nSIM {state.now:.1f} s'
        result.markers.append(label)
        if draw_paths:
            x,y,h=state.initial[0]
            fx,fy=math.cos(h),math.sin(h)
            nx,ny=-fy,fx
            # The visual line and all four LapCounters use the same along-track origin.
            cx,cy=x+.45*nx,y+.45*ny
            for row in range(2):
                for col in range(12):
                    shade=(.05,.05,.05) if (row+col)%2 else (1.,1.,1.)
                    m=self.marker(stamp,'finish',row*12+col,Marker.CUBE,shade)
                    along=(row-.5)*.20
                    across=(col-5.5)*.20
                    m.pose.position.x=cx+along*fx+across*nx
                    m.pose.position.y=cy+along*fy+across*ny
                    m.pose.position.z=.018
                    m.pose.orientation.z,m.pose.orientation.w=math.sin(h/2),math.cos(h/2)
                    m.scale.x,m.scale.y,m.scale.z=.20,.20,.02
                    result.markers.append(m)
            label=self.marker(stamp,'finish',24,Marker.TEXT_VIEW_FACING,(.15,.15,.15))
            label.pose.position.x,label.pose.position.y,label.pose.position.z=cx,cy,1.1
            label.scale.z=.4
            label.text='START / FINISH'
            result.markers.append(label)
            self.last_paths,self.force_paths=now,False
        bridge.markers_pub.publish(result)
