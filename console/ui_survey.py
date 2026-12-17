import os,math,time,csv,sys
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data as qos
from route import route
if os.environ.get("SUPPLEMENT"):
    from extra import route
assert os.environ['GZ_PARTITION'].startswith('maze_lab_')
rclpy.init()
n=rclpy.create_node('maze_survey')
p=n.create_publisher(TwistStamped,'/diffdrive_controller/cmd_vel',10)
def cmd(v=0.,w=0.):
    m=TwistStamped(); m.header.stamp=n.get_clock().now().to_msg()
    m.twist.linear.x=float(v); m.twist.angular.z=float(w); p.publish(m)
data={}
for key,topic,typ in [('truth','/sim_ground_truth_pose',Odometry),('odom','/odom',Odometry),('scan','/scan',LaserScan)]:
    n.create_subscription(typ,topic,lambda m,k=key:data.update({k:m}),qos)
def pose(k):
    m=data[k].pose.pose; q=m.orientation
    return m.position.x,m.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
from pathlib import Path
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
import json
folder=Path(sys.argv[1])
def update_map(grid):
    info=grid.info
    # ROS occupancy bytes are bottom-up. Keep the map and metadata atomic.
    header=json.dumps([info.width,info.height,info.resolution,info.origin.position.x,info.origin.position.y])
    tmp=folder/'live.tmp'
    tmp.write_bytes(header.encode()+bytes([10])+grid.data.tobytes())
    tmp.replace(folder/'live.grid')
n.create_subscription(OccupancyGrid,'/map',update_map,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
start=time.monotonic(); last=0; i=1; since=None
f=open(sys.argv[1]+'/survey.csv','w',buffering=1)
out=csv.writer(f);out.writerow('t,target,x,y,yaw,ox,oy,oyaw,scan_min,v,w'.split(','))
try:
    while rclpy.ok():
        rclpy.spin_once(n,timeout_sec=.1)
        t=n.get_clock().now().nanoseconds*1e-9
        if time.monotonic()-start>240: raise TimeoutError(list(data))
        if len(data)<3 or t-last<.06:continue
        last=t; x,y,yaw=pose('truth'); ox,oy,oa=pose('odom')
        if since is None: since=t; print('initial',t,x,y,yaw,ox,oy,oa)
        if (folder/'save').exists():break
        if t-since<2:continue
        a,b=route[i]; d=math.hypot(a-x,b-y)
        if d<.14:
            print('reached',i,round(t,2),round(x,2),round(y,2));i+=1; start=time.monotonic()
            if i==len(route):break
            continue
        e=math.remainder(math.atan2(b-y,a-x)-yaw,2*math.pi)
        v=min(.42,1.5*d)*max(0,1-abs(e)/.65)
        w=max(-1.,min(1.,3*e))
        scan=data['scan']; low=min((r for r in scan.ranges if r>0),default=99.)
        if t-scan.header.stamp.sec-scan.header.stamp.nanosec*1e-9>.8:v=w=0
        out.writerow((round(t,3),i,x,y,yaw,ox,oy,oa,low,v,w));cmd(v,w)
        if abs(v)+abs(w)>0 and len(data)==3 and t-since<4:start=time.monotonic()
finally:
    cmd();n.destroy_node();rclpy.shutdown()
