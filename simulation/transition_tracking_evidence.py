"""Post-stop real-controller regression oracle. Never reads an active bag."""
import argparse,array,bisect,collections,copy,ctypes,json,math,os,sqlite3,subprocess,xml.etree.ElementTree as ET
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def motionless_evidence(rows,physical):
 return bool(rows and physical) and all(abs(r['linear_speed'])<=.002 and abs(r['yaw_speed'])<=.002 for r in rows) and all(r['speed_m_s']<=.002 and abs(r['yaw_speed_rad_s'])<=.002 for r in physical)
def stopping_evidence_errors(rows,physical,begin,end,trigger,post_stop):
 """Reject truncated/sparse tails; absence of later moving samples is no proof."""
 errors=[]
 if not post_stop:errors.append('missing post_stop marker')
 if end-trigger<1.:errors.append('insufficient post-trigger stopping coverage')
 for name,samples,linear,angular in [('odometry',rows,'linear_speed','yaw_speed'),('physical',physical,'speed_m_s','yaw_speed_rad_s')]:
  stamps=[r['stamp'] for r in samples]
  if not stamps or stamps[0]>begin+.1 or stamps[-1]<end-.1 or any(b-a>.100001 or b<=a for a,b in zip(stamps,stamps[1:])):
   errors.append(name+' trajectory coverage gap')
  tail=[r for r in samples if r['stamp']>=end-1.]
  if not tail or tail[0]['stamp']>end-.9 or any(abs(r[linear])>.002 or abs(r[angular])>.002 for r in tail):
   errors.append(name+' lacks one-second stationary tail')
 return errors
def terminal_evidence_errors(result,terminal,matching,rejections):
 errors=[]
 if result.get('error'):errors.append('harness error')
 if result.get('negative_before_motion'):
  if result.get('preflight_accepted'):errors.append('negative preflight accepted')
  return errors
 if not matching or terminal is None:return errors+['no matching controller terminal result']
 negative=result.get('negative_command_test',False)
 expected=6 if negative else 5 if result.get('cancelled') else 4
 expected_code=104 if negative else 0 # FollowPath NO_VALID_CONTROL
 details=terminal['details'];code=details.get('result',{}).get('error_code')
 if details['status']!=expected or code!=expected_code:errors.append('unexpected controller terminal status/error')
 if result.get('status',details['status'])!=details['status'] or result.get('error_code',code)!=code:errors.append('inconsistent controller terminal evidence')
 if negative and not rejections:errors.append('no command-rejection evidence')
 return errors
def audit(run):
 from rclpy.serialization import deserialize_message
 from rosidl_runtime_py.utilities import get_message
 from tf2_ros import Buffer
 from rclpy.time import Time
 from rclpy.duration import Duration
 from carehome_navigation.mission_node import grid_from_message
 from carehome_navigation.selection import master_grid
 run=Path(run).resolve();result=json.loads((run/'result.json').read_text());assert result['bag_exit']==0,'recorder did not stop cleanly'
 pid=int((run/'recorder-pid').read_text());proc=Path('/proc')/str(pid)/'cmdline'
 if proc.exists():assert str(run/'bag').encode() not in proc.read_bytes(),'active recording: analysis forbidden'
 library=run/'sweep-audit.so'
 subprocess.run(['c++','-shared','-fPIC','-O2','-std=c++17','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/transition_tracking_audit.cpp'),'-o',str(library)],check=True)
 lib=ctypes.CDLL(str(library));lib.add_grid.argtypes=[ctypes.c_int,ctypes.c_int,*([ctypes.c_double]*4),ctypes.POINTER(ctypes.c_int8)];lib.add_grid.restype=ctypes.c_int;lib.swept_radius.argtypes=[ctypes.c_int,*([ctypes.c_double]*4)];lib.swept_radius.restype=ctypes.c_double
 def register(g):
  data=array.array('b',g.data);buffer=(ctypes.c_int8*len(data)).from_buffer(data)
  return lib.add_grid(g.width,g.height,g.resolution,*g.origin,buffer)
 topics_data=collections.defaultdict(list);integrity=[];counts={}
 names={'/tf','/tf_static','/odom','/map','/simulation/ground_truth','/mission/path_validation_costmap','/mission/preflight_costmap','/global_costmap/costmap_raw','/global_costmap/costmap_raw_updates','/transition_controller/costmap','/mission/path_validation','/transition_controller/events','/transition_tracking/events','/cmd_vel','/cmd_vel_nav','/cmd_vel_smoothed','/follow_path/_action/status'}
 with sqlite3.connect('file:'+str(next((run/'bag').glob('*.db3')))+'?mode=ro',uri=True) as db:
  integrity=[r[0] for r in db.execute('pragma integrity_check')]
  counts={n:c for n,c in db.execute('select name,count(messages.id) from topics left join messages on topics.id=messages.topic_id group by topics.id')}
  types={i:(n,get_message(t)) for i,n,t in db.execute('select id,name,type from topics') if n in names}
  for ident,t,tid,raw in db.execute('select id,timestamp,topic_id,data from messages where topic_id in ('+','.join(map(str,types))+') order by timestamp,id'):
   n,cls=types[tid];topics_data[n].append((ident,t/1e9,deserialize_message(raw,cls)))
 events=[{'stamp':t,**json.loads(m.data)} for _,t,m in topics_data['/transition_tracking/events']]
 start=next(e for e in events if e['event']=='controlled_request') if any(e['event']=='controlled_request' for e in events) else next((e for e in events if e['event']=='initial'),None)
 assert start,'no test input reached; setup failure is not navigation evidence'
 begin=start['ros_s'];end=next((e['ros_s'] for e in events if e['event']=='post_stop'),max(t for _,t,m in topics_data['/odom']))
 tf={k:Buffer(cache_time=Duration(seconds=300)) for k in ('first','last')};seen=set();revisions=0
 for n in ('/tf_static','/tf','/simulation/ground_truth'):
  for _,received,m in topics_data[n]:
   for tr in m.transforms:
    if n=='/simulation/ground_truth':continue
    key=(tr.header.frame_id,tr.child_frame_id,tr.header.stamp.sec,tr.header.stamp.nanosec)
    if n=='/tf_static':
     for buffer in tf.values():buffer.set_transform_static(tr,'recorded')
    else:
     tf['last'].set_transform(tr,'recorded')
     if key not in seen:tf['first'].set_transform(tr,'recorded');seen.add(key)
     else:revisions+=1
 maps=[(t,register(grid_from_message(m))) for _,t,m in topics_data['/map']]
 full=[]
 for n in ('/mission/path_validation_costmap','/mission/preflight_costmap','/transition_controller/costmap'):
  full.extend((ident,t,m) for ident,t,m in topics_data[n])
 # Reconstruct incremental global publications in their publisher order.
 current=None
 raw=sorted([(i,t,'full',m) for i,t,m in topics_data['/global_costmap/costmap_raw']]+[(i,t,'update',m) for i,t,m in topics_data['/global_costmap/costmap_raw_updates']],key=lambda r:(r[1],r[0]))
 for ident,t,kind,m in raw:
  if kind=='full':current=copy.deepcopy(m)
  elif current is not None:
   for y in range(m.size_y):
    for x in range(m.size_x):current.data[(m.y+y)*current.metadata.size_x+m.x+x]=m.data[y*m.size_x+x]
   current.header=m.header
  if current is not None:full.append((ident,t,copy.deepcopy(current)))
 full.sort(key=lambda r:(r[1],r[0]));masters=[(t,register(master_grid(m))) for _,t,m in full]
 mt=[t for t,i in maps];ct=[t for t,i in masters];traces={};errors=[]
 for version,buffer in tf.items():
  rows=[];previous=None
  for _,received,m in topics_data['/odom']:
   t=m.header.stamp.sec+m.header.stamp.nanosec/1e9
   if not begin<=t<=end:continue
   try:
    tr=buffer.lookup_transform('map','base_footprint',Time(seconds=t));p=(tr.transform.translation.x,tr.transform.translation.y)
   except Exception as exc:errors.append({'stamp':t,'version':version,'error':str(exc)});continue
   point=previous[1] if previous else p
   gi=bisect.bisect_right(mt,received)-1;ci=bisect.bisect_right(ct,received)-1
   if min(gi,ci)<0:raise RuntimeError('missing contemporaneous recorded grids')
   # Test whole odometry-to-odometry swept segments, using both grids at each
   # end so an intervening grid change cannot be hidden by choosing one side.
   grids=[maps[gi][1],masters[ci][1]]
   if previous:grids+=previous[2]
   # Bound curvature between20ms odometry samples by the unchanged configured
   # command limits (0.18m/s,0.6rad/s), in addition to exact straight sweeps.
   dt=t-previous[0] if previous else 0.;chord_allowance=.18*.6*dt*dt/8.
   clearance=max(0.,min(lib.swept_radius(g,*point,*p) for g in grids)-chord_allowance)
   rows.append({'stamp':t,'position_map':p,'swept_clearance_m':clearance,'linear_speed':m.twist.twist.linear.x,'yaw_speed':m.twist.twist.angular.z})
   previous=(t,p,[maps[gi][1],masters[ci][1]])
  traces[version]=rows
 # Complement the live-grid result with a frozen pre-motion comparison. This
 # separates tracking toward already-recorded evidence from later grid changes;
 # it is offline diagnosis, never a navigation input or replacement safety test.
 initial_g=bisect.bisect_right(mt,begin)-1;initial_c=bisect.bisect_right(ct,begin)-1
 frozen_min=float('inf')
 if min(initial_g,initial_c)>=0:
  for rows in traces.values():
   previous=None
   for row in rows:
    p=row['position_map'];a=previous if previous else p
    frozen_min=min(frozen_min,*(lib.swept_radius(g,*a,*p) for g in (maps[initial_g][1],masters[initial_c][1])))
    previous=p
 first_stop=next((json.loads(m.data) for _,t,m in topics_data['/mission/path_validation'] if t>=begin and not json.loads(m.data)['accepted']),None)
 cancellation=next((e for e in events if e['event']=='cancellation_requested'),None)
 terminal=next((e for e in events if e['event']=='matching_terminal_result'),None)
 controller_rejections=[json.loads(m.data) for _,t,m in topics_data['/transition_controller/events'] if t>=begin and not json.loads(m.data)['accepted']]
 stop_time=cancellation['ros_s'] if cancellation else first_stop['stamp'] if first_stop else controller_rejections[0]['stamp'] if controller_rejections else terminal['ros_s'] if terminal else begin
 commands={n:[(t,m.linear.x,m.angular.z) for _,t,m in topics_data[n] if begin<=t<=end] for n in ['/cmd_vel_nav','/cmd_vel_smoothed','/cmd_vel']}
 moving=[r for r in traces['last'] if r['stamp']>=stop_time and (abs(r['linear_speed'])>.002 or abs(r['yaw_speed'])>.002)]
 zero=next((t for t,v,w in commands['/cmd_vel'] if t>=stop_time and abs(v)<1e-6 and abs(w)<1e-6),None)
 minimum=min([r['swept_clearance_m'] for rs in traces.values() for r in rs]+[float('inf')]);sample=min([r for rs in traces.values() for r in rs],key=lambda r:r['swept_clearance_m'],default=None)
 all_states=[(t,s) for _,t,m in topics_data['/follow_path/_action/status'] for s in m.status_list]
 matching=bool(terminal and any(bytes(s.goal_info.goal_id.uuid)==bytes(terminal['details']['uuid']) and s.status==terminal['details']['status'] for t,s in all_states))
 blockers=[]
 if not all(s=='ok' for s in integrity):blockers.append('recording integrity')
 for name in ['/scan','/map','/tf','/tf_static','/odom','/cmd_vel_nav','/cmd_vel_smoothed','/cmd_vel']:
  if not counts.get(name):blockers.append('missing '+name)
 if errors:blockers.append('missing TF interpolation')
 negative=result.get('negative_before_motion',False) or result.get('negative_command_test',False)
 no_motion=not any(abs(v)>1e-5 or abs(w)>1e-5 for route in commands.values() for t,v,w in route)
 blockers+=terminal_evidence_errors(result,terminal,matching,controller_rejections)
 # Independent true swept-centre distance to the physical test obstacle. This
 # oracle runs only after recording stops; its values never enter navigation.
 physical=[];counter=ET.parse(run/'counter.sdf').getroot().find('model') if (run/'counter.sdf').exists() else None
 if counter is not None:
  origin=list(map(float,counter.findtext('pose').split()));size=list(map(float,counter.findtext('link/collision/geometry/box/size').split()));c,s=math.cos(origin[5]),math.sin(origin[5]);hx,hy=size[0]/2,size[1]/2
  def local(x,y):return (c*(x-origin[0])+s*(y-origin[1]),-s*(x-origin[0])+c*(y-origin[1]))
  def point_box(q):return math.hypot(max(-hx-q[0],0,q[0]-hx),max(-hy-q[1],0,q[1]-hy))
  def segment_box(a,b):
   dx,dy=b[0]-a[0],b[1]-a[1];lo,hi=0.,1.
   for p,v,h in [(a[0],dx,hx),(a[1],dy,hy)]:
    if abs(v)<1e-15:
     if abs(p)>h:lo,hi=1.,0.;break
    else:
     u,w=(-h-p)/v,(h-p)/v;lo=max(lo,min(u,w));hi=min(hi,max(u,w))
   if lo<=hi:return 0.
   best=min(point_box(a),point_box(b));den=dx*dx+dy*dy
   for x,y in [(-hx,-hy),(-hx,hy),(hx,-hy),(hx,hy)]:
    f=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/den)) if den else 0.;best=min(best,math.hypot(a[0]+f*dx-x,a[1]+f*dy-y))
   return best
  previous=None
  for _,received,msg in topics_data['/simulation/ground_truth']:
   for tr in msg.transforms:
    t=tr.header.stamp.sec+tr.header.stamp.nanosec/1e9
    if tr.child_frame_id!='carehome_robot' or not begin<=t<=end:continue
    q=local(tr.transform.translation.x,tr.transform.translation.y);clear=segment_box(previous[1] if previous else q,q);dt=t-previous[0] if previous else 0.
    clear=max(0.,clear-.18*.6*dt*dt/8.);speed=math.dist(q,previous[1])/dt if previous and dt>0 else 0.
    rotation=tr.transform.rotation;yaw=2*math.atan2(rotation.z,rotation.w)
    yaw_speed=math.remainder(yaw-previous[2],2*math.pi)/dt if previous and dt>0 else 0.
    physical.append({'stamp':t,'clearance_m':clear,'speed_m_s':speed,'yaw_speed_rad_s':yaw_speed});previous=(t,q,yaw)
 physical_moving=[r for r in physical if r['stamp']>=stop_time and (r['speed_m_s']>.002 or abs(r['yaw_speed_rad_s'])>.002)]
 physical_min=min([r['clearance_m'] for r in physical]+[float('inf')])
 if not physical:blockers.append('missing offline physical trajectory')
 if negative:no_motion=no_motion and motionless_evidence(traces['last'],physical)
 if physical_min<.22:blockers.append('offline physical swept clearance below0.22m')
 blockers+=stopping_evidence_errors(traces['last'],physical,begin,end,stop_time,any(e['event']=='post_stop' for e in events))
 if moving and moving[-1]['stamp']-stop_time>1.:blockers.append('odometry stopping exceeds1s stopping budget')
 if physical_moving and physical_moving[-1]['stamp']-stop_time>1.:blockers.append('physical stopping exceeds1s stopping budget')
 report={'scope':'stopped real Gazebo/controller recording, not mock navigation','begin':begin,'end':end,'result':result,'recording_integrity':integrity,'recorded_topic_counts':counts,'tf_evaluation':'first and last recorded same-stamp variants; conservative worst swept result','repeated_transform_messages':revisions,'interpolation_errors':errors,'minimum_executed_clearance_m':minimum,'minimum_sample':sample,'clearance_requirement_m':.22,'safe_execution':minimum>=.22,'matching_controller_terminal':matching,'terminal':terminal,'stop_trigger_s':stop_time,'final_zero_command_s':zero,'command_stop_latency_s':zero-stop_time if zero else None,'last_moving_odom_s':moving[-1]['stamp'] if moving else None,'motion_stop_latency_s':max(0.,moving[-1]['stamp']-stop_time) if moving else 0.,'negative_no_motion':no_motion,'first_guard_rejection':first_stop,'controller_rejection_reasons':dict(collections.Counter(r['reason'] for r in controller_rejections)),'offline_physical_minimum_centre_clearance_m':physical_min,'offline_physical_body_gap_lower_bound_m':physical_min-.13,'offline_physical_stop_latency_s':max(0.,physical_moving[-1]['stamp']-stop_time) if physical_moving else 0.,'evidence_blockers':blockers,'passed':not blockers and (no_motion if negative else minimum>=.22)}
 report['frozen_pre_motion_grids_minimum_clearance_m']=frozen_min
 report['frozen_pre_motion_grid_receipt_times_s']=[mt[initial_g],ct[initial_c]] if min(initial_g,initial_c)>=0 else None
 (run/'swept-execution-audit.json').write_text(json.dumps(report,indent=2)+'\n');(run/'executed-trajectory.json').write_text(json.dumps(traces,indent=2)+'\n');return report
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('run');a=p.parse_args();r=audit(a.run);print(json.dumps({k:v for k,v in r.items() if k not in ['recorded_topic_counts','interpolation_errors']},indent=2));raise SystemExit(0 if r['passed'] else 1)
