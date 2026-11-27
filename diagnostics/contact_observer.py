"""Optional passive contact reader in a NEW temporary container, never in T5."""
import inspect
import json
import math
import subprocess
import uuid
from urllib.parse import unquote,urlparse


class ContactHistory:
    def __init__(self):
        self.messages={};self.pairs={};self.events=[];self.dropped_pairs=0;self.dropped_events=0

    def receive(self,topic,stamp,frame,states):
        self.messages[topic]=self.messages.get(topic,0)+1
        for state in states:
            names=(state['collision1'],state['collision2']);key=(topic,*names)
            floor=any(any(part in ('ground_plane','floor') for part in name.split('::')) for name in names)
            entry=self.pairs.get(key)
            if entry is None:
                if len(self.pairs)>=64:self.dropped_pairs+=1;continue
                entry={'topic':topic,'collision1':names[0],'collision2':names[1],
                    'surface_class':'floor_name_heuristic' if floor else 'other_or_unclassified',
                    'first_sim_s':stamp,'last_sim_s':stamp,'samples':0,'max_force_n':None,'last_event':-1.}
                self.pairs[key]=entry
            entry['last_sim_s']=stamp;entry['samples']+=1
            force=state.get('force_n')
            if isinstance(force,(float,int)) and math.isfinite(force):entry['max_force_n']=max(entry['max_force_n'] or 0.,force)
            if not floor and stamp-entry['last_event']>=.1:
                self.events.append({'topic':topic,'stamp_sim_s':stamp,'frame':frame,**state})
                entry['last_event']=stamp
                if len(self.events)>200:self.events.pop(0);self.dropped_events+=1

    def result(self):
        return {'state':'observing' if self.messages else 'no_contact_messages',
            'messages_by_topic':self.messages,
            'collision_pairs':[{k:v for k,v in item.items() if k!='last_event'} for item in self.pairs.values()],
            'other_or_unclassified_contact_events':self.events,'dropped_pairs':self.dropped_pairs,
            'dropped_events':self.dropped_events,'whole_robot_collision_count':None,
            'note':'Foot-sensor observations only. Names distinguish floor heuristically; other/unclassified is not automatically a T5 violation. Missing messages are not zero collisions.'}


CONTACT_SCRIPT=r'''
import time,signal
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from gazebo_msgs.msg import ContactsState
stopping=False
def stop_observation(*a):
    global stopping
    stopping=True
signal.signal(signal.SIGUSR1,stop_observation)
rclpy.init();node=Node('t5_external_contact_observer');history=ContactHistory();subs=[]
for foot in ('FL','FR','RL','RR'):
    topic='/go1_contacts/'+foot
    def capture(msg,topic=topic):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;states=[]
        for state in msg.states:
            force=state.total_wrench.force
            states.append({'collision1':state.collision1_name,'collision2':state.collision2_name,
                'force_n':math.sqrt(force.x**2+force.y**2+force.z**2),
                'positions':[[p.x,p.y,p.z] for p in state.contact_positions[:3]],
                'normals':[[n.x,n.y,n.z] for n in state.contact_normals[:3]]})
        history.receive(topic,stamp,msg.header.frame_id,states)
    subs.append(node.create_subscription(ContactsState,topic,capture,qos_profile_sensor_data))
deadline=time.monotonic()+OBSERVE_SECONDS
while not stopping and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
result=history.result()
result['publishers']={topic:[x.node_namespace.rstrip('/')+'/'+x.node_name for x in node.get_publishers_info_by_topic(topic)]
    for topic in ('/go1_contacts/FL','/go1_contacts/FR','/go1_contacts/RL','/go1_contacts/RR')}
print(json.dumps(result,ensure_ascii=False,allow_nan=False))
node.destroy_node();rclpy.shutdown()
'''


def container_command(console,simulator,seconds,name):
    env=dict(x.split('=',1) for x in console['Config'].get('Env',[]) if '=' in x)
    domain=env.get('ROS_DOMAIN_ID','')
    if not domain.isdigit() or not 0<=int(domain)<=232:raise ValueError('invalid observer ROS_DOMAIN_ID')
    uri=env.get('CYCLONEDDS_URI','')
    if uri.startswith('file://'):
        path=unquote(urlparse(uri).path)
        uri=subprocess.check_output(['docker','exec','--user','ros',console['Id'],'python3','-c',
            'from pathlib import Path; import sys; print(Path(sys.argv[1]).read_text())',path],text=True).strip()
    network='host' if console['HostConfig'].get('NetworkMode')=='host' else 'container:'+console['Id']
    command=['docker','run','--rm','-i','--init','--name',name,'--pull','never',
        '--label','go1.t5contact.owner='+name,'--network',network,'--user','ros','--entrypoint','/bin/bash']
    for key,value in {'ROS_DOMAIN_ID':domain,'RMW_IMPLEMENTATION':env.get('RMW_IMPLEMENTATION','rmw_cyclonedds_cpp'),
            'ROS_LOCALHOST_ONLY':env.get('ROS_LOCALHOST_ONLY','0'),'CYCLONEDDS_URI':uri,'ROS_LOG_DIR':'/tmp/t5-contact-logs'}.items():
        command+=['--env',key+'='+value]
    command += [simulator['Image'],'-c','source /opt/ros/humble/setup.bash; exec python3 -']
    script='import json, math\n'+inspect.getsource(ContactHistory)+'\n'+CONTACT_SCRIPT.replace('OBSERVE_SECONDS',repr(float(seconds)))
    return command,script


class ContactObserver:
    def __init__(self,console,simulator,seconds):
        self.name='go1-t5-contact-'+uuid.uuid4().hex[:12];self.process=None
        command,script=container_command(console,simulator,seconds,self.name)
        try:
            self.process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            self.process.stdin.write(script);self.process.stdin.close();self.process.stdin=None
        except BaseException:
            self.close();raise

    def finish(self):
        try:
            if self.owned():
                subprocess.run(['docker','kill','--signal','SIGUSR1',self.name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            stdout,stderr=self.process.communicate(timeout=8.)
            if self.process.returncode:return {'state':'reader_failed','error':stderr[-2000:]}
            return json.loads(stdout)
        except (subprocess.TimeoutExpired,ValueError) as error:
            return {'state':'reader_failed','error':str(error)}

    def owned(self):
        try:
            data=json.loads(subprocess.check_output(['docker','inspect','--type','container',self.name],stderr=subprocess.DEVNULL,text=True))[0]
            return (data['Config'].get('Labels') or {}).get('go1.t5contact.owner')==self.name
        except (subprocess.SubprocessError,ValueError,KeyError):return False

    def close(self):
        if self.owned():subprocess.run(['docker','rm','-f',self.name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try:self.process.communicate(timeout=3.)
            except subprocess.TimeoutExpired:self.process.kill();self.process.communicate()
