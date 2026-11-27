"""Own, renew and stop a guard-verified receding-only recovery lease."""
import json
import math
import time
import uuid
from .egress_runtime import live_scene,check_scene
from .fuzzy_recovery import clearance_features,rank_fuzzy
from .stall_recovery import acceptable_escape_cost


def separation_preference(item):
    """Prefer real clearance gain and avoid repeating an ineffective direction."""
    return (int(item.get('repeat_penalty',0.)>=.30),
            -min(.1,item['clearance_gain_m']),-min(.1,item['end_clearance_m']),
            item['distance_m'],-item.get('selection_score',item.get('fuzzy_score',0.)))


class EgressMission:
    def init_egress_mission(self):
        from std_msgs.msg import String
        self.egress_enabled=bool(self.declare_parameter('egress_enabled',True).value)
        self.unchecked_reverse_on_stall=bool(self.declare_parameter('unchecked_reverse_on_stall',False).value)
        self.unchecked_reverse_active=False
        self.fuzzy_recovery=bool(self.declare_parameter('fuzzy_recovery',True).value)
        self.recovery_selection={}
        self.egress_action_started=False;self.egress_id=None;self.egress_sequence=0
        self.egress_status=None;self.egress_cancel_sequence=None;self.egress_block_stamp=-1.
        self.egress_request_pub=self.create_publisher(String,'/t5/escape_request',10)
        self.create_subscription(String,'/t5/escape_status',self.on_egress_status,10)

    def on_egress_status(self,msg):
        try:
            data=json.loads(msg.data)
            stamp=data['stamp_sim_s']
            if not isinstance(stamp,(int,float)) or not math.isfinite(stamp) or not -.05<=self.now()-stamp<=.3:return
            blocked=data.get('native_stop_stamp_sim_s')
            if isinstance(blocked,(int,float)) and math.isfinite(blocked):self.egress_block_stamp=blocked
            if data.get('lease_id')!=self.egress_id or self.egress_id is None:return
            self.egress_status=data
            if (self.egress_cancel_sequence is not None and data.get('request_seq',-1)>=self.egress_cancel_sequence
                and data.get('terminal') is True and data.get('stopped') is True):
                self.late_request_pending=False
        except (ValueError,TypeError,KeyError):pass

    def send_egress(self,active,origin,delta):
        from std_msgs.msg import String
        self.egress_sequence+=1
        self.egress_request_pub.publish(String(data=json.dumps({'lease_id':self.egress_id,'sequence':self.egress_sequence,
            'stamp_sim_s':self.now(),'active':active,'origin':list(origin),'delta':list(delta),
            **({'lateral_release':True} if getattr(self,'lateral_release_active',False) else {}),
            **({'unchecked_reverse':True} if getattr(self,'unchecked_reverse_active',False) else {})})))
        return self.egress_sequence

    async def recover_egress(self,goal,mission_start,target):
        self.egress_action_started=False;self.recovery_selection={}
        if not self.egress_enabled or goal.is_cancel_requested:return False
        if getattr(self,'retreat_on_stall',False):
            if not self.recovery_warranted():return False
        elif getattr(self,'egress_block_stamp',-1.)<0 or not -.05<=self.now()-self.egress_block_stamp<=15.:return False
        scene,reason=live_scene(self)
        if scene is None:
            self.report('recovery_exit_refused',reason=reason);return False
        origin=scene['pose'];choices=[];rejections=[]
        strict=getattr(self,'recovery_only_when_stuck',False)
        if strict and self.escape_costmap_problem() is not None:
            self.report('recovery_exit_refused',reason=self.escape_costmap_problem());return False
        tx,ty,angle=scene['map_from_odom'];c,s=math.cos(angle),math.sin(angle)
        dx=target.pose.position.x-tx;dy=target.pose.position.y-ty
        target_xy=(c*dx+s*dy,-s*dx+c*dy)
        before=math.dist(origin[:2],target_xy)
        # Prefer a true separation, not a turn while already touching a margin.
        c,s=math.cos(origin[2]),math.sin(origin[2])
        for direction,ux,uy in (('left',0.,1.),('right',0.,-1.),('backward',-1.,0.)):
            if hasattr(self,'retreat_memory') and self.retreat_memory.cooling_down(direction,origin,self.now()):
                rejections.append({'direction':direction,'reason':'ineffective_direction_cooldown'});continue
            for distance in ((.05,.075,.10) if strict else (.10,.075,.05)):
                delta=(ux*distance,uy*distance);ok,why,_=check_scene(scene,origin,delta)
                if not ok:
                    rejections.append({'direction':direction,'distance_m':distance,'reason':why});continue
                end=(origin[0]+c*delta[0]-s*delta[1],origin[1]+s*delta[0]+c*delta[1])
                gain=before-math.dist(end,target_xy)
                separation,room=clearance_features(scene,origin,delta)
                if strict:
                    mc,ms=math.cos(angle),math.sin(angle)
                    start_map=(tx+mc*origin[0]-ms*origin[1],ty+ms*origin[0]+mc*origin[1])
                    end_map=(tx+mc*end[0]-ms*end[1],ty+ms*end[0]+mc*end[1])
                    ok,why=acceptable_escape_cost(self.escape_costmap,scene,start_map,end_map,separation,room)
                    if not ok:
                        rejections.append({'direction':direction,'distance_m':distance,'reason':why});continue
                choices.append({'valid':True,'direction':direction,'delta':delta,'distance_m':distance,
                    'goal_gain_m':gain,'clearance_gain_m':separation,'end_clearance_m':room,
                    'tried':'exit_'+direction in self.recovery_tried});break
        if not choices:
            self.recovery_selection={'method':'checked_retreat','rejections':rejections}
            self.report('recovery_exit_refused',reason='no_receding_known_free_translation',rejections=rejections);return False
        if getattr(self,'fuzzy_recovery',True):
            ranked=rank_fuzzy(choices)
            if not ranked:self.report('recovery_exit_refused',reason='invalid_fuzzy_inputs');return False
            if hasattr(self,'retreat_memory'):
                for item in ranked:
                    item['repeat_penalty']=self.retreat_memory.penalty(item['direction'],origin,self.now())
                    item['selection_score']=item['fuzzy_score']-item['repeat_penalty']
                ranked.sort(key=lambda item:item['selection_score'],reverse=True)
            if strict:ranked.sort(key=separation_preference)
            selected=ranked[0]
            self.recovery_selection={'method':'sugeno_preferences','selected':selected['direction'],'candidates':ranked}
        else:
            selected=(min(choices,key=separation_preference) if strict else
                      max(choices,key=lambda x:x['goal_gain_m']+.1*x['distance_m']))
            self.recovery_selection={'method':'goal_gain','selected':selected['direction'],'candidates':choices}
        direction=selected['direction'];delta=selected['delta'];distance=math.hypot(*delta)
        self.last_recovery_direction=direction
        if strict:
            mc,ms=math.cos(angle),math.sin(angle);bc,bs=math.cos(origin[2]),math.sin(origin[2])
            endpoint=(origin[0]+bc*delta[0]-bs*delta[1],origin[1]+bs*delta[0]+bc*delta[1])
            start_map=(tx+mc*origin[0]-ms*origin[1],ty+ms*origin[0]+mc*origin[1])
            end_map=(tx+mc*endpoint[0]-ms*endpoint[1],ty+ms*endpoint[0]+mc*endpoint[1])
            initial_cost=self.escape_costmap.at_map(start_map,scene)
        self.egress_id=uuid.uuid4().hex;self.egress_sequence=0;self.egress_cancel_sequence=None;self.egress_status=None
        self.egress_action_started=True;self.late_request_pending=True
        self.set_motion(True,'recovery_exit');self.send_egress(True,origin,delta)
        start=self.now();wall_start=time.monotonic();last_sim=start;last_wall=time.monotonic();accepted=False;reason='running'
        self.report('recovery_exit',direction=direction,distance_m=distance,speed_limit_mps=.05,
                    recovery_selection=self.recovery_selection)
        try:
            while True:
                now=self.now();p=self.pose('odom')
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                status=self.egress_status
                cost_problem=None
                if strict:
                    cost_problem=self.escape_costmap_problem()
                    if not cost_problem:
                        cost=self.escape_costmap.at_map(end_map,scene)
                        if cost is None or cost>=99:cost_problem='escape_endpoint_became_blocked'
                        elif cost>initial_cost or (initial_cost>=10 and cost>=initial_cost):cost_problem='escape_endpoint_cost_no_longer_lower'
                if status and status.get('accepted') is True and not accepted:
                    accepted=True;self.recovery_count+=1;self.recovery_consecutive+=1
                    self.recovery_tried.add('exit_'+direction)
                if goal.is_cancel_requested:reason='canceled'
                elif cost_problem:reason=cost_problem
                elif now<start:reason='clock_reset'
                elif now-start>=4.:reason='time_limit'
                elif now-mission_start>=self.timeout:reason='mission_timeout'
                elif time.monotonic()-last_wall>=5.:reason='clock_stalled'
                elif p is None:reason='odom_tf_missing'
                elif status and status.get('reason')=='exit_distance_reached':reason='distance_reached'
                elif status and now-start>.5 and status.get('accepted') is not True:reason='guard_refused:'+str(status.get('reason'))
                elif not status and time.monotonic()-wall_start>1.:reason='guard_status_missing'
                if reason!='running':break
                self.send_egress(True,origin,delta)
                await self.sleep(.05)
        finally:
            self.egress_cancel_sequence=self.egress_sequence+1
            self.send_egress(False,origin,delta);self.set_motion(False)
            deadline=time.monotonic()+2.
            while self.late_request_pending and time.monotonic()<deadline:await self.sleep(.05)
            if self.late_request_pending:raise RuntimeError('Recovery exit stop was not acknowledged; movement disabled, new goals blocked')
        p=self.pose('odom');c,s=math.cos(origin[2]),math.sin(origin[2])
        ux=(c*delta[0]-s*delta[1])/distance;uy=(s*delta[0]+c*delta[1])/distance
        progress=(p[0]-origin[0])*ux+(p[1]-origin[1])*uy if p else 0.
        ok=(accepted and reason=='distance_reached' and progress>=distance-.02 and not goal.is_cancel_requested)
        self.report('recovery_exit_complete' if ok else 'recovery_exit_failed',reason=reason,
            direction=direction,progress_m=progress)
        return ok

    async def run_unchecked_reverse(self,goal,mission_start):
        """User-requested 2s return along recorded odometry, without obstacle admission."""
        if not getattr(self,'unchecked_reverse_on_stall',False) or not getattr(self,'confirmed_stall',False):return False
        await self.stop_carried_navigation();self.set_motion(False)
        if (goal.is_cancel_requested or self.now()-mission_start>=self.timeout or self.late_request_pending
            or (self.nav_pending_result is not None and not self.nav_pending_result.done())):return False
        self.egress_id=uuid.uuid4().hex;self.egress_sequence=0;self.egress_cancel_sequence=None;self.egress_status=None
        self.unchecked_reverse_active=True;self.egress_action_started=True;self.late_request_pending=True
        self.recovery_audit=[]
        origin=(0.,0.,0.);delta=(-.1,0.)  # Format token only: distance is not a stop criterion.
        self.recovery_episode_attempts+=1
        start=self.now();wall=time.monotonic();last_sim=start;last_wall=wall
        accepted=False;reason='running'
        self.set_motion(True,'recovery_exit');self.send_egress(True,origin,delta)
        self.report('unchecked_reverse',direction='recorded_trail',duration_sim_s=2.,speed_mps=.1,obstacle_checks=False)
        try:
            while True:
                now=self.now();status=self.egress_status
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if status and status.get('accepted') is True and not accepted:
                    accepted=True;self.recovery_count+=1;self.recovery_consecutive+=1
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now-mission_start>=self.timeout:reason='mission_timeout'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif status and status.get('reason')=='unchecked_reverse_duration_reached':reason='duration_reached'
                elif now-start>3.5:reason='guard_duration_timeout'
                elif status and now-start>.5 and status.get('accepted') is not True:reason='guard_refused:'+str(status.get('reason'))
                elif not status and time.monotonic()-wall>1.:reason='guard_status_missing'
                if reason!='running':break
                self.send_egress(True,origin,delta);await self.sleep(.05)
        finally:
            self.egress_cancel_sequence=self.egress_sequence+1
            self.send_egress(False,origin,delta);self.set_motion(False)
            deadline=time.monotonic()+2.
            while self.late_request_pending and time.monotonic()<deadline:await self.sleep(.05)
            self.unchecked_reverse_active=False
            if self.late_request_pending:raise RuntimeError('Unchecked reverse STOP not acknowledged; new movement blocked')
        complete=accepted and reason=='duration_reached' and not goal.is_cancel_requested
        if complete:
            self.consume_stall();self.post_reverse_alignment_pending=True
        self.recovery_audit=[{'stage':'unchecked_reverse','success':complete,'reason':reason,'obstacle_checks':False}]
        self.report('unchecked_reverse_complete' if complete else 'unchecked_reverse_failed',reason=reason,
            admitted=accepted,direction='recorded_trail',reselect_waypoint=True,obstacle_checks=False)
        return complete
