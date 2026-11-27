"""Adaptive lateral separation, renewed as independently checked short leases."""
import math
import time
import uuid
from .geometry import wrap
from .egress_runtime import check_scene
from .egress_geometry import rectangle_distance


def prove_lateral_route(scene,origin,sign,distance,authorized=None):
    if sign not in (-1,1) or not .025<=distance<=2*scene['half'][1]+.001:
        return False,'invalid_lateral_route',None
    count=math.ceil(distance/.09);step=distance/count
    if step<.025:return False,'release_remainder_too_small',None
    c,s=math.cos(origin[2]),math.sin(origin[2]);baseline=authorized
    for i in range(count):
        pose=(origin[0]-s*sign*step*i,origin[1]+c*sign*step*i,origin[2])
        check={**scene,'pose':pose}
        ok,why,auth=check_scene(check,pose,(0.,sign*step),baseline,
                              require_overlap=False,lateral_release=True)
        if not ok:return False,why,None
        if baseline is None:baseline=auth
    end=(origin[0]-s*sign*distance,origin[1]+c*sign*distance,origin[2])
    for name,radius in (('sensors',0.),('map',scene['grid'].res/math.sqrt(2.))):
        if len(baseline[name]) and (rectangle_distance(baseline[name],end,scene['half'])-radius<.005).any():
            return False,'full_width_does_not_clear_initial_overlap',None
    return True,'lateral_width_sweep_clear',baseline


def lateral_release_choices(scene,origin,memory=None,now=0.,max_distance=None):
    """Shortest fully proved separation, up to one body width.

    A 1m corridor need not contain a 53cm lateral displacement. Keep the
    same body, overlap and stopping-room checks for every candidate length.
    """
    maximum=2*scene['half'][1];choices=[];rejected=[]
    if max_distance is not None:
        if not math.isfinite(max_distance) or max_distance<.025:return [],[{'reason':'invalid_release_limit'}]
        maximum=min(maximum,max_distance)
    distances=sorted({min(maximum,d) for d in (.05,.075,.10,.15,.20,.25,.35,.45,maximum)})
    for name,sign in (('left',1),('right',-1)):
        if memory is not None and memory.cooling_down(name,origin,now):
            rejected.append({'direction':name,'reason':'ineffective_direction_cooldown'});continue
        for distance in distances:
            ok,why,auth=prove_lateral_route(scene,origin,sign,distance)
            if not ok:
                rejected.append({'direction':name,'distance_m':distance,'reason':why});continue
            penalty=memory.penalty(name,origin,now) if memory is not None else 0.
            choices.append({'direction':name,'sign':sign,'distance_m':distance,
                            'penalty':penalty,'authorized':auth})
            break
    return sorted(choices,key=lambda x:(int(x['penalty']>=.30),x['distance_m'],x['penalty'],x['direction'])),rejected


class LateralRelease:
    async def recover_lateral_release(self,goal,mission_start,target):
        self.lateral_release_started=False
        if (goal.is_cancel_requested or not self.recovery_warranted() or
            self.late_request_pending or (self.nav_pending_result is not None and not self.nav_pending_result.done())):return False
        scene,why=self.detour_scene()
        if scene is None:self.report('lateral_release_refused',reason=why);return False
        origin=scene['pose']
        choices,rejected=lateral_release_choices(scene,origin,getattr(self,'retreat_memory',None),self.now(),
            max_distance=getattr(self,'lateral_release_limit_m',None))
        if not choices:
            self.report('lateral_release_refused',reason='no_checked_lateral_separation',rejections=rejected);return False
        selected=choices[0];direction=selected['direction'];sign=selected['sign']
        distance=selected['distance_m'];authorized=selected['authorized']
        # Direction is fixed for this episode; never alternate left/right while moving.
        self.last_recovery_direction=direction;self.lateral_release_started=True
        self.lateral_release_active=True;self.lateral_release_status={}
        transform=scene['map_from_odom'];half=scene['half'];start=self.now();wall=time.monotonic();last_sim=start
        c,s=math.cos(origin[2]),math.sin(origin[2]);progress=0.;reason='running';success=False
        try:
            while True:
                now=self.now();scene,why=self.detour_scene()
                if now>last_sim:last_sim=now;wall=time.monotonic()
                if goal.is_cancel_requested:reason='canceled';break
                if now<start:reason='clock_reset';break
                if now-start>25. or now-mission_start>=self.timeout:reason='time_limit';break
                if now>=getattr(self,'recovery_deadline',float('inf')):reason='leg_deadline';break
                if time.monotonic()-wall>5.:reason='clock_stalled';break
                if scene is None:reason=why;break
                p=scene['pose'];offset=(p[0]-origin[0],p[1]-origin[1])
                progress=sign*(-s*offset[0]+c*offset[1]);cross=abs(c*offset[0]+s*offset[1])
                if progress<-.01 or progress>distance+.02 or cross>.025 or abs(wrap(p[2]-origin[2]))>.03:
                    reason='lateral_episode_deviation';break
                if (scene['half']!=half or math.dist(scene['map_from_odom'][:2],transform[:2])>.03
                    or abs(wrap(scene['map_from_odom'][2]-transform[2]))>.03):reason='map_or_body_changed';break
                self.lateral_release_status={'direction':direction,'target_distance_m':distance,'progress_m':progress}
                if distance-progress<=.01:success=True;reason='separation_reached';break
                remaining=distance-progress
                if remaining>=.025:
                    ok,why,_=prove_lateral_route(scene,p,sign,remaining,authorized)
                    if not ok:reason=why;break
                # Divide the remainder evenly: avoid an uncommandable last <2.5cm lease.
                chunk=remaining/math.ceil(remaining/.09)
                if chunk<.025:reason='release_remainder_too_small';break
                if not await self.lateral_lease(goal,mission_start,p,(0.,sign*chunk),authorized,transform,half):
                    reason=self.lateral_release_status.get('reason','lease_failed');break
        finally:
            self.lateral_release_active=False;self.set_motion(False)
        self.report('lateral_release_complete' if success else 'lateral_release_failed',reason=reason,
                    direction=direction,target_distance_m=distance,progress_m=progress)
        return success

    async def lateral_lease(self,goal,mission_start,origin,delta,authorized,transform,half):
        self.egress_id=uuid.uuid4().hex;self.egress_sequence=0;self.egress_cancel_sequence=None;self.egress_status=None
        self.late_request_pending=True;self.set_motion(True,'recovery_exit');self.send_egress(True,origin,delta)
        start=self.now();wall=time.monotonic();last_sim=start;last_wall=wall;accepted=False;reason='running'
        self.report('lateral_release',**self.lateral_release_status)
        try:
            while True:
                now=self.now();scene,why=self.detour_scene();status=self.egress_status
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if status and status.get('accepted') is True and not accepted:
                    accepted=True;self.recovery_count+=1;self.recovery_consecutive+=1
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now-start>=4. or now-mission_start>=self.timeout:reason='time_limit'
                elif now>=getattr(self,'recovery_deadline',float('inf')):reason='leg_deadline'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif scene is None:reason=why
                elif (scene['half']!=half or math.dist(scene['map_from_odom'][:2],transform[:2])>.03
                    or abs(wrap(scene['map_from_odom'][2]-transform[2]))>.03):reason='map_or_body_changed'
                else:
                    ok,why,_=check_scene(scene,origin,delta,authorized,require_overlap=False,lateral_release=True)
                    if not ok:reason=why
                    elif status and status.get('reason')=='exit_distance_reached':reason='distance_reached'
                    elif status and now-start>.5 and status.get('accepted') is not True:reason='guard_refused:'+str(status.get('reason'))
                    elif not status and time.monotonic()-wall>1.:reason='guard_status_missing'
                if reason!='running':break
                self.send_egress(True,origin,delta);await self.sleep(.05)
        finally:
            self.egress_cancel_sequence=self.egress_sequence+1
            self.send_egress(False,origin,delta);self.set_motion(False)
            deadline=time.monotonic()+2.
            while self.late_request_pending and time.monotonic()<deadline:await self.sleep(.05)
            if self.late_request_pending:raise RuntimeError('Lateral release stop not acknowledged; new motion blocked')
        self.lateral_release_status['reason']=reason
        return accepted and reason=='distance_reached' and not goal.is_cancel_requested
