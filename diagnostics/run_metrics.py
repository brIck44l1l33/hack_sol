"""Pure observation accounting; ground truth is read only by the external probe."""
import math

class RunMetrics:
    def __init__(self):
        self.busy=None;self.first_clock=None;self.last_clock=None;self.started=None;self.terminal=None
        self.profile=None;self.goal=None;self.previous_motion=None;self.still_since=None
        self.stop_count=0;self.stop_counted=False;self.moved=False;self.min_clearance=None
        self.clearance_samples=0;self.contact_messages=0;self.side_contact_samples=0;self.contact_topics=set()
        self.stationary_observed=0.
    def status(self,value,stamp):
        if stamp is None:return
        busy=bool(value.get('busy'));state=value.get('state')
        # A complete run requires observing idle -> busy, not attaching halfway.
        if busy and self.busy is False and self.started is None:self.started=stamp
        if state in ('succeeded','aborted','canceled') and self.terminal is None:
            self.terminal={'state':state,'stamp_sim_s':stamp,'reason':value.get('reason')}
        self.busy=busy;self.profile=value.get('controller_profile',self.profile)
        self.goal=value.get('final_goal',self.goal)
    def clock(self,stamp):
        if self.first_clock is None:self.first_clock=stamp
        self.last_clock=stamp
    def motion(self,stamp,x,y,angle):
        current=(stamp,x,y,angle);old=self.previous_motion;self.previous_motion=current
        if old is None or stamp<=old[0] or not self.busy:return
        dt=stamp-old[0]
        if dt>.3:return  # A missing ground-truth stream is not a stop.
        v=math.hypot(x-old[1],y-old[2])/dt
        w=abs(math.atan2(math.sin(angle-old[3]),math.cos(angle-old[3])))/dt
        if v<.02 and w<.04:self.stationary_observed+=dt
        if v>=.02 or w>=.04:
            self.moved=True;self.still_since=None;self.stop_counted=False
        elif self.moved:
            if self.still_since is None:self.still_since=old[0]
            if stamp-self.still_since>=.5 and not self.stop_counted:
                self.stop_count+=1;self.stop_counted=True
    def clearance(self,value):
        if math.isfinite(value) and value>=0 and self.busy:
            self.clearance_samples+=1
            self.min_clearance=value if self.min_clearance is None else min(self.min_clearance,value)
    def contacts(self,topic,normals):
        self.contact_topics.add(topic);self.contact_messages+=1
        if self.busy:self.side_contact_samples+=sum(abs(z)<.5 for x,y,z in normals)
    def result(self):
        complete=self.started is not None and self.terminal is not None
        return {'controller_profile':self.profile,'final_goal':self.goal,'full_mission_observed':complete,
            'start_sim_s':self.started,'terminal':self.terminal,
            'mission_elapsed_sim_s':self.terminal['stamp_sim_s']-self.started if complete else None,
            'observed_sim_s':None if self.first_clock is None else self.last_clock-self.first_clock,
            'physical_stops_over_0_5_sim_s':self.stop_count,
            'stationary_observed_sim_s':self.stationary_observed,
            'stop_definition':'ground-truth speed <0.02 m/s and yaw <0.04 rad/s after first motion, while busy',
            'min_sampled_scan_to_padded_rectangle_m':self.min_clearance,
            'clearance_samples':self.clearance_samples,
            'clearance_note':'2D lidar samples at sensor stamp, rectangular StopZone; not full 3D minimum clearance',
            'foot_side_contact_samples':self.side_contact_samples if self.contact_messages else None,
            'foot_contact_topics_observed':sorted(self.contact_topics),
            'whole_robot_collision_count':None,
            'contact_note':'foot sensors only; whole-body contacts are not observable from these topics'}
