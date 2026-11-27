"""Speed envelope on the already collision-checked Twist.

Every output is one nonnegative scalar times the checked target. Never hold
an earlier moving command through a safety STOP or delay a requested slowdown.
Time is simulation time; extra wall-clock callbacks cannot accelerate the robot.

While translating, cap speed growth along the requested planar direction.
Small changes of vy or yaw must not restart the forward-speed ramp. Per-axis
steering smoothing belongs upstream of Collision Monitor. Rotation in place
has a separate angular-speed ramp. This is not a bound on every component of
the acceleration vector during arbitrary direction changes.
"""
import math


class SafeAccelerationRamp:
    def __init__(self,accel=(.15,.10,.40),max_dt=.1):
        if len(accel)!=3 or not all(math.isfinite(x) and x>0 for x in accel):
            raise ValueError('three finite positive acceleration limits required')
        if not math.isfinite(max_dt) or max_dt<=0:raise ValueError('positive max_dt required')
        self.accel=tuple(accel);self.max_dt=max_dt
        self.previous=(0.,0.,0.);self.last_time=None

    def step(self,now,target,enabled=True):
        if len(target)!=3 or not all(math.isfinite(x) for x in target):enabled=False
        if not math.isfinite(now):
            self.previous=(0.,0.,0.);self.last_time=None;return self.previous
        dt=0. if self.last_time is None else now-self.last_time
        self.last_time=now
        if not enabled or dt<0 or not any(abs(x)>1e-9 for x in target):
            self.previous=(0.,0.,0.);return self.previous
        dt=min(dt,self.max_dt)
        speed=math.hypot(target[0],target[1])
        if speed>1e-9:
            ux,uy=target[0]/speed,target[1]/speed
            # Credit only existing movement along the NEW requested direction.
            # An actual reversal cannot inherit the previous forward speed.
            available=max(0.,self.previous[0]*ux+self.previous[1]*uy)
            directional_accel=min(accel/abs(component)
                                  for accel,component in zip(self.accel[:2],(ux,uy))
                                  if abs(component)>1e-9)
            gain=min(1.,(available+directional_accel*dt)/speed)
        else:
            angular=target[2]
            available=abs(self.previous[2]) if angular*self.previous[2]>0 else 0.
            gain=min(1.,(available+self.accel[2]*dt)/abs(angular))
        self.previous=tuple(x*max(0.,gain) for x in target)
        return self.previous
