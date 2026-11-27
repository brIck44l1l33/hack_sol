"""Bounded timestamp-preserving pending messages; independent of ROS."""
import math


class PendingTF:
    def __init__(self,max_age,limit=16):
        self.max_age=max_age;self.limit=limit;self.items=[];self.expired=0;self.overflow=0

    def prune(self,now):
        kept=[(t,m) for t,m in self.items if -.05-1e-9<=now-t<=self.max_age+1e-9]
        self.expired+=len(self.items)-len(kept);self.items=kept

    def add(self,stamp,msg,now):
        if not math.isfinite(stamp):return
        self.prune(now)
        if not -.05-1e-9<=now-stamp<=self.max_age+1e-9:return
        self.items=[(t,m) for t,m in self.items if abs(t-stamp)>1e-9]
        self.items.append((stamp,msg));self.items.sort(key=lambda x:x[0])
        if len(self.items)>self.limit:
            # Retain the oldest (soon transformable) plus recent samples.
            # Dropping the oldest every time would recreate starvation.
            count=len(self.items)-self.limit;del self.items[1:1+count];self.overflow+=count

    def accepted(self,stamp):
        self.items=[(t,m) for t,m in self.items if t>stamp+1e-9]

    def retry_batch(self,now):
        self.prune(now)
        # Oldest first guarantees a chance even while new packets keep coming.
        return [m for _,m in self.items[:6]]

    @property
    def latest(self):return self.items[-1][1] if self.items else None
