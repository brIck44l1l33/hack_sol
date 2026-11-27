"""Reachable frontier approaches in known free space; no simulator-private data."""
import heapq
import math
import numpy as np
from scipy import ndimage
from .frontier_ranking import FrontierRanking,free_line


def temporary_frontier_retry(grid, robot, goal, excluded, now, ranking=None):
    """Earliest retry time when cooldowns hide otherwise reachable approaches.

    Keep permanent visited-viewpoint exclusions. Only retry if removing active
    TEMPORARY exclusions really produces a reachable candidate. Returning None
    means no evidence that waiting for a cooldown can restore an approach.
    """
    temporary = [(xy, until) for xy, until in excluded
                 if math.isfinite(until) and until > now]
    if not temporary:
        return None
    permanent = [xy for xy, until in excluded if not math.isfinite(until)]
    candidates = grid.candidates(robot, goal, permanent,**({'ranking':ranking,'limit':None} if ranking is not None else {}))
    retry_times = [until for item in candidates for xy, until in temporary
                   if math.dist(item['xy'], xy) < .55]
    return min(retry_times) if retry_times else None


class FrontierMap:
    def __init__(self, msg, clearance=0.34):
        self.res=float(msg.info.resolution)
        self.grid=np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
        self.origin=(msg.info.origin.position.x,msg.info.origin.position.y)
        q=msg.info.origin.orientation
        self.angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.c,self.s=math.cos(self.angle),math.sin(self.angle)
        # Padding makes the outer edge of a growing map unknown, not traversable.
        free=(self.grid>=0)&(self.grid<25)
        padded=np.pad(free,1,constant_values=False)
        self.clearance=ndimage.distance_transform_edt(padded)[1:-1,1:-1]*self.res
        self.safe=free&(self.clearance>=clearance)
        self.unknown=self.grid<0
        self.frontier=free&ndimage.binary_dilation(self.unknown)

    def cell(self, xy):
        x,y=xy[0]-self.origin[0],xy[1]-self.origin[1]
        return int(math.floor((-self.s*x+self.c*y)/self.res)),int(math.floor((self.c*x+self.s*y)/self.res))

    def world(self, cell):
        y,x=cell;u,v=(x+.5)*self.res,(y+.5)*self.res
        return self.origin[0]+self.c*u-self.s*v,self.origin[1]+self.s*u+self.c*v

    def in_bounds(self,p):
        return 0<=p[0]<self.grid.shape[0] and 0<=p[1]<self.grid.shape[1]

    def reachable_costs(self,robot):
        start=self.cell(robot)
        self.reachable_reason='reachable'
        if not self.in_bounds(start):
            self.reachable_reason='start_outside_map';return {}
        if getattr(self,'_reachable_start',None)==start:return self._reachable_costs
        safe=self.safe.copy()
        if not safe[start]:
            # Permit a tiny localization/grid-boundary discrepancy, never an occupied start.
            if self.grid[start]<0 or self.grid[start]>=25:
                self.reachable_reason='start_unknown' if self.grid[start]<0 else 'start_occupied';return {}
            near=ndimage.binary_dilation(safe,iterations=max(1,int(.10/self.res)))
            if not near[start]:
                self.reachable_reason='start_clearance_too_low';return {}
            safe[start]=True
        costs={start:0.};queue=[(0.,start)]
        moves=((1,0,1.),(-1,0,1.),(0,1,1.),(0,-1,1.),(1,1,1.414),(-1,1,1.414),(1,-1,1.414),(-1,-1,1.414))
        while queue:
            distance,p=heapq.heappop(queue)
            if distance!=costs[p]:continue
            for dy,dx,length in moves:
                n=(p[0]+dy,p[1]+dx)
                if not self.in_bounds(n) or not safe[n]:continue
                if dy and dx and (not safe[p[0]+dy,p[1]] or not safe[p[0],p[1]+dx]):continue
                d=distance+length*self.res
                if d<costs.get(n,float('inf')):costs[n]=d;heapq.heappush(queue,(d,n))
        self._reachable_start=start;self._reachable_costs=costs
        return costs

    def route_distance(self,robot,goal):
        return self.reachable_costs(robot).get(self.cell(goal))

    def route_to(self,robot,goal):
        """Read-only guidance route over known free cells, never a drive command."""
        costs=self.reachable_costs(robot);current=self.cell(goal);start=self.cell(robot)
        if current not in costs:return []
        cells=[current]
        for _ in range(len(costs)):
            if current==start:
                return [tuple(robot),*[self.world(c) for c in reversed(cells[:-1])]]
            choices=[]
            for dy,dx in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
                other=(current[0]+dy,current[1]+dx)
                if other not in costs or costs[other]>=costs[current]-1e-9:continue
                if dy and dx and (not self.safe[current[0]+dy,current[1]] or not self.safe[current[0],current[1]+dx]):continue
                step=self.res*(1.414 if dy and dx else 1.)
                if abs(costs[other]+step-costs[current])<1e-6:choices.append(other)
            if not choices:return []
            current=min(choices,key=lambda p:(costs[p],p));cells.append(current)
        return []

    def candidates(self, robot, goal, excluded=(), limit=8, ranking=None,heading=None):
        ranking=ranking if ranking is not None else FrontierRanking()
        costs=self.reachable_costs(robot)
        start=self.cell(robot)
        diagnostic={'reachable_reason':self.reachable_reason,'reachable_cells':len(costs),
            'start_cell':list(start),'start_occupancy':int(self.grid[start]) if self.in_bounds(start) else None,
            'start_clearance_m':float(self.clearance[start]) if self.in_bounds(start) else None,
            'start_safe':bool(self.safe[start]) if self.in_bounds(start) else False,
            'frontier_cells':int(np.count_nonzero(self.frontier)),'frontier_groups':0,
            'small_groups':0,'representatives':0,'no_geometric_approach':0,
            'approaches_too_close':0,'approaches_excluded':0,'approaches_blocked_view':0,
            'ranking_rejections':{},'eligible_representatives':0,'candidates_chosen':0}
        self.candidate_diagnostics=diagnostic
        if not costs:return []
        labels,count=ndimage.label(self.frontier,structure=np.ones((3,3)))
        diagnostic['frontier_groups']=int(count)
        objects=ndimage.find_objects(labels)
        result=[]
        for label in range(1,count+1):
            region=objects[label-1]
            if region is None:continue
            ys,xs=np.where(labels[region]==label)
            if len(ys)*self.res<.20:
                diagnostic['small_groups']+=1;continue
            ys=ys+region[0].start;xs=xs+region[1].start
            # Several representatives keep large connected frontiers from collapsing to one midpoint.
            ids=np.linspace(0,len(ys)-1,min(12,len(ys)),dtype=int)
            for index in ids:
                diagnostic['representatives']+=1
                target=np.array([ys[index],xs[index]])
                radius=max(1,int(.65/self.res));approaches=[]
                for yy in range(max(0,target[0]-radius),min(self.grid.shape[0],target[0]+radius+1),2):
                    for xx in range(max(0,target[1]-radius),min(self.grid.shape[1],target[1]+radius+1),2):
                        p=(yy,xx)
                        if p not in costs:continue
                        separation=np.linalg.norm(np.array(p)-target)*self.res
                        if separation>.65:continue
                        xy=self.world(p)
                        if math.dist(xy,robot)<.30:
                            diagnostic['approaches_too_close']+=1;continue
                        if any(math.dist(xy,v)<.55 for v in excluded):
                            diagnostic['approaches_excluded']+=1;continue
                        if not free_line(self,xy,self.world(target)):
                            diagnostic['approaches_blocked_view']+=1;continue
                        score=costs[p]+.25*math.dist(xy,goal)-.35*min(2.,len(ys)*self.res)+separation
                        approaches.append((score,p))
                if not approaches:diagnostic['no_geometric_approach']+=1
                # A cheap geometric winner may see too little unknown space.
                # Reject that viewpoint, not the entire reachable frontier.
                # Keep all information and collision thresholds unchanged.
                for score,p in sorted(approaches):
                    xy=self.world(p);tx,ty=self.world(target)
                    item=ranking.assess(self,{'xy':xy,'yaw':math.atan2(ty-xy[1],tx-xy[0]),'score':score,
                                   'distance':costs[p],'frontier':(tx,ty)},robot,goal)
                    if item is not None:
                        result.append(item)
                        break
                    reason=getattr(ranking,'last_rejection_reason',None) or 'unspecified'
                    rejections=diagnostic['ranking_rejections']
                    rejections[reason]=rejections.get(reason,0)+1
        diagnostic['eligible_representatives']=len(result)
        if heading is not None:
            from .front_heading import departure_preference
            for item in result:
                tier,error=departure_preference(self.route_to(robot,item['xy']),(*robot,heading))
                item.update(departure_tier=tier,departure_error_rad=error)
        chosen=[]
        for item in sorted(result,key=lambda a:((a['priority_tier'],a.get('departure_tier',0),a['score'],a['xy']))):
            if all(math.dist(item['xy'],x['xy'])>.6 for x in chosen):chosen.append(item)
            if limit is not None and len(chosen)>=limit:break
        diagnostic['candidates_chosen']=len(chosen)
        return chosen
