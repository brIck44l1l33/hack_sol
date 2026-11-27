"""Deterministic visible-unknown ranking and memory of completed viewpoints."""
import math
import copy


def information_as_preference(ranking):
    """In balanced discovery, keep visible frontiers even with little new gain.

    Visibility, significant unknown-patch and obstacle checks stay in assess().
    A copy prevents discovery from mutating another consumer's policy/memory.
    """
    if getattr(ranking,'strict',True):return ranking
    out=copy.copy(ranking);out.reject_low_information=False
    return out


def line_cells(grid,a,b):
    steps=max(1,math.ceil(math.dist(a,b)/(grid.res/3.)))
    previous=None
    for i in range(steps+1):
        f=i/steps;cell=grid.cell((a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])))
        if cell!=previous:yield cell;previous=cell


def free_line(grid,a,b):
    previous=None
    for cell in line_cells(grid,a,b):
        if not grid.in_bounds(cell) or not 0<=grid.grid[cell]<25:return False
        if previous is not None and cell[0]!=previous[0] and cell[1]!=previous[1]:
            if not (0<=grid.grid[previous[0],cell[1]]<25 and 0<=grid.grid[cell[0],previous[1]]<25):return False
        previous=cell
    return True


class FrontierRanking:
    def __init__(self,view_range=2.5,view_fov=2.1,min_new_boundary=.15,information_weight=2.,goal_weight=.6,backtrack_penalty=1.5,strict=True,min_unknown_area=0.,reject_low_information=False):
        values=(view_range,view_fov,min_new_boundary,information_weight,goal_weight,backtrack_penalty)
        if not all(math.isfinite(v) and v>0 for v in values):raise ValueError('invalid frontier ranking parameters')
        if not .5<=view_range<=5. or not .5<=view_fov<=math.pi or not .05<=min_new_boundary<=.5:raise ValueError('invalid frontier view geometry')
        self.view_range=view_range;self.view_fov=view_fov;self.min_new_boundary=min_new_boundary
        self.information_weight=information_weight;self.goal_weight=goal_weight;self.backtrack_penalty=backtrack_penalty
        if not math.isfinite(min_unknown_area) or not 0<=min_unknown_area<=1.:raise ValueError('invalid unknown patch area')
        self.min_unknown_area=min_unknown_area;self.reject_low_information=reject_low_information
        self.visits=[];self.view_visits=[];self.strict=strict

    def visible_unknown(self,grid,xy,angle):
        cells=set()
        # Count first unknown cells, not the huge unseen area BEHIND a wall.
        for i in range(65):
            theta=angle+self.view_fov*(i/64.-.5)
            end=(xy[0]+self.view_range*math.cos(theta),xy[1]+self.view_range*math.sin(theta))
            previous=None
            for cell in line_cells(grid,xy,end):
                if not grid.in_bounds(cell):break
                if previous is not None and cell[0]!=previous[0] and cell[1]!=previous[1]:
                    values=(grid.grid[previous[0],cell[1]],grid.grid[cell[0],previous[1]])
                    if any(v>=25 for v in values):break
                value=grid.grid[cell]
                if value>=25:break
                if value<0:cells.add(cell);break
                previous=cell
        if self.min_unknown_area:
            from .exploration import important_unknown
            mask=important_unknown(grid,self.min_unknown_area)
            cells={c for c in cells if mask[c]}
        return cells

    def assess(self,grid,item,robot,goal):
        self.last_rejection_reason=None
        xy=item['xy'];frontier=item['frontier']
        bearing=math.atan2(frontier[1]-xy[1],frontier[0]-xy[0])
        if self.strict and abs(math.atan2(math.sin(bearing-item['yaw']),math.cos(bearing-item['yaw'])))>self.view_fov/2.:
            self.last_rejection_reason='outside_view';return None
        if not free_line(grid,xy,frontier):
            self.last_rejection_reason='blocked_view';return None
        cells=self.visible_unknown(grid,xy,item['yaw'] if self.strict else bearing)
        if not cells:
            self.last_rejection_reason='no_visible_unknown';return None
        signature=frozenset((round(grid.world(c)[0]/.1),round(grid.world(c)[1]/.1)) for c in cells)
        attempted=set()
        if self.reject_low_information:
            # Only completed viewpoints enter this memory. Failed approaches
            # use finite cooldowns in Mission, never global view suppression.
            for old_xy,old_signature in self.view_visits:
                attempted.update(old_signature)
        else:
            for old_frontier,old_signature in self.visits:
                if math.dist(frontier,old_frontier)<1.:attempted.update(old_signature)
        novel=signature-attempted;novel_fraction=len(novel)/len(signature)
        gain=len(cells)*grid.res;new_gain=gain*novel_fraction
        if (self.strict or self.reject_low_information) and new_gain+1e-9<self.min_new_boundary:
            self.last_rejection_reason='completed_view_memory' if gain+1e-9>=self.min_new_boundary else 'low_information'
            return None
        progress=math.dist(robot,goal)-math.dist(frontier,goal)
        backtracking=progress<-.15
        tier=0 if progress>.05 else 1 if not backtracking else 2
        if not self.strict and new_gain<self.min_new_boundary:tier+=3
        separation=math.dist(xy,frontier)
        score=(item['distance']+.5*separation-self.information_weight*min(2.,new_gain)
               -self.goal_weight*max(-2.,min(2.,progress))+(self.backtrack_penalty if backtracking else 0.)+(2.5 if new_gain<self.min_new_boundary else 0.))
        return {**item,'score':score,'priority_tier':tier,'unknown_boundary_m':gain,
                'new_unknown_boundary_m':new_gain,'new_unknown_fraction':novel_fraction,
                'low_information':new_gain<self.min_new_boundary,'goal_progress_m':progress,'backtracking':backtracking,'view_signature':signature,
                'selection_reason':'revisit_visible_frontier' if not self.strict and new_gain<self.min_new_boundary else 'return_to_unexplored_branch' if backtracking else 'visible_unknown_toward_goal' if tier==0 else 'visible_unknown_side_branch'}

    def record(self,item):
        if 'frontier' not in item or not item.get('view_signature'):return
        self.visits.append((tuple(item['frontier']),frozenset(item['view_signature'])))
        self.visits=self.visits[-128:]
        self.view_visits.append((tuple(item['xy']),frozenset(item['view_signature'])))
        self.view_visits=self.view_visits[-128:]
