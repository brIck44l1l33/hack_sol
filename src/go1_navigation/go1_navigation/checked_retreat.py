"""Local full-sweep retreats without asking a global planner to make 5cm goals."""
import math
from .geometry import wrap
from .rrt_local import SceneCollision,densify
from .fuzzy_recovery import clearance_features
from .stall_recovery import acceptable_escape_cost
from .front_heading import retreat_preference


def retreat_choices(scene,target,maximum=.15,memory=None,now=0.,nearest=False,surface=None,free_sweep=False):
    """Return checked options and explicit rejection reasons for each direction."""
    ox,oy,angle=scene['pose'];tx,ty,turn=scene['map_from_odom']
    c,s=math.cos(turn),math.sin(turn)
    start=(tx+c*ox-s*oy,ty+s*ox+c*oy,wrap(angle+turn))
    collision=SceneCollision(scene);choices=[];rejections=[]
    if not collision.pose_clear(start):return [],[{'reason':'initial_body_not_clear'}]
    c,s=math.cos(start[2]),math.sin(start[2]);before=math.dist(start[:2],target)
    directions=[('left',0.,1.),('right',0.,-1.),('backward',-1.,0.),
                ('back_left',-2**-.5,2**-.5),('back_right',-2**-.5,-2**-.5)]
    if nearest:directions.extend([('forward',1.,0.),('forward_left',2**-.5,2**-.5),('forward_right',2**-.5,-2**-.5)])
    for name,ux,uy in directions:
        distances=(.05,.075,.10,.125,.15) if nearest else (.15,.10,.05)
        for distance in sorted({min(maximum,d) for d in distances},reverse=not nearest):
            dx,dy=distance*ux,distance*uy
            end=(start[0]+c*dx-s*dy,start[1]+s*dx+c*dy,start[2])
            # Extra 4cm known free stopping room, not a change of body size.
            stop=(end[0]+.04*(c*ux-s*uy),end[1]+.04*(s*ux+c*uy),start[2])
            if not collision.path_clear([start,end,stop]):
                rejections.append({'direction':name,'distance_m':distance,'reason':'swept_body_or_stopping_room_blocked'});continue
            gain,room=clearance_features(scene,scene['pose'],(dx,dy))
            if nearest:
                ok,why=acceptable_escape_cost(surface,scene,start,end,gain,room,free_sweep=free_sweep)
                if not ok:
                    rejections.append({'direction':name,'distance_m':distance,'reason':why});continue
            progress=before-math.dist(end[:2],target)
            penalty=memory.penalty(name,scene['pose'],now) if memory is not None else 0.
            # Escape quality first. Goal gain must not forbid stepping away.
            score=3*gain+min(.25,room)+.15*progress+.1*distance-penalty
            choices.append({'direction':name,'distance_m':distance,'path':densify([start,end]),
                'stopping_pose':stop,'score':score,'clearance_gain_m':gain,'end_clearance_m':room,'repeat_penalty':penalty,
                **({'initial_cost':surface.at_map(start[:2],scene),'end_cost':surface.at_map(end[:2],scene)} if nearest else {})})
            break
    return sorted(choices,key=retreat_preference if free_sweep else
                  lambda x:((x['distance_m'] if nearest else 0.),-x['score'])),rejections


class CheckedRetreat:
    async def recover_checked_retreat(self,goal,mission_start,target):
        self.detour_action_started=False
        if goal.is_cancel_requested or not self.follow.server_is_ready():return False
        scene,reason=self.detour_scene()
        if scene is None:self.report('checked_retreat_refused',reason=reason);return False
        nearest=getattr(self,'recovery_only_when_stuck',False)
        if nearest and self.escape_costmap_problem() is not None:
            self.report('checked_retreat_refused',reason=self.escape_costmap_problem());return False
        choices,rejected=retreat_choices(scene,(target.pose.position.x,target.pose.position.y),
            maximum=min(.15,self.recovery_distance),memory=getattr(self,'retreat_memory',None),now=self.now(),
            nearest=nearest,surface=getattr(self,'escape_costmap',None),free_sweep=nearest)
        self.recovery_selection={'method':'nearest_clear_exit' if nearest else 'checked_local_retreat','rejections':rejected,
            'candidates':[{k:v for k,v in item.items() if k!='path'} for item in choices]}
        if not choices:
            self.report('checked_retreat_refused',reason='no_checked_translation',rejections=rejected);return False
        item=choices[0];p=self.pose();initial=self.pose('odom')
        if p is None or initial is None:return False
        distance=item['distance_m']
        stats={'source':'checked_translation','length_m':distance,'direction':item['direction'],
               'stopping_pose':item['stopping_pose']}
        if nearest:
            stats['escape_initial_cost']=self.escape_costmap.at_map(item['path'][0][:2],scene)
            stats['escape_soft_cost_allowed']=True
        return await self.execute_local_path(item['path'],stats,p,initial,goal,mission_start,
            controller='CheckedRetreatFollowPath',state='checked_retreat',direction=item['direction'],
            duration=8.,displacement=distance+.05,arc_limit=distance+.10,
            final_xy=min(.03,.4*distance),heading_limit=.15,checker='checked_retreat_goal_checker')
