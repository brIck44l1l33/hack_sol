"""Zero-order Sugeno preference among ALREADY geometry-approved translations."""
import math
import numpy as np
from .egress_geometry import rectangle_distance,map_points


def ramp(value,low,high):return max(0.,min(1.,(value-low)/(high-low)))


def clearance_features(scene,origin,delta):
    c,s=math.cos(origin[2]),math.sin(origin[2])
    end=(origin[0]+c*delta[0]-s*delta[1],origin[1]+s*delta[0]+c*delta[1],origin[2])
    points=np.asarray(scene['points']);cells,radius=map_points(scene['grid'],origin,delta,scene['half'],scene['map_from_odom'])
    def nearest(pose):
        values=[.25]
        if len(points):values.append(float(np.min(rectangle_distance(points,pose,scene['half']))))
        if len(cells):values.append(float(np.min(rectangle_distance(cells,pose,scene['half'])-radius)))
        return min(values)
    initial=nearest(origin);room=nearest(end)
    return room-initial,room


def fuzzy_score(item):
    gain=item['clearance_gain_m'];room=item['end_clearance_m'];progress=item['goal_gain_m']
    opening=ramp(room,.005,.08);separation=ramp(gain,.005,.08)
    # Complementary partitions prevent a positive goal rule from diluting a
    # high clearance score. Quality is monotone in both clearance inputs.
    quality=[('little_gain_tight',(1-separation)*(1-opening),.1),
        ('large_gain_tight',separation*(1-opening),.65),
        ('little_gain_open',(1-separation)*opening,.55),
        ('large_gain_open',separation*opening,.95)]
    toward=ramp(progress,0.,.08);away=ramp(-progress,0.,.08)
    goal=[('toward_goal',toward,1.),('neutral_goal',1-toward-away,.5),('away_from_goal',away,0.)]
    score=.85*sum(w*v for _,w,v in quality)+.15*sum(w*v for _,w,v in goal)
    score=max(0.,min(1.,score-.1*bool(item.get('tried',False))))
    rules=quality+goal+[('previously_tried',float(bool(item.get('tried',False))),-.1)]
    return score,[{'rule':name,'activation':round(weight,4),'value':value} for name,weight,value in rules if weight>0]


def rank_fuzzy(candidates):
    result=[]
    for item in candidates:
        if item.get('valid') is not True:continue
        if item.get('direction') not in ('left','right','backward'):continue
        if not all(isinstance(item.get(k),(int,float)) and math.isfinite(item[k])
                   for k in ('clearance_gain_m','end_clearance_m','goal_gain_m','distance_m')):continue
        if not .025<=item['distance_m']<=.100001:continue
        score,rules=fuzzy_score(item)
        result.append({**item,'fuzzy_score':score,'fuzzy_rules':rules})
    return sorted(result,key=lambda x:(-x['fuzzy_score'],-x['clearance_gain_m'],-x['goal_gain_m'],x['direction']))
