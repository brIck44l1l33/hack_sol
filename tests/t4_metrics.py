"""Offline LOCAL metric/report helpers. Pose: [time,x,y,z,qx,qy,qz,qw]."""
import bisect
import math
import numpy as np


def diagnostic_level(value):
    """DiagnosticStatus.level can be a single byte in ROS 2 Humble Python."""
    if isinstance(value, (bytes, bytearray, memoryview)):
        value = bytes(value)
        if len(value) != 1:
            raise ValueError('diagnostic level must contain exactly one byte')
        return value[0]
    return int(value)


def quat(row):
    q = np.asarray(row[4:8], dtype=float)
    if not np.isfinite(q).all() or np.linalg.norm(q) < 1e-8:
        raise ValueError('invalid quaternion')
    return q / np.linalg.norm(q)


def rotation(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def interpolate(rows, t):
    times = [r[0] for r in rows]
    i = bisect.bisect_left(times, t)
    if i < len(rows) and abs(rows[i][0]-t) < 1e-8:
        return np.asarray(rows[i], dtype=float)
    if i == 0 or i == len(rows):
        raise ValueError('no bracketing odometry for timestamp')
    a, b = np.asarray(rows[i-1]), np.asarray(rows[i])
    if b[0]-a[0] > .25:
        raise ValueError('odometry gap > 0.25s')
    u = (t-a[0])/(b[0]-a[0])
    qa, qb = quat(a), quat(b)
    dot = float(qa@qb)
    if dot < 0:
        qb = -qb
        dot = -dot
    if dot > .9995:
        q = qa + u*(qb-qa)
    else:
        angle = math.acos(np.clip(dot, -1, 1))
        q = (math.sin((1-u)*angle)*qa+math.sin(u*angle)*qb)/math.sin(angle)
    out = a+u*(b-a)
    out[0] = t
    out[4:8] = q/np.linalg.norm(q)
    return out


def rpe(gt, odom, segment_m=1.):
    """1m XY arc-length segments, full 3D relative translation error.
    This is an explicit local interpretation; hidden Judge implementation may differ.
    """
    if len(gt)<2 or len(odom)<2:
        return {'error': 'insufficient paired trajectories'}
    gt = [r for r in gt if odom[0][0] <= r[0] <= odom[-1][0]]
    if len(gt)<2:
        return {'error': 'no overlapping timestamps'}
    errors=[]
    start=np.array(gt[0]);last=start.copy();arc=0.
    for raw in gt[1:]:
        end=np.array(raw);distance=float(np.linalg.norm(end[1:3]-last[1:3]))
        if distance<1e-12:
            last=end
            continue
        if arc+distance>=segment_m:
            u=(segment_m-arc)/distance
            time=last[0]+u*(end[0]-last[0])
            target=interpolate([last,end],time)
            try:
                a=interpolate(odom,start[0]);b=interpolate(odom,time)
                true_relative=rotation(quat(start)).T@(target[1:4]-start[1:4])
                estimated_relative=rotation(quat(a)).T@(b[1:4]-a[1:4])
                errors.append(float(np.linalg.norm(true_relative-estimated_relative)/segment_m))
            except ValueError:
                pass
            start=target
            arc=float(np.linalg.norm(end[1:3]-target[1:3]))
        else:
            arc+=distance
        last=end
    return {'segments':len(errors),'relative_errors':errors,
            'mean_relative_error':float(np.mean(errors)) if errors else None,
            'local_rpe_le_20_percent':bool(errors and np.mean(errors)<=.2),
            'local_rpe_le_50_percent':bool(errors and np.mean(errors)<=.5),
            'segmentation':'1m ground-truth XY arc length; 3D relative translation; no loop closure'}


def drift(rows, start, end):
    try:
        a, b=interpolate(rows,start),interpolate(rows,end)
    except ValueError as e:
        return {'error':str(e)}
    position=float(np.linalg.norm(b[1:4]-a[1:4]))
    angle=math.degrees(2*math.acos(np.clip(abs(float(quat(a)@quat(b))),0,1)))
    return {'seconds':end-start,'position_m':position,'orientation_deg':angle,
            'local_pass':position<=.1 and angle<=5}


def rate(rows):
    if len(rows)<2:
        return {'messages':len(rows),'hz':None,'max_gap_s':None}
    t=np.array([r[0] for r in rows]);dt=np.diff(t)
    minimum=None
    if t[-1]-t[0]>=1. and np.all(dt>0):
        starts=np.nextafter(t[t<=t[-1]-1.],np.inf)
        starts=starts[starts+1.<=t[-1]]
        if len(starts):
            counts=np.searchsorted(t,starts+1.,side='left')-np.searchsorted(t,starts,side='left')
            minimum=int(counts.min())
    return {'messages':len(rows),'hz':float((len(t)-1)/(t[-1]-t[0])) if t[-1]>t[0] else None,
            'max_gap_s':float(np.max(dt)),'nonincreasing_stamps':int(np.sum(dt<=0)),
            'min_messages_in_1s':minimum}


def trajectory_error(gt, odom):
    """Position error after ONE initial SE(3) alignment; never fit scale/path.

    This complements local RPE and exposes accumulated position error. GT is
    exclusively a scoring input; it must not be fed to the estimator.
    """
    if not gt or not odom:
        return {'error': 'insufficient paired trajectories'}
    matched=[]
    for ground in gt:
        try:
            estimate=interpolate(odom,ground[0])
        except ValueError:
            continue
        matched.append((np.asarray(ground,dtype=float),estimate))
    if len(matched)<2:
        return {'error': 'insufficient overlapping timestamps'}
    ground0,estimate0=matched[0]
    alignment=rotation(quat(estimate0))@rotation(quat(ground0)).T
    origin=estimate0[1:4]-alignment@ground0[1:4]
    errors=np.asarray([estimate[1:4]-(origin+alignment@ground[1:4])
                       for ground,estimate in matched])
    distances=np.linalg.norm(errors,axis=1)
    largest=int(np.argmax(distances))
    return {'alignment':'one initial rigid SE3 transform; no scale or trajectory fit',
            'aligned_at_s':float(ground0[0]),'paired_samples':len(matched),
            'mean_position_error_m':float(np.mean(distances)),
            'rmse_position_m':float(np.sqrt(np.mean(distances**2))),
            'max_position_error_m':float(distances[largest]),
            'max_error_at_s':float(matched[largest][0][0]),
            'final_position_error_m':float(distances[-1]),
            'final_error_xyz_m':errors[-1].tolist()}


def receipt_age(rows):
    """Probe's latest /clock minus stamp, NOT receipt time inside the EKF.

    A negative value can arise from callback ordering at the observer. Store
    signed ages so that this limitation remains visible instead of clamping it.
    """
    if not rows:
        return {'messages':0,'p95_s':None,'max_s':None}
    ages=np.asarray([row[1]-row[0] for row in rows],dtype=float)
    return {'messages':len(rows),'median_s':float(np.median(ages)),
            'p95_s':float(np.percentile(ages,95)),'max_s':float(np.max(ages)),
            'min_s':float(np.min(ages)),
            'note':'observer latest /clock minus message stamp; callback order affects this estimate'}


def rates_by_phase(streams, phases):
    """Expose missing turning data, including gaps at both phase edges.

    A brief burst of 50 Hz messages is not 50 Hz coverage of an entire turn.
    phase_hz therefore uses the full phase duration, unlike rate().
    """
    result={}
    for name,start,end in phases:
        if end<=start:
            continue
        values={}
        for source,rows in streams.items():
            selected=[row for row in rows if start<=row[0]<end]
            summary=rate(selected)
            summary['phase_hz']=len(selected)/(end-start)
            edges=[start]+[row[0] for row in selected]+[end]
            summary['max_gap_including_edges_s']=max(b-a for a,b in zip(edges,edges[1:]))
            values[source]=summary
        result[name]=values
    return result


def local_trial_pass(result, observe_only=False):
    """A low motion RPE must not hide a failed final drift interval."""
    if result.get('error') is not None:
        return False
    if any(result.get(key,0) for key in ('frame_errors','invalid_odometry_messages','invalid_tf_messages',
                                              'nonincreasing_odometry_messages','nonincreasing_tf_messages')):
        return False
    if any((result.get(key,{}).get('hz') or 0)<20 for key in ('odom_rate','tf_rate')):
        return False
    agreement=result.get('odom_tf_comparison',{})
    if not agreement.get('matched_stamps'):
        return False
    for key,limit in (('max_position_error_m',1e-6),('max_orientation_error_rad',1e-6)):
        value=agreement.get(key)
        if value is None or not math.isfinite(value) or value>limit:
            return False
    if observe_only:
        return True
    return bool(result.get('rpe',{}).get('local_rpe_le_20_percent') and
                result.get('drift',{}).get('local_pass'))
