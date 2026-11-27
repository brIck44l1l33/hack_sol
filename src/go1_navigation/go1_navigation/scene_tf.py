"""Query scene transforms at one measured body time, not two latest times."""
import math


def stamp_seconds(transform):
    stamp=transform.header.stamp
    return stamp.sec+stamp.nanosec*1e-9


def aligned_transforms(owner,now):
    from rclpy.time import Time
    from tf2_ros import TransformException
    info={'now_sim_s':now,'query_policy':'map_odom_at_body_stamp'}
    owner.scene_transform_status=info
    try:
        body=owner.buffer.lookup_transform('odom','trunk',Time())
        stamp=stamp_seconds(body);age=now-stamp
        info.update(body_stamp_sim_s=stamp,body_age_sim_s=age)
        if not math.isfinite(age) or stamp<=0 or not -.05<=age<=.5:
            info['state']='body_tf_not_fresh';return None,None,info['state']
        # The latest SLAM transform may be dated ahead of /clock. Ask TF2 to
        # interpolate at the actual measured body stamp; never relabel a stamp
        # or fall back to an old/latest transform if this query fails.
        info['query_stamp_sim_s']=stamp
        h=owner.buffer.lookup_transform('map','odom',Time.from_msg(body.header.stamp))
        actual=stamp_seconds(h);info.update(map_odom_query_stamp_sim_s=actual)
        if not math.isfinite(actual) or abs(actual-stamp)>1e-6:
            info['state']='scene_tf_time_mismatch';return None,None,info['state']
        info['state']='ready'
        return body,h,'ready'
    except TransformException as error:
        info.update(state='scene_tf_pending',error=str(error)[:300])
        return None,None,'scene_tf_pending'
    finally:
        # Evidence only. A latest/future sample is NOT used as the scene pose.
        try:
            latest=owner.buffer.lookup_transform('map','odom',Time());stamp=stamp_seconds(latest)
            if math.isfinite(stamp):
                age=now-stamp
                info.update(latest_map_odom_stamp_sim_s=stamp,latest_map_odom_age_sim_s=age,
                    latest_would_fail_023=not -.05<=age<=.5)
        except TransformException:pass
