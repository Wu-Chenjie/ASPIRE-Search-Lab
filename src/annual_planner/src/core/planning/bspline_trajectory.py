"""Exact native B-spline conversion; no endpoint refit or time scaling."""
import math
import os
import time
import numpy as np
from scipy.interpolate import BSpline
from .continuous_trajectory import ContinuousTrajectory
from .motion_limits import motion_limits


BRAKE_DURATIONS = (.4, .6, .8, 1., 1.25, 1.5, 2., 2.5, 3., 4.)


def stopping_polynomial(value, rate, acceleration, duration):
    """Normalized quartic with zero terminal rate and acceleration."""
    T = duration
    return np.stack((value, rate*T, .5*acceleration*T*T,
                     -rate*T-(2./3)*acceleration*T*T,
                     .5*rate*T+.25*acceleration*T*T, np.zeros_like(value)))


def join_brake(prefix, brake, method):
    """Join a C2 brake to an exact native prefix with piecewise yaw."""
    duration = brake.duration
    end_yaw = float(sum(brake.yaw_coefficients))
    return ContinuousTrajectory(
        np.r_[prefix.durations, brake.durations], np.concatenate([prefix.coefficients, brake.coefficients]),
        prefix.yaw, end_yaw-prefix.yaw, method,
        yaw_durations=np.r_[prefix.yaw_durations, duration],
        yaw_segments=np.vstack([prefix.yaw_segments, brake.yaw_coefficients]))


def brake_shapes(position, velocity, acceleration, limits):
    """Yield single-span quartics plus a shorter 3-span jerk-limited stop."""
    for duration in BRAKE_DURATIONS:
        yield [duration], [stopping_polynomial(position, velocity, acceleration, duration)]

    speed = np.linalg.norm(velocity)
    ramp_term = 1.25 * np.linalg.norm(acceleration)
    dt = max(2 * speed / (3 * limits.acceleration),
             (ramp_term + math.sqrt(ramp_term**2 + 2 * limits.jerk * speed)) / (2 * limits.jerk))
    if not 0 < 3 * dt <= BRAKE_DURATIONS[-1]:
        return
    plateau = -velocity / (2 * dt) - acceleration / 4
    spans = []
    for end_acceleration in (plateau, plateau, np.zeros(3)):
        coefficients = np.zeros((6, 3))
        coefficients[:4] = (position, velocity * dt, acceleration * dt**2 / 2,
                            (end_acceleration - acceleration) * dt**2 / 6)
        spans.append(coefficients)
        position = coefficients.sum(axis=0)
        velocity = velocity + (acceleration + end_acceleration) * dt / 2
        acceleration = end_acceleration
    yield [dt, dt, dt], spans


def polynomial_spans(knots, points, degree):
    knots=np.asarray(knots, float); points=np.asarray(points, float)
    if (type(degree) is not int or not 3 <= degree <= 5 or points.ndim != 2
            or len(points) <= degree or len(knots) != len(points)+degree+1
            or not np.isfinite(knots).all() or not np.isfinite(points).all()
            or np.any(np.diff(knots)<0)):
        raise ValueError('Malformed native B-spline')
    start,end=knots[degree],knots[-degree-1]
    if end<=start: raise ValueError('Empty native B-spline domain')
    breaks=np.unique(knots[(knots>=start)&(knots<=end)])
    durations=np.diff(breaks); spline=BSpline(knots,points,degree,extrapolate=False)
    coefficients=np.zeros((len(durations),6,points.shape[1]))
    for i,(t,T) in enumerate(zip(breaks[:-1],durations)):
        for k in range(degree+1): coefficients[i,k]=spline(t,nu=k)*T**k/math.factorial(k)
    for i in range(len(durations)-1):
        for k in range(3):
            left=sum(coefficients[i,j]*math.factorial(j)/math.factorial(j-k) for j in range(k,6))/durations[i]**k
            right=coefficients[i+1,k]*math.factorial(k)/durations[i+1]**k
            if np.linalg.norm(left-right)>1e-5: raise ValueError('Native position spline violates C2')
    return durations,coefficients


def native_trajectory(packet):
    duration,coefficients=polynomial_spans(packet['knots'],packet['points'],packet['order'])
    yaw=np.asarray(packet['yaw_points'],float); dt=float(packet['yaw_dt'])
    if yaw.ndim!=1 or len(yaw)<4 or not np.isfinite(dt) or dt<=0:
        raise ValueError('Malformed native yaw spline')
    yd,yc=polynomial_spans(np.arange(-3,len(yaw)+1)*dt,yaw[:,None],3)
    duration_delta=sum(duration)-sum(yd)
    if abs(duration_delta)>1e-6: raise ValueError('Native position/yaw domains differ')
    # Roundoff in knot generation must not create an uncovered tail.
    yd[-1]+=duration_delta
    start=float(yc[0,0,0]); end=float(sum(yc[-1,:,0]))
    result=ContinuousTrajectory(duration,coefficients,start,end-start,'native_racer_bspline',
                                yaw_durations=yd,yaw_segments=yc[:,:,0])
    if not motion_limits().accepts(result):
        raise ValueError('Trajectory exceeds executor dynamics envelope')
    return result


def _planning_stops(p,v,a,limits,terminal,stats,deadline):
    yield from brake_shapes(p,v,a,limits)
    if terminal is None:
        return
    # Search nearby stops on the last long brake. The quintic shift
    # preserves both C2 jets and the entire native prefix.
    T = BRAKE_DURATIONS[-1]
    base = stopping_polynomial(p,v,a,T)
    for step in (-1,1,-2,2,-3,3):
        for axis in (0,1):
            for z in (0.,-1/3,1/3):
                if deadline is not None and time.monotonic()>=deadline:
                    return
                offset = np.array([0.,0.,z])
                offset[axis] = step
                offset *= terminal.runtime.resolution
                end = base.sum(axis=0)+offset
                if stats is not None:
                    stats['shifted_checked']+=1
                if not terminal.box_safe(end,end):
                    if stats is not None:
                        stats['shifted_blocked']+=1
                    continue
                shifted = base.copy()
                shifted[3:] += np.outer([10.,-15.,6.],offset)
                yield [T],[shifted]


def _brake_candidates(curve, runtime, diagnostics, *, check_path=True, check_limits=True, terminal=None, stats=None, deadline=None):
    p,v,a,h,r=curve.sample(curve.duration);alpha=curve.yaw_acceleration(curve.duration)
    if max(np.linalg.norm(v),np.linalg.norm(a),abs(r),abs(alpha))<1e-5:
        if diagnostics is not None:diagnostics.append(dict(brake_s=0.,stage='stationary'))
        yield curve, None
        return
    limits=motion_limits()
    if check_limits and not limits.accepts(curve):
        if stats is not None:stats['stage']='prefix_dynamics'
        return
    for durations, coefficients in _planning_stops(p,v,a,limits,terminal,stats,deadline):
        if deadline is not None and time.monotonic()>=deadline:
            return
        T = sum(durations)
        if diagnostics is not None:
            attempt=dict(brake_s=float(T),stage='dynamics')
            diagnostics.append(attempt)
        y = stopping_polynomial(h, r, alpha, T)
        try:
            brake=ContinuousTrajectory(durations,coefficients,h,float(sum(y)-h),yaw_coefficients=y)
            if not limits.accepts(brake):
                raise ValueError('Trajectory exceeds executor dynamics envelope')
            if check_path and not runtime.safe_path(brake.path()):
                if diagnostics is not None:attempt['stage']='brake_path'
                continue
            if diagnostics is not None:attempt['stage']='join'
            result = join_brake(curve, brake, 'native_racer_bspline_with_brake')
        except ValueError as error:
            if diagnostics is not None:attempt['detail']=str(error)
            continue
        # Peak dynamics are the maxima across spans. Both parts have passed
        # those checks, and construction checks the joined yaw's continuity.
        if diagnostics is not None:attempt['stage']='joined'
        yield result, brake


def append_safe_brake(curve, runtime, diagnostics=None):
    """Preserve the native prefix and append a sampled-safe C2 stop."""
    for stopped, _ in _brake_candidates(curve, runtime, diagnostics):
        return stopped
    raise ValueError('No known-free C2 terminal brake for native trajectory')


def native_prefix(curve, end):
    """Cut position and independent yaw polynomials without changing their jets."""
    if not 0 < end <= curve.duration:
        raise ValueError('Invalid native prefix duration')
    def cut(durations, coefficients):
        knots=np.r_[0.,np.cumsum(durations)]
        i=min(len(durations)-1,int(np.searchsorted(knots,end,side='left')-1))
        result=np.array(coefficients[:i+1],copy=True)
        last=end-knots[i]
        result[-1]*=(last/durations[i])**np.arange(6).reshape((6,)+(1,)*(result.ndim-2))
        return np.r_[durations[:i],last],result
    durations,coefficients=cut(curve.durations,curve.coefficients)
    if curve.yaw_durations is None:
        yd,yc=cut(np.array([curve.duration]),curve.yaw_coefficients[None,:])
    else:
        yd,yc=cut(curve.yaw_durations,curve.yaw_segments)
    return ContinuousTrajectory(durations,coefficients,curve.yaw,float(curve.yaw_sample(end)-curve.yaw),
        'native_racer_bspline_prefix',yaw_durations=yd,yaw_segments=yc)


def frontier_end_times(curve, runtime):
    """Bound the search to sixteen nearby stops plus geometric fallback cuts."""
    yield curve.duration
    if curve.duration <= .1:
        return
    left,right=0.,curve.duration
    for _ in range(8):
        middle=(left+right)/2
        if runtime.safe_curve(native_prefix(curve,middle)):
            left=middle
        else:
            right=middle
    for end in np.r_[np.maximum(np.arange(left,left-3.2,-.2), .1),left/2,left/4,.1]:
        if .1<=end<curve.duration:
            yield float(end)
        if end==.1:
            break


def _strict_end_times(curve, runtime, halves, full_safe, fallback_s, deadline, diagnostics):
    """Use prefix probes to propose cuts only. Braking need not be monotone."""
    start=time.monotonic()
    left,right=(curve.duration if full_safe else 0.),curve.duration
    probes=0
    if not full_safe:
        while probes<8 and time.monotonic()<deadline:
            mid=(left+right)/2
            if runtime.safe_curve(native_prefix(curve,mid)):
                left=mid
            else:
                right=mid
            probes+=1
    # Changing the cut changes Bernstein subdivision. Retain every original
    # half even outside the bracket; each cut repeats the whole certificate.
    local=[left-.2*j for j in range(13)]
    extra=[t for t in local if .5<=t<curve.duration and all(abs(t-h)>1e-9 for h in halves)]
    search=dict(probes=probes,left_s=left,probe_wall_s=time.monotonic()-start,
                local=len(extra),fallback_s=fallback_s,skipped=0,budget_s=max(0.,deadline-start))
    if diagnostics is not None:diagnostics[0]['search']=search
    # Under pressure, skip untested local cuts using the last trial's cost.
    # The original cuts are already certified on these same maps.
    cost=0.
    remaining=sum(t>fallback_s for t in extra)
    for t in sorted(halves+extra,reverse=True):
        if t<=fallback_s:break
        if t in halves:continue
        now=time.monotonic()
        remaining-=1
        if now>=deadline or (remaining and cost*(remaining+1)>deadline-now):
            search['skipped']+=1
            continue
        yield t
        cost=time.monotonic()-now


def safe_native_execution(curve, runtime, *, validate_stop=None, reserve_horizon=None, diagnostics=None, terminal=None, extra_deadline=None):
    """Authorize the longest tested native prefix with a known-free stop.

    If the reserve validator only depends on a fixed reaction horizon, pass
    that horizon to avoid rerunning it for each brake after the same prefix.
    For strict static steps, extra_deadline bounds new trials on the
    monotonic clock. Keep the original certificate until a longer stop
    passes on the same maps. Diagnostics follow actual evaluation order.
    """
    frontier = getattr(runtime, 'frontier_sitl', False)
    stepped = frontier or os.environ.get('ASPIRE_FRONTIER_STEPS') == '1' and hasattr(runtime, 'safe_curve')
    refine=(stepped and not frontier and not getattr(runtime,'relaxed_sitl',False)
            and extra_deadline is not None and curve.duration>.5)
    fallback=None
    deadline=None
    if frontier:
        ends = frontier_end_times(curve,runtime)
    elif stepped:
        halves = [curve.duration]
        while halves[-1] > .5:
            halves.append(max(.5, halves[-1] * .5))
        ends = halves
        if refine:
            def strict_times():
                nonlocal deadline
                # Original braking costs vary by orders of magnitude. Pay them
                # first instead of predicting how much time to set aside.
                for t in halves:
                    yield t
                    if fallback is not None:break
                deadline=min(extra_deadline,time.monotonic()+.20)
                yield from _strict_end_times(curve,runtime,halves[1:],full_safe,
                                             fallback[1] if fallback else 0.,deadline,diagnostics)
            ends=strict_times()
    else:
        ends = np.r_[curve.duration,np.arange(curve.duration-.25,.49,-.25)]
    limits_ok = None
    for end in ends:
        optional=refine and end not in halves
        status = dict(prefix_s=float(end))
        if optional:status['local']=True
        if diagnostics is not None:
            started=time.monotonic()
            diagnostics.append(status)
        try:
            prefix=curve if end==curve.duration else native_prefix(curve,float(end))
            if stepped:
                safe=runtime.safe_curve(prefix)
                if refine and end==curve.duration:full_safe=safe
                if not safe:
                    status['stage']='continuous_prefix'
                    continue
            if not stepped and not runtime.safe_path(prefix.path()):
                status['stage']='sampled_prefix'
                continue
            attempts = [] if diagnostics is not None else None
            if attempts is not None:status.update(brake_attempts=attempts,shifted_checked=0,shifted_blocked=0)
            status['stage']='no_legal_brake'
            reserve_before_brake = reserve_horizon is not None and prefix.duration > reserve_horizon
            if limits_ok is None:
                limits_ok = motion_limits().accepts(curve)
            for stopped, brake in _brake_candidates(prefix,runtime,attempts,check_path=not stepped,
                    check_limits=not limits_ok,terminal=terminal,stats=status if attempts is not None else None,
                    deadline=deadline if optional else None):
                if optional and time.monotonic()>=deadline:
                    if attempts is not None:attempts[-1]['stage']='extra_budget'
                    break
                if stepped and brake is not None and not runtime.safe_curve(brake):
                    status['stage']='continuous_brake'
                    status.pop('detail',None)
                    if attempts is not None:attempts[-1]['stage']='continuous_brake'
                    continue
                if not stepped and brake is not None and not runtime.safe_path(stopped.path()):
                    status['stage']='sampled_stopped_path'
                    if attempts is not None:attempts[-1]['stage']='sampled_stopped_path'
                    continue
                if validate_stop is not None:
                    if attempts is not None:attempts[-1]['stage']='stopping_reserve'
                    try:
                        validate_stop(stopped)
                    except ValueError as error:
                        status.update(stage='stopping_reserve', detail=str(error))
                        if attempts is not None:
                            attempts[-1]['detail']=str(error)
                            status['stage']=attempts[-1]['stage']
                        if reserve_before_brake: break
                        continue
                if optional and time.monotonic()>=deadline:
                    if attempts is not None:attempts[-1]['stage']='extra_budget'
                    break
                if attempts is not None:attempts[-1]['stage']='accepted'
                status['stage']='accepted'
                status.pop('detail',None)
                if refine and not optional and end<curve.duration:
                    fallback=stopped,float(end)
                    fallback_status=status
                    break
                if fallback is not None:fallback_status['stage']='fallback'
                return stopped,float(end)
            if optional and time.monotonic()>=deadline:
                status['stage']='extra_budget'
        finally:
            if diagnostics is not None:status['wall_s']=time.monotonic()-started
    if fallback is not None:return fallback
    raise ValueError('No known-free native prefix with C2 stop')
