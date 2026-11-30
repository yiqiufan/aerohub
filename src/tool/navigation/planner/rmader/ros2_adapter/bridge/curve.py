"""Normalized-time RMADER cubic evaluation and conversion to AS2 PVA knots."""
from bisect import bisect_right
import math


def pva(row, t, *, segment=None):
    knots = row["knots"]
    i = min(max(bisect_right(knots, t) - 1, 0), len(knots) - 2) if segment is None else segment
    dt = knots[i+1] - knots[i]
    u = (t - knots[i]) / dt
    p, v, acc = [], [], []
    for axis in row["coefficients"]:
        a, b, c, d = axis[i]
        p.append(((a*u+b)*u+c)*u+d)
        v.append(((3*a*u+2*b)*u+c)/dt)
        acc.append((6*a*u+2*b)/(dt*dt))
    return [*p, *v, *acc]


def samples(pwp, start, bootstrap):
    knots = list(pwp.times)
    axes = [[(c.a, c.b, c.c, c.d) for c in axis]
            for axis in (pwp.coeff_x, pwp.coeff_y, pwp.coeff_z)]
    if (len(knots) < 2 or any(len(axis) != len(knots)-1 for axis in axes)
            or not all(math.isfinite(t) for t in knots)
            or any(a >= b for a, b in zip(knots, knots[1:]))
            or not all(math.isfinite(x) for axis in axes for c in axis for x in c)):
        raise ValueError("invalid polynomial")
    if not knots[0] <= start < knots[-1]:
        raise ValueError("cut outside polynomial support")
    row = {"knots": knots, "coefficients": axes}
    if bootstrap:
        if len(knots) != 2 or any(any(axis[0][:3]) for axis in axes):
            raise ValueError("bootstrap must be a stationary hold")
        # The native 1e10-second hold exceeds a ROS Duration. Its stationary
        # prefix is identical for this entire 24-hour simulation window.
        end = min(knots[-1], start + 86400.)
        return [(start, pva(row, start)), (end, pva(row, end))]
    for i in range(1, len(knots)-1):
        if knots[i] <= start:
            continue
        left = pva(row, knots[i], segment=i-1)
        right = pva(row, knots[i], segment=i)
        if max(abs(a-b) for a, b in zip(left, right)) > 1.e-4:
            raise ValueError("discontinuous polynomial")
    out = [(t, pva(row, t)) for t in [start, *(k for k in knots[1:] if k > start)]]
    end, pv = out[-1]
    if max(abs(x) for x in pv[3:]) > 1.e-4:
        raise ValueError("nonstationary terminal boundary")
    # Match native clamping after the last knot. Round terminal numerical
    # residuals to zero so the quintic AS2 hold cannot develop drift.
    out[-1] = (end, [*pv[:3], *([0.] * 6)])
    out.append((end + 86400., out[-1][1]))
    return out


def transformed(pva_values, transform):
    q, offset = transform.rotation, transform.translation

    def rotate(v):
        x, y, z = v
        tx, ty, tz = 2*(q.y*z-q.z*y), 2*(q.z*x-q.x*z), 2*(q.x*y-q.y*x)
        return [x+q.w*tx+q.y*tz-q.z*ty, y+q.w*ty+q.z*tx-q.x*tz,
                z+q.w*tz+q.x*ty-q.y*tx]

    p = rotate(pva_values[:3])
    return ([p[0]+offset.x, p[1]+offset.y, p[2]+offset.z],
            rotate(pva_values[3:6]), rotate(pva_values[6:]))
