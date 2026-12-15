"""Ball-paddle impact law and ball drag, in plain numpy.

The paddle face is described in its own frame: origin at the face centre, z along the face normal (out of the face,
toward the ball). A flat face is the plane z = 0; a concave face is a spherical cap of radius rc whose sphere centre
sits at (0, 0, rc), so the surface is z = rc - sqrt(rc^2 - r^2) (about r^2 / 2 rc).

Impact law: when the ball touches the surface and approaches it, its velocity relative to the paddle's contact point
is replaced by
    normal part      -e_n x incoming
    tangential part   e_t x incoming
and the ball is put back on the surface. Restitution is then exact and independent of the time step, and the concave
face is a formula instead of a mesh (MuJoCo can't collide a concave mesh).
"""

import numpy as np


def surface_height(r, rc):
    """Face height at radial distance r from the centre (paddle frame)."""
    if rc is None:
        return 0.0
    return rc - np.sqrt(rc * rc - r * r)


def surface_normal(xy, rc):
    """Unit normal of the face at paddle-frame point xy, pointing toward the ball side."""
    if rc is None:
        return np.array([0.0, 0.0, 1.0])
    x, y = xy
    p = np.array([x, y, surface_height(np.hypot(x, y), rc)])
    n = np.array([0.0, 0.0, rc]) - p
    return n / np.linalg.norm(n)


def collide(p, v, paddle_pos, paddle_R, paddle_v, paddle_w, rc, r_ball, paddle_radius, e_n, e_t):
    """Resolve one ball-paddle contact, or return None if there is none.

    p, v                 ball centre position and velocity (world)
    paddle_pos, paddle_R face centre and rotation (columns: paddle x, y, normal in world)
    paddle_v, paddle_w   linear velocity of the face centre and angular velocity of the paddle (world)
    -> (new p, new v, info) with info = contact point (paddle frame), normal (world), relative normal speed in.
    """
    q = paddle_R.T @ (p - paddle_pos)                 # ball centre, paddle frame
    if rc is None:
        depth = r_ball - q[2]
        n_loc = np.array([0.0, 0.0, 1.0])
        contact = np.array([q[0], q[1], 0.0])
    else:
        c = np.array([0.0, 0.0, rc])
        d = c - q
        dist = np.linalg.norm(d)
        depth = dist - (rc - r_ball)                   # ball pushed through the cap: distance beyond rc - r_ball
        n_loc = d / dist
        contact = q - r_ball * n_loc
    if depth <= 0 or np.hypot(contact[0], contact[1]) > paddle_radius or q[2] < -r_ball:
        return None
    n = paddle_R @ n_loc
    arm = paddle_R @ contact
    v_c = paddle_v + np.cross(paddle_w, arm)          # velocity of the paddle's contact point
    u = v - v_c
    un = float(u @ n)
    if un >= 0:                                        # separating
        return None
    u_t = u - un * n
    v_new = v_c - e_n * un * n + e_t * u_t
    p_new = p + depth * n
    return p_new, v_new, {"contact": contact, "normal": n, "un": un, "v_contact": v_c}


def drag_coeff(cd, rho, r_ball):
    """k in F = -k |v| v."""
    return 0.5 * rho * cd * np.pi * r_ball ** 2


def drag_force(v, cd, rho, r_ball):
    return -drag_coeff(cd, rho, r_ball) * np.linalg.norm(v) * v
