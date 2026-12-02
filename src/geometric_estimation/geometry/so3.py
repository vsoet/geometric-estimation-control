"""SO(3) geometry. R maps body to inertial coordinates; angles are radians.

exp_so3 maps a rotation vector to a proper rotation. log_so3 chooses a
shortest rotation vector. At an unresolved half-turn its largest diagonal
pivot fixes the axis sign. See reports/project_introduction.tex, section 4.
"""
import math
import numpy as np

_GROUP_TOL = 1e-12
_HALF_TURN_SINE_TOL = 8 * np.finfo(np.float64).eps


def _real_array(value, shape):
    if np.iscomplexobj(value):
        raise ValueError("expected real coordinates")
    array = np.asarray(value, dtype=np.float64)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"expected a finite real array of shape {shape}")
    return array


def hat(vector):
    """Skew matrix satisfying hat(v) @ w == cross(v, w) in exact arithmetic."""
    x, y, z = _real_array(vector, (3,))
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def vee(matrix):
    """Extract the three independent components of a skew matrix."""
    a = _real_array(matrix, (3, 3))
    if not np.allclose(a, -a.T, rtol=0, atol=_GROUP_TOL):
        raise ValueError("vee requires a skew-symmetric matrix")
    return np.array([a[2, 1], a[0, 2], a[1, 0]])


def exp_so3(vector):
    """Matrix exponential of hat(vector); the input angle need not be principal."""
    v = _real_array(vector, (3,))
    angle = math.hypot(*v)
    if not math.isfinite(angle):
        raise ValueError("rotation-vector norm exceeds float64 range")
    if angle <= 1e-3:
        skew = hat(v)
        t = angle * angle
        sinc = 1 + t * (-1/6 + t/120)
        cosc = 0.5 + t * (-1/24 + t/720)
        return np.eye(3) + sinc * skew + cosc * (skew @ skew)
    axis_skew = hat(v / angle)
    return (np.eye(3) + math.sin(angle) * axis_skew
            + 2 * math.sin(angle / 2)**2 * (axis_skew @ axis_skew))


def log_so3(matrix):
    """Shortest rotation vector, canonical pivot sign at a numerical half-turn.

    Input must pass absolute Frobenius orthogonality and determinant checks
    at 1e-12. A negative cosine and sine magnitude <= 8 machine epsilons
    select the half-turn convention. No projection of invalid inputs.
    """
    r = _real_array(matrix, (3, 3))
    if (np.max(abs(r)) > 1 + _GROUP_TOL
            or np.linalg.norm(r.T @ r - np.eye(3), ord="fro") > _GROUP_TOL
            or abs(np.linalg.det(r) - 1) > _GROUP_TOL):
        raise ValueError("log_so3 requires a proper rotation matrix")
    skew_vector = vee((r - r.T) * 0.5)
    sine = math.hypot(*skew_vector)
    cosine = (np.trace(r) - 1) * 0.5
    angle = math.atan2(sine, cosine)
    if cosine >= 0:
        if sine <= 1e-3:
            t = sine*sine
            return (1 + t*(1/6 + 3*t/40)) * skew_vector
        return (angle/sine) * skew_vector

    # This symmetric matrix is (1-cos(angle)) u u^T. Its largest
    # diagonal selects a column whose norm stays bounded away from zero.
    symmetric = (r + r.T)*0.5 - cosine*np.eye(3)
    axis = symmetric[:, np.argmax(np.diag(symmetric))].copy()
    axis /= math.hypot(*axis)
    if sine <= _HALF_TURN_SINE_TOL:
        return math.pi * axis
    if axis @ skew_vector < 0:
        axis = -axis
    return angle * axis
