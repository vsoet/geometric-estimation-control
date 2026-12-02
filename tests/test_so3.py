import numpy as np
import pytest
from numpy.testing import assert_allclose, assert_array_equal
from scipy.linalg import expm
from scipy.spatial.transform import Rotation
from geometric_estimation.geometry.so3 import hat, vee, exp_so3, log_so3


def close(a, b, atol=4e-15):
    assert_allclose(a, b, atol=atol, rtol=0)


def test_frames_and_right_perturbation():
    x, y, z = np.eye(3)
    close(hat(x) @ y, np.cross(x, y))
    close(vee(hat([2,-1,4])), [2,-1,4])
    attitude = exp_so3(z*np.pi/2)
    close(attitude @ x, y)
    body_increment = x*.3
    corrected = attitude @ exp_so3(body_increment)
    close(log_so3(attitude.T @ corrected), body_increment)
    close(corrected @ y, [-np.cos(.3),0,np.sin(.3)])


@pytest.mark.parametrize("angle",[0,1e-310,1e-18,1e-12,1e-7,.000999999,.001000001,.5,
                                  np.pi/2,np.pi/2+1e-12,np.pi-.01,np.pi-1e-12,
                                  np.pi+1e-12,np.pi+.01,2*np.pi,5*np.pi+.2])
def test_known_axis_and_independent_matrix_exponential(angle):
    axis = np.array([-.8,.48,-.36])
    v = axis*angle
    r = exp_so3(v)
    # exp(A) = exp(A/16)^16. Scaling keeps the reference reliable for multiple turns.
    reference = np.linalg.matrix_power(expm(hat(v)/16),16) if angle > 2*np.pi else expm(hat(v))
    close(r,reference,8e-15)
    close(r,Rotation.from_rotvec(v).as_matrix(),4e-15)
    close(r.T @ r,np.eye(3))
    close(np.linalg.det(r),1)
    p = log_so3(r)
    close(exp_so3(p),r)
    if angle < 1e-8:
        # Relative check even when subtracting two near-identity matrices would conceal a lost angle.
        assert_allclose(p, v, rtol=3e-15, atol=np.nextafter(0.,1.))
    elif angle < np.pi:
        close(p,v)
    elif np.pi < angle < 2*np.pi:
        close(p,(angle-2*np.pi)*axis)


@pytest.mark.parametrize("v",[[0,0,-1],[-1,1,0],[1,1,-1],[-2,1,.1]])
def test_exact_half_turn_uses_deterministic_sign(v):
    u = np.array(v,dtype=float)/np.linalg.norm(v)
    r = 2*np.outer(u,u)-np.eye(3)
    pivot = np.argmax(np.diag(r))
    expected = np.copysign(1,u[pivot])*np.pi*u
    close(log_so3(r),expected)
    close(exp_so3(expected),r)
    close(exp_so3(-expected),r)


def test_unresolved_and_resolved_signs_on_both_sides():
    u = np.array([-1.,0,0])
    for angle in (np.nextafter(np.pi,0.),np.nextafter(np.pi,np.inf)):
        p = log_so3(Rotation.from_rotvec(angle*u).as_matrix())
        close(p,[np.pi,0,0])
    for delta in (1e-14,1e-10,1e-6):
        for sign in (-1,1):
            angle = np.pi+sign*delta
            p = log_so3(Rotation.from_rotvec(angle*u).as_matrix())
            close(p, -sign*(np.pi-delta)*u)


def test_reference_quaternions_and_global_group_identities():
    rng = np.random.default_rng(271828)
    for ref in Rotation.random(256,random_state=rng):
        r = ref.as_matrix()
        close(log_so3(r),ref.as_rotvec())
        close(exp_so3(log_so3(r)),r)
        close(log_so3(r.T),-log_so3(r))
        v = rng.normal(size=3)
        close(r @ exp_so3(v) @ r.T,exp_so3(r @ v))
    assert_array_equal(exp_so3(np.zeros(3)),np.eye(3))
    assert_array_equal(log_so3(np.eye(3)),np.zeros(3))


@pytest.mark.parametrize("r",[np.diag([1,1,-1]),np.eye(3)*1.0001,np.eye(2),np.zeros((3,3)),
                             np.full((3,3),np.nan),np.eye(3,dtype=complex)])
def test_invalid_rotations(r):
    with pytest.raises(ValueError):
        log_so3(r)


def test_invalid_algebra():
    for v in ([np.inf,0,0],[0,0],[1j,0,0],[1.7e308]*3):
        with pytest.raises(ValueError):
            exp_so3(v)
    with pytest.raises(ValueError):
        vee(np.eye(3))
