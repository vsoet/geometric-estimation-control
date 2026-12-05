"""One optimization: evaluate the augmented midpoint state and tangent together."""
import numpy as np
from scipy.linalg import block_diag
from geometric_estimation.filters.attitude import I3,Mean,right_jacobian,checked_covariance
from geometric_estimation.filters.attitude_disturbance import DisturbanceEKF
from geometric_estimation.geometry.so3 import exp_so3,hat

class FastDisturbanceEKF(DisturbanceEKF):
    def predict(self, applied, h, *, bias_tick):
        if not np.isfinite(h) or h<=0:
            raise ValueError("prediction requires a positive finite interval")
        # Shared midpoint, derivatives and right Jacobian in the original
        # nine-state update and the load-column update. Same equations.
        J,Ji,w=self.inertia,self.jinv,self.mean.rate
        total=applied+self.load
        wJ=J@w
        hw=hat(w)
        v=w+(.5*h)*(Ji@(total-hw@wJ))
        vJ=J@v
        hv=hat(v)
        D0=Ji@(hat(wJ)-hw@J)
        Dm=Ji@(hat(vJ)-hv@J)
        dv=I3+(.5*h)*D0
        dq=(.5*h)*Ji
        a=h*v
        E=exp_so3(a)
        Jr=right_jacobian(a)
        f=np.eye(12)
        f[:3,:3]=E.T
        f[:3,3:6]=Jr@(h*dv)
        f[:3,9:]=Jr@(h*dq)
        f[3:6,3:6]=I3+h*Dm@dv
        f[3:6,9:]=h*(Ji+Dm@dq)
        mean=Mean(self.mean.attitude@E,w+h*(Ji@(total-hv@vJ)),self.mean.bias)
        q=block_diag(self.process_covariance(h,mean.basis(),bias_tick),np.diag(h*self.walk))
        self.p=checked_covariance(f@self.p@f.T+q)
        self.mean=mean
