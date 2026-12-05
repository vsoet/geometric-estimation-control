"""Simulation-only constant body load EKF, isolated from release defaults."""
import numpy as np
from scipy.linalg import block_diag
from geometric_estimation.experiments.attitude_load_observability import augmented_transition
from geometric_estimation.filters.attitude import AttitudeEKF, observation, inject, checked_covariance

class DisturbanceEKF(AttitudeEKF):
    def __init__(self, cfg, walk_nm_sqrt_s):
        super().__init__("multiplicative", cfg)
        self.load = np.zeros(3)
        self.jinv = np.linalg.inv(self.inertia)
        self.p = block_diag(self.p, np.diag(np.asarray(cfg["load_prior_half_width_nm"])**2/3))
        self.walk = np.full(3, walk_nm_sqrt_s)**2

    def predict(self, applied, h, *, bias_tick):
        if not np.isfinite(h) or h<=0:
            raise ValueError("prediction requires a positive finite interval")
        mean, f = augmented_transition(self.mean,self.inertia,self.jinv,applied,self.load,h)
        q = block_diag(self.process_covariance(h,mean.basis(),bias_tick), np.diag(h*self.walk))
        self.p = checked_covariance(f@self.p@f.T+q)
        self.mean = mean

    def update(self, gyro, orientation):
        if gyro is None and orientation is None:
            return
        innovation,H,noise=observation(self.mean,gyro,orientation,self.gyro_cov,self.orientation_cov)
        H=np.pad(H,((0,0),(0,3)))
        ph=self.p@H.T
        gain=np.linalg.solve(H@ph+noise,ph.T).T
        dx=gain@innovation
        mean,reset,_=inject(self.mean,dx[:9])
        a=np.eye(12)-gain@H
        g=block_diag(reset,np.eye(3))
        self.p=checked_covariance(g@(a@self.p@a.T+gain@noise@gain.T)@g.T)
        self.mean=mean
        self.load=self.load+dx[9:]

    def body_covariance(self):
        return self.p.copy()
