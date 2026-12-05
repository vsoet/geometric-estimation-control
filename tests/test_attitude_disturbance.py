import json
from pathlib import Path
import numpy as np
import pytest
from geometric_estimation.filters.attitude_disturbance import DisturbanceEKF
from geometric_estimation.models.rigid_body import simulate_rigid_body

@pytest.mark.parametrize("load", [np.zeros(3),np.array([.002,-.0025,.0018])])
def test_sensor_only_constant_load(load):
    cfg=json.loads(Path("configs/attitude_ekf.json").read_text())
    cfg.update(prior_rotation_vector_rad=[0.,0.,0.],load_prior_half_width_nm=[.003,.003,.002])
    est=DisturbanceEKF(cfg,0.)
    n=600
    commands=np.zeros((n,3))
    commands[100:200,0]=.04
    commands[200:300,1]=-.035
    truth=simulate_rigid_body(cfg["inertia_kg_m2"],np.eye(3),np.zeros(3),commands,
                              np.broadcast_to(load,commands.shape),[1,1,1],.01,1)
    bias=np.array([.006,-.008,.003])
    est.update(bias,truth.rotation_b_to_i[0])
    for k in range(1,n+1):
        est.predict(commands[k-1],.01,bias_tick=True)
        est.update(truth.rate_body_rad_s[k]+bias,truth.rotation_b_to_i[k] if k%20==0 else None)
    np.testing.assert_allclose(est.p,est.p.T,atol=1e-13)
    assert np.min(np.linalg.eigvalsh(est.p))>0
    assert np.linalg.norm(est.load-load) < .00045
    assert np.linalg.norm(est.mean.bias-bias)<.0016
