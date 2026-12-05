import numpy as np
from geometric_estimation.experiments.attitude_closed_loop import streams
from geometric_estimation.experiments.attitude_load_sensitivity import SPLITS, estimator_runner
from geometric_estimation.experiments.persistent_load_diagnosis import ARCHIVE, read
from geometric_estimation.filters.attitude import AttitudeEKF


def factory(arm, load, stride, times):
    from geometric_estimation.experiments.attitude_closed_loop import run_case
    f = estimator_runner(arm, load, stride, times).__globals__["AttitudeEKF"]
    assert run_case.__globals__["AttitudeEKF"] is AttitudeEKF
    return f


def test_oracle_obeys_hold_index_and_leaves_input_alone():
    cfg = read(ARCHIVE/"config.json")["configs"]["attitude_ekf"]
    d = np.array([[1.,0.,0.],[0.,2.,0.]]) * .01
    u = np.array([.003,.005,.007])
    dt = .01
    times = []
    ref = AttitudeEKF("multiplicative",cfg)
    oracle = factory("known_load",d,2,times)("multiplicative",cfg)
    for i in range(4):
        gyro = np.array([0.,0.,0.])
        ref.predict(u+d[i//2],dt,bias_tick=True)
        oracle.predict(u,dt,bias_tick=True)
        ref.update(gyro,None)
        oracle.update(gyro,None)
        np.testing.assert_array_equal(oracle.mean.rate,ref.mean.rate)
        np.testing.assert_array_equal(oracle.mean.rotation(),ref.mean.rotation())
    np.testing.assert_array_equal(u,[.003,.005,.007])
    assert len(times) == 4 and all(t >= 0 for t in times)


def test_bias_candidate_changes_only_bias_process_covariance():
    cfg = read(ARCHIVE/"config.json")["configs"]["attitude_ekf"]
    ref = AttitudeEKF("multiplicative",cfg)
    candidate = factory("bias_rw_x10",None,1,[])("multiplicative",cfg)
    np.testing.assert_allclose(candidate.bias_increment,100*ref.bias_increment,rtol=1e-12,atol=0)
    np.testing.assert_array_equal(candidate.rate_density,ref.rate_density)
    np.testing.assert_array_equal(candidate.mean.rotation(),ref.mean.rotation())
    np.testing.assert_array_equal(candidate.mean.bias,ref.mean.bias)


def test_seed_splits_fresh_and_load_laws_share_bias_and_noise():
    archived = read(ARCHIVE/"trials.json")
    used = {r["seed"] for r in archived}
    assert used.isdisjoint(SPLITS["dev"]) and used.isdisjoint(SPLITS["heldout"])
    assert set(SPLITS["dev"]).isdisjoint(SPLITS["heldout"])
    source = read(ARCHIVE/"config.json")
    cfg = source["configs"]
    case = dict(cfg["attitude_closed_loop"]["scenarios"]["nominal_sensor"],
                disturbance_half_width_nm=source["half_width"])
    outputs = [streams(SPLITS["dev"][0], 16, 3, cfg["attitude_sensors"],
                       dict(case,disturbance_temporal_model=law)) for law in ("iid","constant")]
    for a,b in zip(outputs[0][:-1],outputs[1][:-1],strict=True):
        np.testing.assert_array_equal(a,b)
    np.testing.assert_array_equal(outputs[0][-1][0],outputs[1][-1][0])
    assert not np.array_equal(outputs[0][-1],outputs[1][-1])
