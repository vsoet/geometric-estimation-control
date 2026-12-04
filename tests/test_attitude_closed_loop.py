import numpy as np
from numpy.testing import assert_allclose

from geometric_estimation.experiments.attitude_closed_loop import observation, run_case, streams
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.geometry.so3 import exp_so3
from geometric_estimation.filters.attitude import AttitudeEKF
from geometric_estimation.models.attitude_sensors import sample_sensors


def test_streams_match_existing_simulator_and_outage_does_not_change_innovations():
    plant = dict(inertia_kg_m2=np.diag([1.8,2.3,3.1]), axis_limits_nm=[.12,.1,.08],
                 control_period_s=.05,truth_substeps_per_interval=4,control_intervals=130,
                 initial_rotation_vector_rad=[.22,-.17,.31])
    ref, _ = slew_hold_truth(plant, dict(duration_s=6, angle_deg=30, torque_ramp_s=.25))
    sensors = dict(seed=810861,truth_hz=80,gyro_hz=40,orientation_hz=5,orientation_phase_ticks=0,
                   initial_bias_mean_rad_s=[0,0,0],initial_bias_std_rad_s=[.01]*3,
                   gyro_std_rad_s=[.003]*3,orientation_std_rad=[.01]*3,
                   bias_increment_std_rad_s=[2e-5]*3)
    case = dict(bias_multiplier=1,disturbance_half_width_nm=[0]*3)
    archive, expected_bias = sample_sensors(ref, sensors)
    bias, gw, ow, force = streams(sensors["seed"],len(archive.gyro_tick),len(ref.applied_body_nm),sensors,case)
    assert_allclose(expected_bias,bias,atol=0,rtol=0)
    assert_allclose(archive.gyro_rad_s,ref.rate_body_rad_s[archive.gyro_tick]+bias+gw)
    t=8
    rt=ref.rotation_b_to_i[2*t]
    g,y=observation(rt,ref.rate_body_rad_s[2*t],bias[t],gw[t],ow[t],True)
    missing=observation(rt,ref.rate_body_rad_s[2*t],bias[t],gw[t],ow[t],False)
    assert_allclose(y,rt @ exp_so3(ow[t]))
    assert_allclose(g,missing[0])
    assert missing[1] is None


def test_closed_loop_uses_own_readings_and_only_applied_torque_for_prediction():
    plant = dict(inertia_kg_m2=np.diag([1.8,2.3,3.1]), axis_limits_nm=[.12,.1,.08],
                 control_period_s=.05,truth_substeps_per_interval=4,control_intervals=130,
                 initial_rotation_vector_rad=[.22,-.17,.31])
    sensors = dict(truth_hz=80,gyro_hz=40,orientation_hz=5,orientation_phase_ticks=0,
                   initial_bias_mean_rad_s=[0,0,0],initial_bias_std_rad_s=[.01]*3,
                   gyro_std_rad_s=[.003]*3,orientation_std_rad=[.01]*3,
                   bias_increment_std_rad_s=[2e-5]*3)
    ekf=dict(inertia_kg_m2=plant["inertia_kg_m2"],prior_rotation_vector_rad=[.18,-.12,.24],
             prior_rate_rad_s=[0]*3,prior_bias_rad_s=[0]*3,prior_std=[.1]*9,torque_hold_s=.05,
             torque_half_width_nm=[.003]*3,gyro_std_rad_s=[.003]*3,orientation_std_rad=[.01]*3,
             bias_increment_std_rad_s=[2e-5]*3)
    base=dict(slew_s=6,settle_band_deg=2,settle_deadline_s=3,settle_dwell_s=1)
    protocol=dict(seed=810861,outage_recovery_band_deg=.5,outage_recovery_dwell_s=.5)
    case=dict(initial_error_deg=[3,-2,2],initial_rate_rad_s=[.01,0,0],bias_multiplier=1,
              disturbance_half_width_nm=[.001]*3,outage_s=[.2,.4])
    ref,_=slew_hold_truth(plant,dict(duration_s=6,angle_deg=30,torque_ramp_s=.25))
    states=[]
    def command(k,r,w):
        states.append(r.copy())
        return np.array([.2,0,0])
    result,data=run_case(plant,ref,sensors,ekf,base,protocol,case,"multiplicative",command)
    _,other=run_case(plant,ref,sensors,ekf,base,protocol,case,"exact",lambda *_: np.zeros(3))
    assert result["applied_limit_violations"] == 0
    assert_allclose(data["applied_nm"][0],[.12,0,0])
    assert data["orientation_available"][0] and not data["orientation_available"][8]
    assert data["orientation_available"][16]
    assert_allclose(states[0],data["estimate_rotation"][0])
    assert not np.allclose(states[0],data["truth_rotation"][0])
    f=AttitudeEKF("multiplicative",ekf)
    f.update(data["gyro_rad_s"][0],data["orientation_b_to_i"][0])
    f.predict([.12,0,0],1/40,bias_tick=True)
    f.update(data["gyro_rad_s"][1],None)
    assert_allclose(data["estimate_rate"][1],f.mean.rate)
    assert_allclose(data["truth_bias"],other["truth_bias"])
    assert_allclose(data["external_disturbance_nm"],other["external_disturbance_nm"])
    assert not np.allclose(data["gyro_rad_s"][10],other["gyro_rad_s"][10])
