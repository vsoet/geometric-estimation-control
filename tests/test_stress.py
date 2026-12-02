import json
from pathlib import Path

import numpy as np
from numpy.testing import assert_allclose, assert_array_equal

from geometric_estimation.experiments.torus_stress import trial_data, summarize_blocks, run
from geometric_estimation.filters.torus import covariance_schedule, replay_batch, update, predict
from geometric_estimation.noise.moments import pair_covariance


def config():
    return json.loads((Path(__file__).resolve().parents[1]/"configs/torus_stress.json").read_text())


def test_block_solver_against_dense_eight_angle_recursion():
    c = config()["base"]
    truth, obs = trial_data(20, 5, 4, 20, .05, c)
    p = np.diag(np.array(c["half_width"])**2/3)
    q = pair_covariance(c["process_kappas"],0)[0]
    r = pair_covariance(c["measurement_kappas"],.8)[0]
    schedule = covariance_schedule(p,q,r,21)
    rates = np.tile(c["rate"],(20,1))
    block, _, fail = replay_batch(obs,c["center"],rates,.05,schedule,"wrapped")
    mu = np.tile(c["center"],4)
    P,Q,R = [np.kron(np.eye(4),a) for a in (p,q,r)]
    for tick in range(21):
        if tick:
            mu,P = predict(mu,P,np.tile(c["rate"],4),Q,.05)
        mu,P,_,_ = update(mu,P,obs[:,tick].ravel(),R,"wrapped")
        assert_allclose(mu,block[:,tick].ravel(),atol=2e-14,rtol=0)
    score, failed, diverged = summarize_blocks(truth[None],block[None],fail[None],8)
    distance = np.angle(np.exp(1j*(truth-block)))
    assert_allclose(score,np.sqrt(np.mean(distance**2)),atol=2e-15)
    assert failed[0] == -1


def test_repeated_run_and_dimension_specific_failure(tmp_path):
    c = config()
    c.update(steps=5,trials=4,bootstrap_resamples=32)
    c["scenarios"] = {"reference":{},"independent":{"measurement_lambda":0}}
    a,b = [run(c,tmp_path/name) for name in ("a","b")]
    assert a == b
    scores = np.load(tmp_path/"a/trials.npz")["independent_scores"]
    assert_array_equal(scores[:,0],scores[:,1])
    truth = np.zeros((1,16,6,2))
    fail = np.full((1,16),-1)
    fail[0,8] = 3
    assert summarize_blocks(truth,truth,fail,8)[1][0] == -1
    score,first,event = summarize_blocks(truth,truth,fail,32)
    assert (score[0],first[0],event[0]) == (np.pi,3,-1)
