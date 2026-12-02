import json
from pathlib import Path

import numpy as np
import pytest
from numpy.testing import assert_array_equal

from geometric_estimation.experiments.torus_demo import run


def test_saved_experiment_replay_and_diagnostic_stream_isolation(tmp_path):
    root = Path(__file__).resolve().parents[1]
    cfg = json.loads((root / "configs/torus_smoke.json").read_text())
    cfg.update(steps=20, diagnostic_samples=2000)
    first = run(cfg.copy(), tmp_path / "first")
    second = run(cfg.copy(), tmp_path / "second")
    assert first["checks_passed"] and second["checks_passed"]
    assert first["conditions"] == second["conditions"]
    assert first["rng"] == second["rng"]
    with np.load(tmp_path / "first/raw.npz") as a, np.load(tmp_path / "second/raw.npz") as b:
        for name in a.files:
            assert_array_equal(a[name], b[name])
    cfg["diagnostic_samples"] = 3000
    run(cfg, tmp_path / "larger_diagnostics")
    with np.load(tmp_path / "first/raw.npz") as a, np.load(tmp_path / "larger_diagnostics/raw.npz") as b:
        for name in ("truth", "measurement_independent", "measurement_dependent", "process_noise"):
            assert_array_equal(a[name], b[name])
    with pytest.raises(FileExistsError):
        run(cfg, tmp_path / "first")
    assert (tmp_path / "first/diagnostic.png").stat().st_size > 10000
