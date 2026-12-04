"""Sample body-frame sensors and replay sparse measurements on an integer clock."""

from dataclasses import dataclass, fields, replace
from typing import NamedTuple

import numpy as np

from geometric_estimation.geometry.so3 import exp_so3


def _integer(value, name, minimum):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, np.integer)) or value < minimum:
        raise ValueError(f"{name} must be an integer >= {minimum}")
    return int(value)


def _finite(value, shape, name):
    a = np.asarray(value)
    if a.shape != shape or a.dtype.kind not in "fiu" or not np.all(np.isfinite(a)):
        raise ValueError(f"{name} must be finite and real with shape {shape}")
    return a


def _rotations(value, count):
    r = _finite(value, (count, 3, 3), "rotations")
    orth = np.linalg.norm(r.transpose(0, 2, 1) @ r - np.eye(3), axis=(1, 2))
    if np.any(orth > 1e-12) or np.any(np.abs(np.linalg.det(r) - 1) > 1e-12):
        raise ValueError("invalid rotation matrix")
    return r


class SensorEvent(NamedTuple):
    tick: int
    time_s: float
    gyro_rad_s: np.ndarray | None
    orientation_b_to_i: np.ndarray | None
    next_applied_body_nm: np.ndarray | None


@dataclass(frozen=True)
class SensorReplay:
    tick_hz: int
    end_tick: int
    gyro_tick: np.ndarray
    gyro_rad_s: np.ndarray
    orientation_tick: np.ndarray
    orientation_b_to_i: np.ndarray
    input_tick: np.ndarray
    applied_body_nm: np.ndarray

    def __post_init__(self):
        _integer(self.tick_hz, "tick_hz", 1)
        _integer(self.end_tick, "end_tick", 1)
        for ticks in (self.input_tick, self.gyro_tick, self.orientation_tick):
            if (ticks.ndim != 1 or ticks.dtype.kind not in "iu" or np.any(ticks < 0)
                    or np.any(ticks > self.end_tick) or np.any(ticks[1:] <= ticks[:-1])):
                raise ValueError("invalid event ticks")
        if not len(self.input_tick) or self.input_tick[0] != 0 or self.input_tick[-1] >= self.end_tick:
            raise ValueError("applied inputs must start at zero and precede the terminal state")
        _finite(self.gyro_rad_s, (len(self.gyro_tick), 3), "gyro")
        _rotations(self.orientation_b_to_i, len(self.orientation_tick))
        _finite(self.applied_body_nm, (len(self.input_tick), 3), "applied torque")
        for f in fields(self):
            value = getattr(self, f.name)
            if isinstance(value, np.ndarray):
                owned = value.copy()
                owned.flags.writeable = False
                object.__setattr__(self, f.name, owned)

    def with_orientation_outages(self, windows):
        keep = np.ones(len(self.orientation_tick), dtype=bool)
        for start, stop in windows:
            start = _integer(start, "outage start", 0)
            stop = _integer(stop, "outage stop", start + 1)
            if stop > self.end_tick + 1:
                raise ValueError("outage extends beyond the recorded clock")
            keep &= (self.orientation_tick < start) | (self.orientation_tick >= stop)
        return replace(self, orientation_tick=self.orientation_tick[keep],
                       orientation_b_to_i=self.orientation_b_to_i[keep])

    def events(self):
        """Yield one event per distinct tick. Apply a new torque after the readings."""
        gyro = dict(zip(self.gyro_tick, self.gyro_rad_s))
        orientation = dict(zip(self.orientation_tick, self.orientation_b_to_i))
        command = dict(zip(self.input_tick, self.applied_body_nm))
        for tick in sorted(set(gyro) | set(orientation) | set(command) | {self.end_tick}):
            yield SensorEvent(int(tick), tick / self.tick_hz, gyro.get(tick),
                              orientation.get(tick), command.get(tick))

    def save(self, path):
        np.savez_compressed(path, schema_version=1,
                            **{f.name: getattr(self, f.name) for f in fields(self)})

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as archive:
            names = {f.name for f in fields(cls)}
            if set(archive.files) != names | {"schema_version"} or archive["schema_version"].item() != 1:
                raise ValueError("unexpected sensor replay schema")
            data = {name: archive[name] for name in names}
        for name in ("tick_hz", "end_tick"):
            data[name] = data[name].item()
        return cls(**data)


def sample_sensors(truth, config):
    """Generate all scheduled readings once. Bias truth is a separate scoring array."""
    hz = _integer(config["truth_hz"], "truth_hz", 1)
    time = np.asarray(truth.time_s)
    if time.ndim != 1 or len(time) < 2:
        raise ValueError("truth requires at least two timestamps")
    end = len(time) - 1
    tol = 8 * np.finfo(float).eps * max(1., end / hz)
    if not np.allclose(time, np.arange(end + 1) / hz, rtol=0, atol=tol):
        raise ValueError("truth timestamps disagree with the configured clock")
    input_time = np.asarray(truth.input_time_s)
    _finite(input_time, (len(input_time),), "input times")
    input_tick = np.rint(input_time * hz).astype(np.int64)
    if not np.allclose(input_time, input_tick / hz, rtol=0, atol=tol):
        raise ValueError("an input timestamp is off the truth grid")

    def stride(name):
        rate = _integer(config[name], name, 1)
        if hz % rate:
            raise ValueError(f"{name} must divide truth_hz")
        return hz // rate

    gyro_tick = np.arange(0, end + 1, stride("gyro_hz"))
    orient_stride = stride("orientation_hz")
    phase = _integer(config["orientation_phase_ticks"], "orientation phase", 0)
    if phase >= orient_stride:
        raise ValueError("orientation phase must be less than its period in ticks")
    orientation_tick = np.arange(phase, end + 1, orient_stride)
    rate = _finite(truth.rate_body_rad_s, (end + 1, 3), "body rate")
    rotations = _rotations(truth.rotation_b_to_i, end + 1)

    def vector(name):
        return _finite(config[name], (3,), name).astype(float)

    # Fixed stream IDs for initial bias, bias increments, gyro and orientation.
    seed = _integer(config["seed"], "seed", 0)

    def noise(stream_id, name, size):
        std = vector(name)
        if np.any(std < 0):
            raise ValueError(f"{name} must be nonnegative")
        sequence = np.random.SeedSequence(seed, spawn_key=(stream_id,))
        rng = np.random.Generator(np.random.PCG64(sequence))
        return rng.standard_normal((size, 3)) * std

    bias = np.empty((len(gyro_tick), 3))
    bias[0] = vector("initial_bias_mean_rad_s") + noise(0, "initial_bias_std_rad_s", 1)[0]
    bias[1:] = noise(1, "bias_increment_std_rad_s", len(bias) - 1)
    np.cumsum(bias, axis=0, out=bias)
    gyro = rate[gyro_tick] + bias + noise(2, "gyro_std_rad_s", len(bias))
    eps = noise(3, "orientation_std_rad", len(orientation_tick))
    observations = np.empty((len(eps), 3, 3))
    for i, tick in enumerate(orientation_tick):
        observations[i] = rotations[tick] @ exp_so3(eps[i])
    log = SensorReplay(hz, end, gyro_tick, gyro, orientation_tick, observations,
                       input_tick, truth.applied_body_nm)
    return log, bias
