import numpy as np
import pytest
from g1_navigation.geometry import transform
from g1_navigation.raw_filter import RawObstacleFilter

# G1 head mount from robot_g1_head.yaml: upside down, 1.259 m above the floor.
HEAD = transform((0., 0., 1.259), (0.9996, 0.00006, -0.00195, 0.02826))


def make(mount=HEAD, **kwargs):
    args = dict(lower=[-0.25, -0.35, -0.1], upper=[0.25, 0.35, 1.8], min_z=0.1, max_z=1.9, max_range=15.)
    args.update(kwargs)
    return RawObstacleFilter(mount, **args)


def to_sensor(mount, base_points):
    return (np.asarray(base_points) - mount[:3, 3]) @ mount[:3, :3]


def test_keeps_obstacles_drops_floor_ceiling_body_and_no_returns():
    box = [[1.5, 0., 0.3], [1.5, 0.1, 0.5]]
    floor = [[2., y, 0.] for y in np.linspace(-1, 1, 30)]
    ceiling = [[2., 0., 2.5]]
    body = [[0.1, 0., 0.9]]  # raised arm inside the self-filter box
    sensor = to_sensor(HEAD, np.vstack([box, floor, ceiling, body]))
    sensor = np.vstack([sensor, np.zeros((5, 3)), [[np.nan, 0., 0.]], [[20., 0., 0.]]])
    out = make()(sensor)
    np.testing.assert_allclose(out, box, atol=1e-6)


def test_too_few_returns_is_an_error():
    with pytest.raises(ValueError):
        make()(np.zeros((100, 3)))


def test_rejects_bad_configuration():
    with pytest.raises(ValueError):
        make(min_z=1.0, max_z=0.5)
    with pytest.raises(ValueError):
        make(mount=np.eye(3))
