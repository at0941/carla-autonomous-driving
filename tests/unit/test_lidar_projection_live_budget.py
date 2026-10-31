"""Dense-sweep projection retains global route/endpoint/tie semantics."""

import numpy as np

from obstacle_perception.lidar_obstacles import project_points
from planning.corridor import RouteGeometry


def test_dense_projection_matches_previous_broadcast_reference():
    route = RouteGeometry(((0, 0), (8, 0), (8, 7), (1, 7), (1, 1)))
    points = np.random.default_rng(5308).uniform(-3, 12, (500, 2))
    points = np.vstack((points, [[8,0], [8,7], [1,7], [0,0], [8, 3.5]]))
    actual = project_points(route, points)
    relative = points[:, None, :] - route.points[None, :-1, :]
    along = np.clip(np.einsum("nij,ij->ni", relative, route.tangents), 0, route.lengths)
    residual = relative - along[..., None] * route.tangents[None]
    distance = np.linalg.norm(residual, axis=2)
    index = np.argmin(distance, axis=1)
    rows = np.arange(len(points))
    expected = (route.arc[index] + along[rows, index],
                np.einsum("nj,nj->n", residual[rows,index], route.normals[index]),
                distance[rows,index])
    for result, original in zip(actual, expected):
        np.testing.assert_allclose(result, original, atol=1e-12)
