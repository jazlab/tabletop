"""Unit tests for gaze estimation geometric models.

This module contains pytest test cases for the gaze estimation model
components in tabletop_py.gaze.models, including:

- nearest_focus: Finding closest points between two 3D lines
- intersect_ray_sphere: Ray-sphere intersection for eye modeling
- GazeEstimationModelGeometric: Full geometric gaze estimation model

Test Classes:
    TestNearestFocus: Tests for line-line closest point algorithms.
    TestIntersectRaySphere: Tests for ray-sphere intersection.
    TestGazeEstimationModelGeometric: Integration tests for full model.

Helper Functions:
    assert_tensors_equal: Compare tensors with tolerance.
    assert_all_tensors_equal: Compare lists of tensors.
    projected_pupils: Project synthetic pupils into the shared camera.

Example:
    pytest tests/gaze_estimation_test.py -v
"""

import pytest
import torch

from tabletop_py.gaze.models import (
    GazeEstimationModelGeometric,
    LearnableMaskedCorrectionParameter,
    intersect_ray_sphere,
    nearest_focus,
    nearest_focus_cross,
)


def assert_tensors_equal(
    t0: torch.Tensor, t1: torch.Tensor, tol: float = 1e-6
):
    """Assert two tensors are approximately equal.

    Args:
        t0: First tensor to compare.
        t1: Second tensor to compare.
        tol: Absolute tolerance for comparison (default: 1e-6).

    Raises:
        AssertionError: If tensors differ by more than tolerance.
    """
    assert torch.allclose(t0, t1, atol=tol), f"Tensors not equal:\n{t0}\n{t1}"


def assert_all_tensors_equal(
    t0s: list[torch.Tensor] | tuple[torch.Tensor, ...],
    t1s: list[torch.Tensor] | tuple[torch.Tensor, ...],
    tol: float = 1e-6,
):
    """Assert corresponding tensors in two sequences are approximately equal.

    Args:
        t0s: First sequence of tensors.
        t1s: Second sequence of tensors.
        tol: Absolute tolerance for comparison (default: 1e-6).

    Raises:
        AssertionError: If any corresponding tensor pair differs.
    """
    for t0, t1 in zip(t0s, t1s):
        assert_tensors_equal(t0, t1, tol)


class TestNearestFocus:
    """Test cases for nearest_focus line intersection algorithms.

    Tests the nearest_focus and nearest_focus_cross functions which find
    the closest points between two 3D lines (rays). These are used in
    gaze estimation to find where left and right eye gaze vectors converge.
    """

    def test_simple_non_parallel_lines(self):
        """Test basic case with perpendicular, non-intersecting lines."""
        p0 = torch.tensor([[0.0, 0.0, 0.0]])
        v0 = torch.tensor([[1.0, 0.0, 0.0]])
        p1 = torch.tensor([[0.0, 1.0, 0.0]])
        v1 = torch.tensor([[0.0, 0.0, 1.0]])

        res = nearest_focus(p0, v0, p1, v1)
        res_cross = nearest_focus_cross(p0, v0, p1, v1)

        assert_all_tensors_equal(res, res_cross)

    def test_intersecting_lines(self):
        p0 = torch.tensor([[0.0, 0.0, 0.0]])
        v0 = torch.tensor([[1.0, 0.0, 0.0]])
        p1 = torch.tensor([[0.0, 0.0, 0.0]])
        v1 = torch.tensor([[0.0, 1.0, 0.0]])

        q_mid, q0, q1, distance = nearest_focus(p0, v0, p1, v1)
        q_mid_cross, q0_cross, q1_cross, distance_cross = nearest_focus_cross(
            p0, v0, p1, v1
        )
        assert_tensors_equal(q_mid, q_mid_cross)
        assert_tensors_equal(q0, q0_cross)
        assert_tensors_equal(q1, q1_cross)
        assert_tensors_equal(distance, distance_cross)

    def test_parallel_lines(self):
        p0 = torch.tensor([[0.0, 0.0, 0.0]])
        v0 = torch.tensor([[1.0, 0.0, 0.0]])
        p1 = torch.tensor([[0.0, 1.0, 0.0]])
        v1 = torch.tensor([[1.0, 0.0, 0.0]])  # Parallel to v0

        with pytest.raises(ValueError, match="Parallel lines detected"):
            nearest_focus(p0, v0, p1, v1)

        with pytest.raises(ValueError, match="Parallel lines detected"):
            nearest_focus_cross(p0, v0, p1, v1)

    def test_batch_processing(self):
        p0 = torch.tensor([[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]])
        v0 = torch.tensor([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        p1 = torch.tensor([[0.0, 1.0, 0.0], [2.0, 0.0, 1.0]])
        v1 = torch.tensor([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])

        q_mid, q0, q1, distance = nearest_focus(p0, v0, p1, v1)
        q_mid_cross, q0_cross, q1_cross, distance_cross = nearest_focus_cross(
            p0, v0, p1, v1
        )
        assert_tensors_equal(q_mid, q_mid_cross)
        assert_tensors_equal(q0, q0_cross)
        assert_tensors_equal(q1, q1_cross)
        assert_tensors_equal(distance, distance_cross)

    def test_skew_lines(self):
        p0 = torch.tensor([[0.0, 0.0, 0.0]])
        v0 = torch.tensor([[1.0, 1.0, 1.0]])
        p1 = torch.tensor([[1.0, 0.0, 0.0]])
        v1 = torch.tensor([[0.0, 1.0, -1.0]])

        q_mid, q0, q1, distance = nearest_focus(p0, v0, p1, v1)
        q_mid_cross, q0_cross, q1_cross, distance_cross = nearest_focus_cross(
            p0, v0, p1, v1
        )
        assert_tensors_equal(q_mid, q_mid_cross)
        assert_tensors_equal(q0, q0_cross)
        assert_tensors_equal(q1, q1_cross)
        assert_tensors_equal(distance, distance_cross)

    def test_almost_parallel_lines(self):
        p0 = torch.tensor([[0.0, 0.0, 0.0]])
        v0 = torch.tensor([[1.0, 0.0, 0.0]])
        p1 = torch.tensor([[0.0, 1.0, 0.0]])
        v1 = torch.tensor([[1.0, 1e-9, 0.0]])  # Almost parallel to v0

        with pytest.raises(ValueError, match="Parallel lines detected"):
            nearest_focus(p0, v0, p1, v1)
        with pytest.raises(ValueError, match="Parallel lines detected"):
            nearest_focus_cross(p0, v0, p1, v1)

    # def test_parallel_lines_with_custom_epsilon(self):
    #     p0 = torch.tensor([[0.0, 0.0, 0.0]])
    #     v0 = torch.tensor([[1.0, 0.0, 0.0]])
    #     p1 = torch.tensor([[0.0, 1.0, 0.0]])
    #     # Make v1 very slightly different from v0
    #     # v0 dot v1 = 1 - (1e-4)^2,  v0v1^2 = (1 - (1e-4)^2)^2 approx 1 - 2*(1e-4)^2
    #     # det = v0v1^2 - 1 = approx -2e-8. Default epsilon is 1e-7.
    #     # So this should be considered parallel if epsilon is larger, e.g., 1e-6
    #     # And not parallel if epsilon is smaller, e.g., 1e-9
    #     v1_almost_parallel = torch.tensor([[1.0 - 1e-7, 1e-4, 0.0]])

    #     # Test with epsilon that should detect parallelism
    #     with pytest.raises(ValueError, match="Parallel lines detected"):
    #         nearest_focus(
    #             p0, v0, p1, v1_almost_parallel, epsilon=1e-7
    #         )  # default epsilon
    #     with pytest.raises(ValueError, match="Parallel lines detected"):
    #         nearest_focus_cross(
    #             p0, v0, p1, v1_almost_parallel, epsilon=1e-7
    #         )  # default epsilon

    #     # Test with epsilon that should NOT detect parallelism
    #     try:
    #         nearest_focus(p0, v0, p1, v1_almost_parallel, epsilon=1e-9)
    #     except ValueError as e:
    #         pytest.fail(
    #             f"nearest_focus raised ValueError with small epsilon: {e}"
    #         )
    #     try:
    #         nearest_focus_cross(p0, v0, p1, v1_almost_parallel, epsilon=1e-9)
    #     except ValueError as e:
    #         pytest.fail(
    #             f"nearest_focus_cross raised ValueError with small epsilon: {e}"
    #         )


class TestIntersectRaySphere:
    """Test cases for ray-sphere intersection algorithm.

    Tests the intersect_ray_sphere function which computes where a ray
    intersects a sphere surface. This is used to model how gaze rays
    exit the eyeball (approximated as a sphere).
    """

    def test_single_intersection(self):
        """Test ray hitting sphere center from outside."""
        ray_origin = torch.tensor([[0.0, 0.0, -2.0]])
        ray_direction = torch.tensor([[0.0, 0.0, 1.0]])
        sphere_center = torch.tensor([[0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0])

        expected_intersection = torch.tensor([[0.0, 0.0, -1.0]])
        intersection = intersect_ray_sphere(
            ray_origin, ray_direction, sphere_center, sphere_radius
        )
        assert_tensors_equal(intersection, expected_intersection)

    def test_batch_intersection(self):
        ray_origin = torch.tensor([[0.0, 0.0, -2.0], [0.0, 0.0, -3.0]])
        ray_direction = torch.tensor([[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]])
        sphere_center = torch.tensor([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0, 2.0])

        expected_intersection = torch.tensor(
            [[0.0, 0.0, -1.0], [0.0, 0.0, -2.0]]
        )
        intersection = intersect_ray_sphere(
            ray_origin,
            ray_direction,
            sphere_center,
            sphere_radius,
        )
        assert_tensors_equal(intersection, expected_intersection)

    def test_tangent_intersection(self):
        ray_origin = torch.tensor([[1.0, 0.0, -2.0]])
        ray_direction = torch.tensor([[0.0, 0.0, 1.0]])
        sphere_center = torch.tensor([[0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0])

        expected_intersection = torch.tensor([[1.0, 0.0, 0.0]])
        intersection = intersect_ray_sphere(
            ray_origin, ray_direction, sphere_center, sphere_radius
        )
        assert_tensors_equal(intersection, expected_intersection, tol=1e-5)

    def test_ray_misses_sphere(self):
        ray_origin = torch.tensor([[2.0, 0.0, -2.0]])  # Shifted to miss
        ray_direction = torch.tensor([[0.0, 0.0, 1.0]])
        sphere_center = torch.tensor([[0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0])

        with pytest.raises(RuntimeError, match="Ray misses the sphere"):
            intersect_ray_sphere(
                ray_origin, ray_direction, sphere_center, sphere_radius
            )

    def test_ray_origin_inside_sphere(self):
        ray_origin = torch.tensor([[0.0, 0.0, 0.0]])  # Origin inside sphere
        ray_direction = torch.tensor([[0.0, 0.0, 1.0]])
        sphere_center = torch.tensor([[0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0])

        with pytest.raises(
            AssertionError, match="Ray origin is inside the sphere"
        ):
            intersect_ray_sphere(
                ray_origin, ray_direction, sphere_center, sphere_radius
            )

    def test_ray_pointing_away_from_sphere(self):
        ray_origin = torch.tensor([[0.0, 0.0, -2.0]])
        ray_direction = torch.tensor([[0.0, 0.0, -1.0]])  # Pointing away
        sphere_center = torch.tensor([[0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0])

        with pytest.raises(
            AssertionError, match="Ray is pointing away from the sphere"
        ):
            intersect_ray_sphere(
                ray_origin, ray_direction, sphere_center, sphere_radius
            )

    def test_intersection_at_sphere_surface_origin_outside(self):
        # Ray origin is outside, but very close, and points directly at center
        ray_origin = torch.tensor([[0.0, 0.0, -1.0 - 1e-7]])
        ray_direction = torch.tensor([[0.0, 0.0, 1.0]])
        sphere_center = torch.tensor([[0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0])
        expected_intersection = torch.tensor([[0.0, 0.0, -1.0]])
        intersection = intersect_ray_sphere(
            ray_origin, ray_direction, sphere_center, sphere_radius
        )
        assert_tensors_equal(intersection, expected_intersection, tol=1e-6)

    def test_ray_origin_on_sphere_surface_pointing_inwards(self):
        # Ray origin exactly on the sphere surface, pointing inwards.
        # This should fail the c > 0 assertion (ray origin inside sphere)
        # as c = dot(d, d) - r*r will be 0.
        ray_origin = torch.tensor([[0.0, 0.0, -1.0]])
        ray_direction = torch.tensor([[0.0, 0.0, 1.0]])  # Pointing inwards
        sphere_center = torch.tensor([[0.0, 0.0, 0.0]])
        sphere_radius = torch.tensor([1.0])
        with pytest.raises(
            AssertionError, match="Ray origin is inside the sphere"
        ):
            intersect_ray_sphere(
                ray_origin, ray_direction, sphere_center, sphere_radius
            )


@pytest.fixture
def eye_geometry():
    # Metres, in the frame of one camera observing both eyes.
    return {
        "camera_tf": torch.eye(4),
        "camera_intrinsic": torch.tensor(
            [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]]
        ),
        "eye_left_center": torch.tensor([-0.030, 0.0, 0.300]),
        "eye_right_center": torch.tensor([0.030, 0.0, 0.300]),
        "eye_radius": 0.012,
    }


@pytest.fixture
def model(eye_geometry):
    result = GazeEstimationModelGeometric(**eye_geometry)
    # Start at the known calibration, not its random initial perturbation.
    with torch.no_grad():
        for parameter in result.parameters():
            if parameter.requires_grad:
                parameter.zero_()
    return result


def projected_pupils(geometry, target=None):
    """Forward-project visible pupil surfaces without using the model under test."""
    pixels = []
    for key in ("eye_left_center", "eye_right_center"):
        center = geometry[key]
        direction = (
            torch.tensor([0.0, 0.0, -1.0])
            if target is None
            else target - center
        )
        pupil = center + geometry["eye_radius"] * direction / direction.norm()
        pixel = geometry["camera_intrinsic"] @ pupil  # identity camera pose
        pixels.append(pixel[:2] / pixel[2])
    return torch.cat(pixels)


class TestGazeEstimationModelGeometric:
    def test_model_initialization(self, model, eye_geometry):
        for name, expected in {
            "camera_rotation_tf": torch.eye(4),
            "camera_position": torch.zeros(3),
            "camera_intrinsic_inv": torch.linalg.inv(
                eye_geometry["camera_intrinsic"]
            ),
            "eye_left_center": eye_geometry["eye_left_center"],
            "eye_right_center": eye_geometry["eye_right_center"],
            "eye_radius": torch.tensor(eye_geometry["eye_radius"]),
        }.items():
            parameter = getattr(model, name)
            assert isinstance(parameter, LearnableMaskedCorrectionParameter)
            torch.testing.assert_close(parameter(), expected)

    def test_forward_pass_basic_shapes_and_1d_input_handling(
        self, model, eye_geometry
    ):
        point, gap = model(
            projected_pupils(eye_geometry, torch.tensor([0.015, 0.02, 0.1]))
        )
        assert point.shape == (1, 3) and gap.shape == (1,)

    def test_forward_pass_batch_shapes(self, model, eye_geometry):
        targets = torch.tensor([[0.015, 0.02, 0.10], [-0.01, -0.02, 0.15]])
        inputs = torch.stack(
            [projected_pupils(eye_geometry, t) for t in targets]
        )
        points, gaps = model(inputs)
        assert points.shape == (2, 3) and gaps.shape == (2,)
        torch.testing.assert_close(points, targets, atol=0.0005, rtol=0)

    def test_forward_pass_parallel_gaze_error(self, model, eye_geometry):
        with pytest.raises(ValueError, match="Parallel lines detected"):
            model(projected_pupils(eye_geometry))

    def test_forward_pass_converging_gaze(self, model, eye_geometry):
        target = torch.tensor([0.01, 0.02, 0.12])
        point, gap = model(projected_pupils(eye_geometry, target))
        torch.testing.assert_close(point[0], target, atol=0.0005, rtol=0)
        assert gap.item() < 0.001

    def test_backward_pass_and_gradients(self, model, eye_geometry):
        inputs = projected_pupils(
            eye_geometry, torch.tensor([0.015, 0.02, 0.10])
        )
        inputs[3] += 0.4  # skew rays slightly for a nonzero residual
        point, gap = model(inputs)
        (point.mean() + gap.mean()).backward()
        grads = [p.grad for p in model.parameters() if p.requires_grad]
        assert grads and all(
            g is not None and torch.isfinite(g).all() for g in grads
        )
        assert any(torch.any(g != 0) for g in grads)
