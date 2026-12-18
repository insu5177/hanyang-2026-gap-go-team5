"""Check sparse tape responses against the original convolution at image edges."""
import cv2
import numpy as np

from camera_perception.corner_lane import _TAPE_FILTERS, _TAPE_GROUPS, _tape_response


def test_sparse_tape_response_matches_dense_convolution():
    image = np.random.default_rng(42).uniform(-255, 255, (63, 91)).astype(np.float32)
    padded = cv2.copyMakeBorder(image, 20, 20, 20, 20, cv2.BORDER_REFLECT_101)
    for kernels, groups in zip(_TAPE_FILTERS, _TAPE_GROUPS):
        for kernel, group in zip(kernels, groups):
            expected = cv2.filter2D(image, cv2.CV_32F, kernel)
            actual = _tape_response(padded, image.shape, group)
            np.testing.assert_allclose(actual, expected, atol=0.0001, rtol=0)


def test_integer_response_and_shared_cache_match_float_filters():
    image = np.random.default_rng(7).integers(-510, 511, (63, 91), dtype=np.int16)
    padded = cv2.copyMakeBorder(image, 20, 20, 20, 20, cv2.BORDER_REFLECT_101)
    cache = {}
    for kernels, groups in zip(_TAPE_FILTERS, _TAPE_GROUPS):
        for kernel, group in zip(kernels, groups):
            expected = cv2.filter2D(image.astype(np.float32), cv2.CV_32F, kernel)
            actual = _tape_response(padded, image.shape, group, cache)
            np.testing.assert_allclose(actual, expected, atol=0.0002, rtol=0)
    assert cache


def test_native_candidates_match_python_filters():
    import pytest
    native = pytest.importorskip('camera_perception._tape_native')
    image = np.random.default_rng(15).integers(-510, 511, (63, 91), dtype=np.int16)
    padded = cv2.copyMakeBorder(image, 20, 20, 20, 20, cv2.BORDER_REFLECT_101)
    weak = np.uint8(np.random.default_rng(16).random(image.shape) < .4) * 255
    expected = np.zeros(image.shape, bool)
    cache = {}
    for left, right in _TAPE_GROUPS:
        expected |= ((_tape_response(padded, image.shape, left, cache) >= 7.)
                     & (_tape_response(padded, image.shape, right, cache) >= 7.))
    expected &= weak != 0
    actual = np.frombuffer(native.ridges(padded, weak, _TAPE_GROUPS), np.uint8).reshape(image.shape)
    np.testing.assert_array_equal(actual, expected)
    np.testing.assert_array_equal(
        np.frombuffer(native.ridges(padded, np.zeros_like(weak), _TAPE_GROUPS), np.uint8), 0,
    )
    with pytest.raises(ValueError):
        native.ridges(padded[:, :-1], weak, _TAPE_GROUPS)
