import pytest

from robot_test import isolated_ros


@pytest.fixture(scope='session', autouse=True)
def ros():
    with isolated_ros():
        yield
