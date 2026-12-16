import pytest

from ardumorph import predict, upset


def pytest_configure(config):
    config.addinivalue_line("markers", "upset: runs the large-disturbance check of a tailsitter tune in predict (slow)")


@pytest.fixture(autouse=True)
def _no_upset_check(request, monkeypatch):
    """predict on a tailsitter flies the large-disturbance check (about a minute). Tests that are not marked upset tune with
    no rate P floor and no check; tests/test_upset.py covers the check."""
    if request.node.get_closest_marker("upset") is None:
        monkeypatch.setattr(predict, "UPSET_CHECK", False)


@pytest.fixture(autouse=True)
def _serial_check(monkeypatch):
    """cli.main turns on the worker processes of the check (upset.use_workers) for the rest of the process: each test starts
    serial, and a test that wants workers sets upset.WORKERS itself."""
    monkeypatch.setattr(upset, "WORKERS", 1)
