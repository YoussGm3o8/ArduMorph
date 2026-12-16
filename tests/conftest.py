import pytest

from ardumorph import predict


def pytest_configure(config):
    config.addinivalue_line("markers", "upset: runs the large-disturbance check of a tailsitter tune in predict (slow)")


@pytest.fixture(autouse=True)
def _no_upset_check(request, monkeypatch):
    """predict on a tailsitter flies the large-disturbance check (about a minute). Tests that are not marked upset tune with
    no rate P floor and no check; tests/test_upset.py covers the check."""
    if request.node.get_closest_marker("upset") is None:
        monkeypatch.setattr(predict, "UPSET_CHECK", False)
