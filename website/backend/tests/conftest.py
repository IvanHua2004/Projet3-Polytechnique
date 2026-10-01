"""Fixtures shared by the backend tests.

main.py monkey patches the standard library through eventlet at import time,
so it is imported once here, at collection, rather than inside each test.
"""

import pytest

from main import app as flask_app


@pytest.fixture
def client():
    """A Flask test client. No server, no socket, no eventlet hub."""
    with flask_app.test_client() as test_client:
        yield test_client
