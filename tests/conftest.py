import numpy as np
import pytest


@pytest.fixture(autouse=True)
def numpy_raises_on_float_errors():
    """Turn NumPy divide-by-zero, overflow and invalid (NaN) results into errors.

    By default NumPy only warns and carries inf/NaN on, which can silently
    corrupt poses and map points.
    """
    with np.errstate(all="raise"):
        yield
