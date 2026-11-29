import numpy as np
import pandas as pd

from mpc_quad.metrics import cont_error
from mpc_quad.trajectory import generate


def test_cont_error_synthetic():
    tr = generate(3)
    t = np.array([0.0, 1.0, 2.0, 3.0])
    ref = np.stack([np.interp(t, tr.t, a) for a in (tr.x, tr.y, tr.z)], 1)
    df = pd.DataFrame({"t": t, "x": ref[:, 0] + 0.3, "y": ref[:, 1], "z": ref[:, 2] + 0.4, "finished": [0, 0, 0, 1]})
    tt, e = cont_error(df, 3)
    assert len(tt) == 3  # finished row dropped
    np.testing.assert_allclose(e, 0.5)
