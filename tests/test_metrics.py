import numpy as np
import pandas as pd

from mpc_quad.metrics import compute_metrics


def frame(t, err=0.0, **over):
    n = len(t)
    d = {"t": t, "x": err, "y": 0.0, "z": 0.0, "x_ref": 0.0, "y_ref": 0.0, "z_ref": 0.0,
         "phi": 0.1, "theta": 0.0, "psi": 0.0, "phi_ref": 0.0, "theta_ref": 0.0, "psi_ref": 0.0,
         "U1": 10.0, "U2": 0.5, "U3": -0.7, "U4": 0.1, "solve_time": 0.002}
    d.update(over)
    return pd.DataFrame({k: np.broadcast_to(v, n) for k, v in d.items()})


def test_constant_error_and_effort():
    t = np.linspace(0, 20, 201)
    m = compute_metrics(frame(t, err=0.2))
    assert np.isclose(m["rmse_3d"], 0.2) and np.isclose(m["rmse_x_after10s"], 0.2)
    assert np.isclose(m["final_err_3d"], 0.2)
    assert np.isclose(m["rmse_phi_after10s"], 0.1) and np.isclose(m["rmse_psi_after10s"], 0)
    assert np.isclose(m["solve_ms_median"], 2) and np.isclose(m["solve_ms_p99"], 2) and m["max_abs_U3"] == 0.7
    assert m["n_samples"] == 201 and m["duration_s"] == 20


def test_nan_first_row_nonuniform_time():
    t = np.sort(np.r_[0, np.random.default_rng(0).uniform(0.01, 20, 300)])
    df = frame(t, err=np.where(t < 5, 1.0, 0.0))
    df.iloc[0, 1:] = np.nan
    m = compute_metrics(df)
    assert m["rmse_3d_after10s"] == 0 and m["max_err_3d_after10s"] == 0
    assert m["rmse_3d"] > 0


def test_finished_rows_dropped():
    t = np.linspace(0, 20, 201)
    fin = (t > 15).astype(float)
    m = compute_metrics(frame(t, err=np.where(t > 15, 5.0, 0.2), finished=fin))
    assert np.isclose(m["rmse_3d"], 0.2) and np.isclose(m["max_err_3d_after10s"], 0.2)
    assert m["completed"] and np.isclose(m["duration_s"], 15)


def test_aborted_run():
    t = np.linspace(0, 5, 51)
    m = compute_metrics(frame(t, err=0.2, finished=0.0))
    assert not m["completed"] and np.isclose(m["duration_s"], 5)
    assert np.isnan(m["rmse_3d_after10s"]) and np.isnan(m["max_err_3d_after10s"])


def test_yaw_rmse_with_nan_phi_theta_refs_and_wrap():
    t = np.linspace(0, 20, 201)
    df = frame(t, phi_ref=np.nan, theta_ref=np.nan, psi=0.2)
    m = compute_metrics(df)
    assert np.isnan(m["rmse_phi_after10s"]) and np.isclose(m["rmse_psi_after10s"], 0.2)
    m = compute_metrics(frame(t, phi_ref=np.nan, theta_ref=np.nan, psi=2 * np.pi))
    assert np.isclose(m["rmse_psi_after10s"], 0, atol=1e-9)


def test_validity_flags():
    t = np.linspace(0, 20, 201)
    st = np.where(np.arange(201) % 20 == 5, 0.03, 0.002)  # 10 slow steps
    rc = np.where(t > 8, 1, 0)
    m = compute_metrics(frame(t, reset_counter=rc, solve_time=st))
    assert m["ekf_resets"] == 1 and np.isclose(m["frac_over_20ms"], 10 / 201) and m["valid"] is False
    assert compute_metrics(frame(t, reset_counter=0))["valid"] is True


def test_continuous_ref_metric():
    from mpc_quad.trajectory import generate
    tr = generate(1)
    t = np.linspace(0, 40, 801)
    p = {a: np.interp(t, tr.t, getattr(tr, a)) for a in "xyz"}
    held = {f"{a}_ref": getattr(tr, a)[np.ceil(t / 0.4).astype(int)] for a in "xyz"}  # held next waypoint
    df = frame(t, **{**p, **held})
    m = compute_metrics(df, traj_id=1)
    assert m["rmse_3d_cont_after10s"] < 1e-9 and m["max_err_3d_cont_after10s"] < 1e-9
    assert m["rmse_3d_after10s"] > 0.01
    assert "rmse_3d_cont_after10s" not in compute_metrics(df)
