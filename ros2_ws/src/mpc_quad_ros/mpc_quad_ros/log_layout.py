"""Column layout of /mpc/log (Float64MultiArray); same names/order as the repo's data.csv, plus omegas and finished.

Row k = measured state k (t = k*Ts) with the refs, U, solve_time, omegas and finished of the controller call that
produced the command applied to reach it (call k-1; NaN in row 0): the same pairing as sim.to_frame, so RMSE vs
the *_ref columns is directly comparable. solve_time covers the latency predictor and the controller step."""
LOG_COLUMNS = (
    ["t"] + "u v w p q r x y z phi theta psi".split()
    + [f"{k}_ref" for k in "x y z xd yd zd phi theta psi".split()]
    + [f"U{j}" for j in range(1, 5)] + ["solve_time"] + [f"omega{j}" for j in range(1, 5)] + ["finished"]
    + ["reset_counter"]  # odometry reset_counter of the state row; run-quality guard (metrics.py `valid`)
)
