# NMPC setup (acados, macOS arm64)

Pinned: acados v0.5.3, casadi 3.8 (PyPI). Everything lives in gitignored `third_party/` and `build/`.

```sh
git clone --depth 1 --branch v0.5.3 --recursive --shallow-submodules https://github.com/acados/acados.git third_party/acados
cd third_party/acados && mkdir build && cd build
cmake -DACADOS_WITH_QPOASES=OFF -DBLASFEO_TARGET=ARMV8A_APPLE_M1 -DCMAKE_BUILD_TYPE=Release .. && make install -j8
# t_renderer: no prebuilt in the auto-download for this tag on arm64 -> fetch manually
curl -L -o ../bin/t_renderer https://github.com/acados/tera_renderer/releases/download/v0.2.1/t_renderer-v0.2.1-osx-arm64 && chmod +x ../bin/t_renderer
cd ../../..
uv sync --extra nmpc && uv pip install -e third_party/acados/interfaces/acados_template
```

Per shell: `source scripts/acados_env.sh` (sets `ACADOS_SOURCE_DIR`, `DYLD_LIBRARY_PATH`, and `SDKROOT`: the Command Line Tools
27.2 SDK's `libSystem.tbd` is rejected by the linker, so the generated solver is linked against the Xcode 15.2 SDK).
`uv sync` drops the editable acados_template; re-run the `uv pip install -e` after it.
macOS `nice` is a SIP-protected binary and strips `DYLD_LIBRARY_PATH`, so `nice -n 19 uv run ...` cannot load acados; set the
variable inside: `nice -n 19 sh -c "DYLD_LIBRARY_PATH=$ACADOS_SOURCE_DIR/lib exec .venv/bin/python ..."`.

First `NMPC(...)` generates and compiles C code into `build/acados_nmpc/` (cached; delete to regenerate after changing
the model/cost). Run: `uv run python -m mpc_quad.nmpc_sim --traj 1 --tau 0.07 --pred 2 --cap 1.0 --out results/nmpc_offline/traj1` (flags match the deployed Gazebo node and the committed results), tests: `uv run pytest tests/test_nmpc.py`.
