# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Code of "ASAP: Automated Sequence Planning for Complex Robotic Assembly with Physical Feasibility" (ICRA 2024, arXiv 2309.16909). Assembly sequences are found by disassembly: a tree search removes one part at a time and checks each removal in the RedMax rigid-body simulator (path of the moved part, then stability of the rest under gravity with a limited number of held parts). C++ simulator with a pybind11 module `redmax_py`, planners in Python. No unit tests, linter or CI.

## Install and run

```bash
pip install numpy networkx matplotlib scipy pyglet rtree sortedcontainers tqdm trimesh torch torch_geometric seaborn ikpy pyquaternion
pip install torch_sparse torch_scatter            # after torch
cd simulation && python setup.py install          # builds redmax_py (CMake, C++11, OpenGL/GLFW; needs git: libigl fetches Eigen)
python test_sim/test_simple_sim.py --model box/box_stack --steps 2000      # opens a viewer until it is closed
python plan_sequence/run_seq_plan.py --dir beam_assembly --id original --planner dfs --generator heur-out \
    --max-gripper 2 --base-part 6 --log-dir logs/beam_seq --early-term
python plan_sequence/play_logged_plan.py --log-dir logs/beam_seq/dfs-heur-out/s0/original/ \
    --assembly-dir assets/beam_assembly/original --result-dir results/beam_seq/ --save-all
python plan_sequence/run_seq_plan_batch.py ... ; python plan_sequence/check_success_rate_batch.py --log-dir <log>/g<N> [--budget N]
```

Test set (240 assemblies, 124 MB) and pretrained network (20 MB): `people.csail.mit.edu/yunsheng/ASAP/`. The meshes of the test set are already subdivided (edges up to 0.5). `assets/subdivide_batch.py` needs `--max-edge`, which the README command does not show.

## Architecture

- `simulation/redmax`: simulator (penalty contact on signed distance fields, implicit Euler), `python_interface.cpp` the binding, `opengl_viewer` the GLFW viewer that also records frames.
- `plan_sequence/planner`: node selection. `base.py` has the search loop `plan()`; `dfs.py`, `beam.py`; `random.py` (`randseq`) evaluates random permutations and has its own loop.
- `plan_sequence/generator`: part selection. `heur-out` (outside first), `heur-vol` (small first), `rand`, `learn` (GATv2 network in `network/`, weights downloaded at first use).
- `plan_sequence/feasibility_check.py`: `check_assemblable` (6 axis directions) and `get_stable_plan_1pose_serial` (greedy choice of held parts, Algorithm 2 of the paper). `physics_planner.py` has the simulations and all thresholds. `stable_pose.py` proposes the poses.
- `plan_robot`: grasp and xArm7 motion planning (`--plan-grasp`, `--plan-arm`). `plan_path`: path planning in free space.

Things to know:
- `--max-gripper N` counts the gripper that moves the part, so at most N-1 parts are held (`_simulate` in `planner/base.py`).
- `--budget` counts evaluated (part, pose) pairs. With `--early-term` a run with budget 400 also gives the result for budget 50: `check_success_rate_batch.py --budget 50` uses the logged `n_eval`.
- One path simulation stops after `MAX_TIME = 60` s of wall-clock time, so a slow or busy computer can change results.
- Planners write `.sdf` files beside the meshes; parallel runs on the same assembly should find them already there.
- `parallel_execute` waits forever if a worker process dies: give batch runs a time limit.

## Docker

`Dockerfile` (usage in its header): Python 3.8 with the versions of `environment.yml`, CPU torch, Xvfb and Mesa for the viewer. No GPU needed.

```bash
docker build -t asap . && docker run --rm asap          # docker/demo/run_demo.sh, ends with [demo] RESULT
docker run --rm -v <data>/test_assembly:/asap/assets/test_assembly -v <out>:/out asap bash docker/demo/benchmark.sh
```
- `docker/demo/sim_test.py` runs the README simulation test without a user and checks the rest heights.
- `docker/demo/benchmark.sh` runs the authors' batch scripts on a subset of the test set chosen by `select_assemblies.py`; `prepare.py` first computes the distance fields and downloads the network.
- `docker/suggested_fixes.patch`: tested fixes for upstream (arguments of the random planner, memory of deleted simulations, `--early-term`); not applied in the image.
