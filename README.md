# KISS-ICP on KITTI with ROS 2

Replication of [KISS-ICP](https://github.com/PRBonn/kiss-icp) (Vizzo et al., RA-L 2023) on sequence 04 of the KITTI odometry benchmark, and an experiment on the voxel size of its map. Coursework for *Introduction to Robotics and Intelligent Systems*.

| KITTI 04 | Translational error | ATE RMSE | RPE RMSE (per scan) |
|:--|--:|--:|--:|
| Paper, Table VI | 0.36 % | – | – |
| This repository, KISS-ICP v1.3.0 | 0.385 % | 0.243 m | 2.45 cm |

The authors' own Python program also gives 0.385 % in v1.3.0. Its releases up to v0.4.0 give 0.354–0.357 %, and the error rises to 0.390 % with v1.0.0, so the difference to the paper comes from the software version.

![Estimated trajectory against ground truth](figures/trajectory.png)

## Reproduce the run

Tested on Ubuntu 22.04 (WSL 2) with ROS 2 Humble. You need about 2 GB of disk space.

**1. Python tools.** The CMake of Ubuntu 22.04 (3.22) is too old for KISS-ICP's dependencies, so a newer one is installed here too.

```bash
git clone https://github.com/bethe19/kiss-icp-kitti-ros2 && cd kiss-icp-kitti-ros2
python3 -m venv --system-site-packages data/venv
source data/venv/bin/activate
pip install -r requirements.txt
```

**2. KISS-ICP**, in the same terminal, so that the newer CMake is used:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
git clone --branch v1.3.0 https://github.com/PRBonn/kiss-icp ~/ros2_ws/src/kiss-icp
(cd ~/ros2_ws && colcon build --packages-select kiss_icp --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3)
```

If your workspace is not `~/ros2_ws`, set `KISS_WS` to its path.

**3. Data.** This fetches only the chosen sequence (0.55 GB) from the 85 GB KITTI archive, and continues where it stopped if interrupted:

```bash
python3 scripts/download_kitti.py 04
```

**4. Run and evaluate:**

```bash
scripts/run.sh 04 default
python3 scripts/evaluate.py 04 results/04/default.tum
python3 scripts/plot.py 04 --out figures
```

The last line of `evaluate.py` should show `kitti_trans_pct=0.3853` and `ate_rmse_m=0.2432`. The errors are the same in every run; the times depend on your computer.

**5. Voxel-size experiment** (15 runs, about 15 minutes on a laptop):

```bash
scripts/sweep_voxel.sh 04
```

## Watch it in RViz

Start RViz with `config/kitti.rviz` in one terminal, and in another:

```bash
DEBUG_CLOUDS=true PLAYER_ARGS="--paths --rate 10" scripts/run.sh 04 rviz
```

RViz needs the same transport as the run: `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/fastdds_shm.xml` before you start it.

## Three things that are easy to miss

- **Scans can disappear without an error.** A KITTI scan is 2 MB and KISS-ICP subscribes with best-effort QoS. With the default UDP buffer no scan arrived here. `config/fastdds_shm.xml` sends them through shared memory instead.
- **The ROS 2 node does not correct the KITTI scans.** The authors' Python loader rotates each point by 0.205° vertically. `scripts/kitti_player.py` does the same. Without it the error is 0.93 % (`PLAYER_ARGS=--no-correction`).
- **`deskew` is off** in `config/kitti.yaml`, because the benchmark scans are already motion compensated.

## Contents

| Path | What it is |
|:--|:--|
| `config/` | KISS-ICP parameters, Fast DDS profile, RViz layout |
| `scripts/kitti_player.py` | Publishes the scans one by one and saves the trajectory and the time per scan |
| `scripts/evaluate.py`, `kitti_io.py`, `plot.py` | ATE and RPE (with [evo](https://github.com/MichaelGrupp/evo)), KITTI metric, figures |
| `scripts/compare_versions.sh` | Runs several releases of the authors' Python program; expects one virtual environment per release in `data/kiss_<version>` |
| `scripts/record.sh` | Makes the screen recording on a virtual display |
| `results/04/` | Trajectories (`.tum`), times per scan (`.ms`), node logs, `part3.csv` and `voxel_sweep.csv` |

## Credits

KISS-ICP is by Vizzo et al. (MIT licence). The KITTI data is by Geiger, Lenz and Urtasun (CC BY-NC-SA 3.0) and is not included here, except for the ground-truth trajectory of sequence 04, converted to the lidar frame.
