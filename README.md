<h1 align="center">DB-TSDF: Directional Bitmask-based Truncated Signed Distance Fields for Efficient Volumetric Mapping</h1>

<h3 align="center">
  Accepted at the <a href="https://2026.ieee-icra.org/">IEEE International Conference on Robotics and Automation (ICRA) 2026</a>
</h3>

<p align="center">
  <a href="https://robotics-upo.github.io/DB-TSDF/"><img src="https://img.shields.io/badge/Project-Website-007acc?style=flat" alt="Project Website"></a>
  <a href="https://youtu.be/yqLLAqjWyFM"><img src="https://img.shields.io/badge/YouTube-Video-red?style=flat&logo=youtube" alt="YouTube Video"></a>
  <a href="https://arxiv.org/abs/2509.20081"><img src="https://img.shields.io/badge/arXiv-Paper-b31b1b?style=flat&logo=arxiv" alt="arXiv Paper"></a>
</p>


**DB-TSDF** presents a high-efficiency, CPU-only framework for volumetric mapping. It utilizes a novel directional bitmask-based integration scheme to incrementally fuse LiDAR data into a dense voxel grid.

Key features include:
- **Directional Kernels:** Efficiently model beam geometry and occlusion in 3D.
- **Bitmask Encoding:** Ensures constant-time updates per scan, independent of grid resolution.
- **High Performance:** Multi-threaded C++ implementation fully integrated with ROS 2.

The design prioritizes predictable runtime and high-resolution reconstruction, making it an ideal solution for robotic platforms with limited GPU resources. 

![Example reconstruction](docs/media/college_tittle.png)




## 1. Prerequisites

Before you begin, make sure you have ROS 2 Humble and Ubuntu 22.04 (or higher) installed on your system. These are the core requirements for the project to run smoothly. If you haven't installed ROS 2 Humble yet, follow the official [installation guide](https://docs.ros.org/en/humble/Installation.html) for your platform. This guide will walk you through all the necessary steps to set up the core ROS 2 environment on your system. 


 

## 2. Installation

### Option A — Docker (recommended)
The `Dockerfile` is self-contained: it installs ROS 2 Humble and every
dependency and builds the checked-out source with `colcon`. Fastest way to a clean,
reproducible setup.

   ```bash
   git clone -b atak https://github.com/gglaspell/DB-TSDF.git
   cd DB-TSDF
   docker build -t db_tsdf_ros2:humble \
     --build-arg USER_UID=$(id -u) \
     --build-arg USER_GID=$(id -g) .
   xhost +local:docker   # allow GUI apps like RViz
   docker run -it \
     --env="DISPLAY" \
     --env="QT_X11_NO_MITSHM=1" \
     --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
     --name db_tsdf_container \
     db_tsdf_ros2:humble
   ```

To resume the same container later: `docker start -ai db_tsdf_container`.

### Option B — Local ROS 2 workspace
Clone into the `src` folder of a ROS 2 workspace and build with `colcon`:

   ```bash
   mkdir -p ~/ros2_ws/src
   cd ~/ros2_ws/src
   git clone -b atak https://github.com/gglaspell/DB-TSDF.git
   cd ~/ros2_ws
   rosdep install --from-paths src --ignore-src -r -y
   colcon build
   source install/setup.bash
   ```

 

## 3. Running the Code

The launch system uses a single main launch file (`mapper_launch.py`) and a config argument that selects which dataset configuration to load (e.g., `mai` loads `mai.yaml` and `mai.rviz`).

### Quick start with a test dataset

1. Download a ready-to-play MaiCity sequence. The script fetches the official archive, converts it from ROS 1 to rosbag2 and removes every intermediate file, leaving the dataset at `datasets/mai_city/<sequence>/` (path printed on completion):
   ```bash
   ./src/db_tsdf/scripts/download_test.sh        # sequence 01 only — quick test (~215 MB)
   ./src/db_tsdf/scripts/download_mai_city.sh    # all sequences (~3.4 GB)
   ```

2. Launch DB-TSDF with the matching config. RViz will open and the node will wait for data:
   ```bash
   ros2 launch db_tsdf mapper_launch.py config:=mai
   ```

   The launch file uses the faster 16-bit distance-mask backend by default. To
   run the 32-bit backend with the same configuration:
   ```bash
   ros2 launch db_tsdf mapper_launch.py config:=mai mask_bits:=32
   ```
   The 32-bit voxel layout occupies 8 bytes instead of 4, so size
   `tdf_max_cells` for the available memory.

3. In a second terminal, play the dataset back:

   For the Docker container, open one with:
   ```bash
   docker exec -it db_tsdf_container bash
   ```

   and run it with:
   ```bash
   ros2 bag play ~/ros2_ws/datasets/mai_city/01
   ```


 


## 4. Configuration

The system is highly configurable via YAML parameters. (e.g., `config/college.yaml`).
The `mask_bits` launch argument selects either the 16-bit (default) or 32-bit
executable; it is not a ROS parameter and cannot be changed after startup.

### Core Parameters
| Parameter | Type | Description | Default |
| :--- | :---: | :--- | :---: |
| `in_cloud` | `string` | Input PointCloud2 topic | `/os_cloud_node/points` |
| `fixed_frame_id` | `string` | TF target used to integrate the TSDF; set to `map` for geo-referenced mapping | unset (uses `odom_frame_id`) |
| `odom_frame_id` | `string` | Legacy fixed-frame fallback | `odom` |
| `use_tf` | `bool` | Enable/Disable TF transformations | `True` |
| `in_gps_topic` | `string` | Incoming GNSS/TAK `NavSatFix` topic | `/gps/fix` |
| `out_gps_topic` | `string` | Retained valid-fix output for a TAK bridge | `/current_gps_fix` |
| `geo_origin_*` | parameters | Explicit WGS-84/ENU map datum used in export metadata | disabled |
| `verbose_init` | `bool` | Full parameter dump + kernel preview at startup | `False` |

### Grid Definition
| Parameter | Type | Description | Default |
| :--- | :---: | :--- | :---: |
| `tdf_grid_res` | `float` | Voxel side length in meters | `0.05` |
| `tdf_max_cells` | `int` | Max active cells in hash table | `75000` |
| `tdfGridSizeX/Y*_low/high` | `float` | Horizontal volume boundaries | `+/-100` |
| `tdfGridSizeZ_low/high` | `float` | Vertical volume boundaries | `-10 / +50` |

### Integration Kernel
| Parameter | Type | Description | Default |
| :--- | :---: | :--- | :---: |
| `kernel_size` | `int` | Kernel size (odd number) | `7` |
| `bins_az` / `bins_el` | `int` | Angular discretization | `60` |
| `occ_min_hits` | `int` | Min measurements to mark occupied | `50` |




## 5. Output Data and Services

The node provides `std_srvs/srv/Trigger` services to export the reconstructed map and query its configured geo-origin. Each export runs in the background and writes its output relative to the directory the node was launched from. A retained valid-fix GPS topic is also published for an external TAK bridge.

| Service / Topic | Output | Description |
| :--- | :--- | :--- |
| `/save_grid_pcd` | `grid_data.pcd` | Occupied-voxel point cloud (PCD) |
| `/save_grid_ply` | `grid_data.ply` | Occupied-voxel point cloud (PLY) |
| `/save_grid_csv` | `grid_data_csv/` | Per-cell voxel data (CSV + PLY), one file pair per allocated subgrid cell |
| `/save_grid_mesh` | `mesh.stl` | Surface mesh extracted with Marching Cubes |
| `/save_grid_atak_zip` | `atak_mesh.zip` | Colored OBJ/MTL for ATAK, plus `.xyz`/`.prj` georeference sidecars when GNSS + heading are available (see below) |
| `/get_geo_origin` | JSON in response.message | Immutable WGS-84/ENU datum, frame IDs, and latest valid fix |
| `out_gps_topic` | `sensor_msgs/NavSatFix` (latched) | Latest valid fix for a downstream ATAK/TAK bridge |

```bash
ros2 service call /save_grid_pcd  std_srvs/srv/Trigger "{}"
ros2 service call /save_grid_ply  std_srvs/srv/Trigger "{}"
ros2 service call /save_grid_csv  std_srvs/srv/Trigger "{}"
ros2 service call /save_grid_mesh std_srvs/srv/Trigger "{}"
ros2 service call /save_grid_atak_zip std_srvs/srv/Trigger "{}"
ros2 service call /get_geo_origin std_srvs/srv/Trigger "{}"
```

### ATAK export and georeferencing

`/save_grid_atak_zip` writes `atak_mesh.obj` and `atak_mesh.mtl`. If a georeference is available it also writes `atak_mesh.xyz` (`easting northing 0`; the altitude is always written as zero because ATAK renders ground at Z = 0) and `atak_mesh.prj` (WKT1 for the WGS84 UTM zone), and zips everything into `atak_mesh.zip`. The same format was verified against ATAK. The service response states whether the zip is georeferenced.

Georeference inputs (all optional):

| Input | Default | Purpose |
| :--- | :--- | :--- |
| `in_navsat_topic` | `/ekf/llh_position` | `sensor_msgs/NavSatFix`, position of the GNSS/IMU body frame |
| `in_heading_topic` | `/ekf/dual_antenna_heading` | `geometry_msgs/PoseWithCovarianceStamped`, yaw only |
| TF `odom` -> body frame | `imu_link` (or the message `frame_id`) | Links the GNSS pose to the map frame |
| `datum_*` parameters | disabled | Manual fallback when no GNSS is available (e.g. bag playback) |

`atak_georef_mode` selects the behavior: `auto` (default) falls back to OBJ/MTL only when data is missing, `off` never georeferences, and `required` makes the service fail instead of writing an un-georeferenced zip.

Notes:
- The heading is read as ENU or NED according to the driver's `use_enu_frame` parameter (queried from `driver_node_name`). If it cannot be read, `heading_frame_convention` is used (default `ENU`).
- The mesh is rotated into UTM grid axes (true heading corrected by meridian convergence) and recentred horizontally on its centroid; the `.xyz` anchor is that centroid in UTM (altitude 0). Vertically the lowest mesh point is placed at local Z = 0, so the mesh rests on ATAK's ground plane.
- The `.xyz` altitude is always written as `0` so the mesh sits on ATAK's ground plane; GNSS/datum altitude is not exported (it is still logged at export time).
- Known limitation: the GNSS reference point is assumed to coincide with its TF frame (no lever-arm correction). See the `TODO(lever-arm)` comment in `navSatCallback()`.
- Requires the `zip` command-line tool.

### Publish survey meshes to a shared directory

Set `atak_products_dir` to the directory where consumers read completed mesh
archives. Give the mapper write access to that directory and run it from a
separate writable directory for its local export files. With this parameter
set, either `/save_grid_atak_zip` or `/db_tsdf/export_survey_mesh` publishes a
uniquely named ZIP when the export finishes.

To request an export from a client in the same ROS domain, run

```bash
ros2 service call /db_tsdf/export_survey_mesh std_srvs/srv/Trigger "{}"
```

The acknowledgement names the ZIP to look for in `atak_products_dir`. Set
`atak_georef_mode` to `required` when the archive must include placement data.

## 6. Geo-referenced ATAK/TAK workflow

For live mapping, use `robot_localization` to derive `map -> odom` from the
GNSS fix, IMU, and local odometry. Configure DB-TSDF with
`fixed_frame_id: map` and the same explicit WGS-84 datum used by the GNSS
pipeline. The `georeference_launch.py` launch file provides the
`navsat_transform_node` plus global-EKF half of that pipeline; it expects a
local estimator to already provide `odom -> base_link` and local odometry.

The detailed frame contract, launch command, datum conventions, and ATAK bridge
boundary are in [docs/GEOREFERENCE_AND_ATAK.md](docs/GEOREFERENCE_AND_ATAK.md).
Use `use_sim_time:=false` with live GNSS/TF; the dataset launch default remains
`true` for bag playback.

 

<p align="right">(<a href="#readme-top">back to top</a>)</p>
## Citation
If you use DB-TSDF in your research, please cite our paper:

```bibtex
@inproceedings{maese2026dbtsdf,
  title={DB-TSDF: Directional Bitmask-based Truncated Signed Distance Fields for Efficient Volumetric Mapping},
  author={Maese, Jose E. and Caballero, Fernando and Merino, Luis},
  booktitle={2026 IEEE International Conference on Robotics and Automation (ICRA)},
  year={2026}
}
```

 


## Acknowledgements

![Logos](docs/media/fondos_proyectos.png)

This work was supported by the grants PICRA 4.0 (PLEC2023-010353), funded by the Spanish Ministry of Science and Innovation and the Spanish Research Agency (MCIN/AEI/10.13039/501100011033); and INSERTION (PID2021-127648OB-C31), funded by the "Agencia Estatal de Investigación - Ministerio de Ciencia, Innovación y Universidades" and the "European Union NextGenerationEU/PRTR".
