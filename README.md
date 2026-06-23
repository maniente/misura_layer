# `misura_layer` ROS 2 Humble Package

`misura_layer` is a high-performance, real-time perception and measurement package developed for **Robotic 3D Concrete Printing (3DCP)**. The package processes depth imagery and point clouds to track the extruded concrete layer's centerline and tangent vector in real-time, extracts cross-sectional profiles, and computes the layer width. This feedback loop is essential for closed-loop quality control and adaptive extrusion systems.

---

## 1. Algorithm Deep Dive

The perception pipeline is split into two primary tasks: **layer tracking and tangent estimation** (implemented in `layer_tangent_tracker_node`), followed by **cross-sectional extraction and width measurement** (implemented in `profile_measurement_node`).

### 1.1 Layer Tangent Tracker Node Algorithm

The tracking node processes raw float depth images (typically from an RGB-D camera or depth sensor) at high frame rates to trace the centerline of the printed concrete bead.

```mermaid
flowchart TD
    A[Depth Image Callback] --> B[Project Nozzle 3D to 2D]
    B --> C{Fixed Seed Angle?}
    C -- Yes --> D[Select Seed Point at Fixed Angle]
    C -- No --> E{Previous Centerline Valid?}
    E -- Yes --> F[Guided Seed Search: Project shifted previous centerline]
    E -- No --> G[Arc Search: 180° semi-circle search ring]
    F --> H[Find Min Depth pixel in search sector]
    G --> H
    D --> I[Extract 80x80 ROI around Seed Point]
    H --> I
    I --> J[Run cv::floodFill on Depth ROI]
    J --> K[Zhang-Suen Thinning to extract Skeleton]
    K --> L[BFS from Seed-adjacent pixel to find Longest Path]
    L --> M[Project 2D skeleton to 3D Centerline using Pinhole Model]
    M --> N[Compute Cumulative Arc Length & locate Target Point]
    N --> O[Extract Local Window around Target Point]
    O --> P[Fit 3D Plane via SVD & project to 2D plane]
    P --> Q[Geometric Model Fitting: Line, Arc, or Split models]
    Q --> R[Compute analytical Tangent & transform to 3D]
    R --> S[Apply EMA Filtering & compute Target Orientation]
    S --> T[Publish Target Pose & Broadcast TF Frame]
    T --> U[3D Crop Box around Target Pose]
    U --> V[Project Box to 2D Bounding Box & extract pixels]
    V --> W[Transform crop points to Target Frame & flatten X=0]
    W --> X[Publish Flattened Cross-Section Point Cloud]
```

#### Step 1: Nozzle Projection (3D to 2D)
The camera is mounted at a known, static transformation relative to the nozzle (`ugello_link`). The 3D position of the nozzle $(X_N, Y_N, Z_N)$ in the camera frame is projected onto the 2D image plane using the pinhole camera model:
$$u_N = \frac{X_N \cdot f_x}{Z_N} + c_x, \quad v_N = \frac{Y_N \cdot f_y}{Z_N} + c_y$$
where $f_x, f_y$ are the camera focal lengths, and $c_x, c_y$ represent the optical center.

#### Step 2: Seed Point Search & Refinement
To segment the printed layer, the algorithm requires a "seed point" located on the bead surface. A circular search ring is defined around $(u_N, v_N)$ using the physical nozzle radius $R_N$ and a search margin $\delta_{\text{margin}}$:
$$r_{\text{inner}} = \frac{R_N \cdot f_x}{Z_N}, \quad r_{\text{outer}} = \frac{(R_N + \delta_{\text{margin}}) \cdot f_x}{Z_N}$$
To find the seed point, the node checks pixels in this ring:
* **Guided Search**: If a previous tracking path is available (within $0.5$ seconds), the nozzle's forward displacement is estimated using the print speed ($\approx 300\text{ mm/s}$) and the callback time delta $\Delta t$. The previous centerline points are shifted backward along the tangent, projected to the image, and used to calculate a target direction $\theta_{\text{guided}}$. The search is restricted to a $\pm 30^\circ$ sector around this angle to prevent locking onto adjacent beads.
* **Unguided Search**: Falls back to an angular search within a $180^\circ$ semi-circular arc (defined by `search_half_y`) behind the printing direction.
* **Selection**: The pixel within the search sector that has the **minimum depth** (highest point on the bead) and is within the depth range $Z_N + \delta_{\text{depth\_offset}}$ is selected.

#### Step 3: Flood Fill Segmentation & Bridge Severing
An $80 \times 80$ pixel (or larger) Region of Interest (ROI) is cropped around the seed point. To isolate the continuous, printed concrete bead from background clutter and prevent segmentation leakage to adjacent beads, the node implements two configurable methods:

1. **Symmetric or Asymmetric Flood Fill**:
   * **Symmetric Mode** (`use_asymmetric_tolerance` = `false`): A fixed-range `cv::floodFill` is executed starting at the local seed coordinate. Pixels are added to the mask if their depth difference from the seed is within $\pm\text{depth\_tolerance\_m}$ (default: $3\text{ mm}$).
   * **Asymmetric Mode** (`use_asymmetric_tolerance` = `true`): Allows different thresholds for shallower vs. deeper deviations:
     * `depth_tolerance_low_m` defines the allowable deviation for pixels **shallower** (closer to the camera, corresponding to the concrete top profile).
     * `depth_tolerance_up_m` defines the allowable deviation for pixels **deeper** (further from the camera, corresponding to the concrete base/print bed). Setting this smaller (e.g., $1.5$–$2\text{ mm}$) prevents leakage across deep gaps/bridges between adjacent beads.

2. **Morphological Opening Filter** (`use_morphology` = `true`):
   * Applies a morphological opening operation (`cv::morphologyEx` with `cv::MORPH_OPEN`) on the segmented ROI mask using a structuring element of size `morphology_kernel_size` (default: 3x3).
   * Since the concrete bead is thick (15–20px wide in the image) and the leaking bridge connecting the two legs of a U-turn is very thin (1–3px wide), the erosion step completely erases the bridge while preserving the main beads. The subsequent dilation restores the beads to their original size, keeping them completely disconnected.
   * This guarantees that the BFS centerline tracking remains locked onto the active leg.

#### Step 4: Skeletonization & BFS Centerline Extraction
1. **Thinning**: The Zhang-Suen skeletonization algorithm (`cv::ximgproc::thinning`) is applied to the flood-filled binary mask to reduce the bead shape to a 1-pixel-wide skeleton.
2. **Breadth-First Search (BFS)**: The closest skeleton pixel to the nozzle seed point is chosen as the root. A BFS is executed to find the longest continuous path through the skeleton. This filters out short branch artifacts (spurs) and orders the skeleton pixels sequentially away from the nozzle.
3. **3D Projection**: The ordered 2D skeleton pixels $(u_i, v_i)$ are back-projected to 3D camera coordinates using their corresponding depth values $z_i$:
   $$X_i = \frac{(u_i - c_x) \cdot z_i}{f_x}, \quad Y_i = \frac{(v_i - c_y) \cdot z_i}{f_y}, \quad Z_i = z_i$$
   This yields a dense, ordered list of 3D points representing the layer centerline.

#### Step 5: True Arc Length & Target Evaluation
The 3D Euclidean distances between sequential centerline points are integrated to compute the cumulative path length. The target measurement point $P_{\text{target}}$ is located by interpolating along the path at a distance of `target_distance_m` (default: $3\text{ cm}$) from the nozzle.

#### Step 6: Model-Based Tangent Fitting
To filter out local concrete roughness, a local window of 3D centerline points (15 points on each side of $P_{\text{target}}$) is extracted:
1. **Plane Fitting**: A 3D plane is fit to the window points using Singular Value Decomposition (SVD) on their covariance matrix. The points are then projected onto this local 2D plane coordinate system $(u, v)$.
2. **Geometric Model Segmentation**: The 2D projected points are segmented and analyzed to find the best geometric representation. The algorithm fits and evaluates the following configurations:
   * Single Line ($L$)
   * Single Arc ($A$)
   * Split models: Line-Line ($LL$), Line-Arc ($LA$), Arc-Line ($AL$), Arc-Arc ($AA$)
   The configuration that minimizes the fitting error plus complexity and split penalties is selected:
   $$\text{Error}_{\text{total}} = \text{Error}_{\text{fit}} + N_{\text{splits}} \cdot \lambda_{\text{split}} + N_{\text{arcs}} \cdot \lambda_{\text{arc}}$$
3. **Tangent Calculation**: The analytical tangent vector of the winning model is computed at the target point's position. This 2D tangent is transformed back to the 3D camera frame.
4. **EMA Filtering**: To prevent orientation chatter, the tangent is smoothed over time using an Exponential Moving Average (EMA):
   $$\vec{T}_{\text{smooth}} = \text{normalize}\left(\alpha \cdot \vec{T}_{\text{current}} + (1 - \alpha) \cdot \vec{T}_{\text{previous}}\right) \quad (\alpha = 0.3)$$

#### Step 7: Dynamic Slice Crop Box Extraction
A local coordinate system (`layer_target_frame`) is defined at $P_{\text{target}}$, with its X-axis aligned with the smoothed 3D tangent, its Y-axis oriented across the bead width, and its Z-axis normal to the bead surface.
1. A 3D crop box is constructed in this local frame:
   * Thickness (along local X): `slice_thickness_m` ($1\text{ mm}$)
   * Width (along local Y): $2 \times$ `slice_width_m` ($70\text{ mm}$ total width)
   * Height (along local Z): $2 \times$ `slice_height_m` ($100\text{ mm}$ total height)
2. The 8 corners of this crop box are projected back into the camera image coordinates to find a 2D bounding box.
3. For all pixels within the 2D bounding box, their 3D coordinates are reconstructed and transformed into the `layer_target_frame`.
4. Points falling inside the 3D crop box boundaries are retained. Their local X coordinate is forced to `0.0`, flattening the points into a 2D cross-section. This flattened point cloud is published on `/misura/flattened_roi`.

---

### 1.2 Profile Measurement Node Algorithm

The measurement node processes the flattened point cloud `/misura/flattened_roi` in the local `layer_target_frame` to calculate the physical width of the layer.

```mermaid
flowchart TD
    A[Flattened ROI Cloud Callback] --> B[Voxel Grid Filter: 0.5mm leaf size]
    B --> C[Bin points along Y axis: step = 0.5mm]
    C --> D[Calculate average Z for each Y-bin]
    D --> E[Linearly interpolate empty bins & smooth Z profile]
    E --> F[Compute dZ/dY using Central Difference with dstep]
    F --> G[Double-pass Moving Average smoothing on derivative]
    G --> H[Locate Center Index Y = 0.0]
    H --> I[Search right and left for derivative > deriv_threshold]
    I --> J{Edges in scan shadow?}
    J -- Yes --> K[Backtrack towards center to last valid point]
    J -- No --> L[Validate edges]
    K --> L
    L --> M{Fallback needed?}
    M -- Yes --> N[Use outermost valid data points as edges]
    M -- No --> O[Validate jump against max_jump_mm]
    N --> O
    O --> P{Jump too large?}
    P -- Yes --> Q[Reject frame & increment counter]
    P -- No --> R[Apply EMA to edge Y and Z coordinates]
    Q --> S{Consecutive rejections > 15?}
    S -- Yes --> T[Reset EMA tracking state]
    S -- No --> U[Exit callback]
    T --> U
    R --> V[Compute Width = Y_right - Y_left]
    V --> W[Publish width to /misura/larghezza & feature points to /debug/feature_points]
```

#### Step 1: Voxel Grid Downsampling
The input cloud is downsampled using a Voxel Grid filter with a leaf size of $0.5\text{ mm}$ (`0.0005f`) to ensure a uniform point density and reduce sensor noise.

#### Step 2: Z-Profile Reconstruction (Binning & Interpolation)
The Y-axis (transverse to the bead) is divided into bins of size $\text{step}_y = 0.5\text{ mm}$ relative to the minimum Y value in the cloud.
1. The average Z (height) value of all points in each bin is calculated.
2. Bins without points (gaps due to camera occlusion or sensor dropouts) are filled using 1D linear interpolation between the nearest valid bins.
3. The resulting Z-profile is smoothed using a 3-tap box filter:
   $$Z^{\text{smoothed}}_i = \frac{Z_{i-1} + Z_i + Z_{i+1}}{3}$$

#### Step 3: Double-Pass Smoothed Central Difference Derivative
To locate the steep slopes at the layer edges, the first-order derivative $dZ/dY$ is calculated using a central difference step size `dstep` (default: 2 bins = $1.0\text{ mm}$):
$$\text{diffs}[i] = \frac{Z^{\text{smoothed}}_{i + d_{\text{step}}} - Z^{\text{smoothed}}_{i - d_{\text{step}}}}{2 \cdot d_{\text{step}} \cdot \text{step}_y}$$
To remove high-frequency noise from the derivative, a dual-pass moving average filter of radius 2 bins ($1.0\text{ mm}$ on each side) is applied. This processes the derivative through a Gaussian-like smoothing filter.

#### Step 4: Edge Point Search with Shadow Correction
1. The physical center index `center_idx` is calculated where $Y = 0.0$ (representing the nozzle center path).
2. **Right Edge Search**: The algorithm searches from `center_idx` to the right (positive Y). The first index where the absolute derivative $|\text{diffs}[i]|$ exceeds `deriv_threshold` is marked as the initial right edge.
3. **Left Edge Search**: The algorithm searches from `center_idx` to the left (negative Y). The first index where $|\text{diffs}[i]|$ exceeds `deriv_threshold` is marked as the initial left edge.
4. **Shadow Correction**: At the edges of the bead, sensor occlusion often creates data-less "shadow regions" where the depth is unmeasured. If the detected edge bin has no points in the raw profile ($\text{count}_z[i] = 0$), the algorithm backtracks towards `center_idx` until it finds a bin containing points ($\text{count}_z[i] > 0$). This keeps the detected edge on the actual bead boundary.
5. **Fallback**: If the profile is flat and no slope exceeds the derivative threshold, the algorithm defaults to the outermost valid bins that contain data.

#### Step 5: Outlier Rejection (Validation Gate) & Temporal Smoothing
1. The physical coordinates of the left and right edges are calculated:
   $$Y_{\text{left}} = Y_{\text{min}} + i_{\text{left}} \cdot \text{step}_y, \quad Y_{\text{right}} = Y_{\text{min}} + i_{\text{right}} \cdot \text{step}_y$$
2. The change in edge position relative to the previous frame is verified. If $|Y_{\text{left}} - Y_{\text{left, prev}}| > \text{max\_jump\_m}$ or $|Y_{\text{right}} - Y_{\text{right, prev}}| > \text{max\_jump\_m}$, the frame is rejected to prevent measurement glitches.
3. If frames are rejected consecutively for $> 15$ frames ($\approx 1\text{ s}$), the tracker resets its memory and accepts the next frame as a new baseline.
4. If the edge positions are valid, they are smoothed using an Exponential Moving Average (EMA):
   $$Y^{\text{smoothed}} = \alpha \cdot Y_{\text{raw}} + (1 - \alpha) \cdot Y^{\text{prev}}$$
   $$Z^{\text{smoothed}} = \alpha \cdot Z_{\text{raw}} + (1 - \alpha) \cdot Z^{\text{prev}}$$
5. The final layer width is calculated:
   $$\text{Width (mm)} = (Y^{\text{smoothed}}_{\text{right}} - Y^{\text{smoothed}}_{\text{left}}) \cdot 1000$$

---

## 2. Exhaustive File-by-File Analysis

| File Path | Component | Language / Format | Specific Responsibility & Internal Architecture |
| :--- | :--- | :--- | :--- |
| **`CMakeLists.txt`** | Build System | CMake | Defines compiler flags (`-Wall -Wextra -Wpedantic`), resolves external dependencies (ament_cmake, rclcpp, sensor_msgs, geometry_msgs, tf2, tf2_ros, tf2_sensor_msgs, tf2_geometry_msgs, tf2_eigen, pcl_conversions, std_msgs, cv_bridge, nav_msgs, OpenCV, PCL), compiles and links the 3 executable targets (`layer_tangent_tracker_node`, `profile_measurement_node`, `moving_average_node`), and manages installation paths. *Note: `misura_pc_node` compilation is commented out.* |
| **`package.xml`** | Build System | XML (Format 3) | Defines package metadata, versioning ($0.0.0$), maintainers, and lists buildtool and runtime dependencies required by ROS 2 Humble. |
| **`launch/misura_launch.py`**| Launch | Python | Launches the package nodes and dependencies: (1) `static_transform_publisher` creating a static frame transformation between `ugello_link` and `camera_link` (90° pitch), (2) `layer_tangent_tracker_node`, (3) `profile_measurement_node` (with `/misura/flattened_roi` topic remapping), and (4) `moving_average_node`. Declares and passes the `use_sim_time` configuration parameter. |
| **`src/layer_tangent_tracker_node.cpp`** | Perception / Tracking | C++ | Core tracking node. Contains: <br>• `Point2D` representation struct.<br>• `fit_line_2d` and `fit_circle_2d` linear algebra solvers.<br>• `LayerTangentTrackerNode` class: Subscribes to raw depth images, projects the 3D nozzle to 2D, executes the guided seed search, performs flood-fill segmentation, extracts the Zhang-Suen skeleton, runs a BFS to extract the centerline, identifies the target point, fits the SVD plane & 2D line/arc segments, publishes the target pose, broadcasts the dynamic TF frame (`layer_target_frame`), crops the 3D slice, and publishes the flattened point cloud `/misura/flattened_roi`. |
| **`src/profile_measurement_node.cpp`** | Profile Measurement | C++ | Core profile analysis node. Contains `ProfileMeasurementNode` class: Subscribes to `/misura/flattened_roi`, downsamples the cloud via VoxelGrid ($0.5\text{ mm}$ leaf size), bins points along the transverse Y axis, performs linear interpolation of gaps, smooths the profile, computes first-order central difference derivatives, filters derivatives with a double-pass moving average, searches left/right edges, applies shadow backtrack correction, validates jumps, applies EMA smoothing, and publishes the final layer width to `/misura/larghezza`. |
| **`src/moving_average_node.cpp`** | Signal Filtering | C++ | Contains `MovingAverageNode` class: Subscribes to `/misura/larghezza`, stores width measurements in a `std::deque` of size 10, calculates the Simple Moving Average (SMA), and publishes the smoothed width on `/misura/larghezza_media`. |
| **`src/misura_pc_node.cpp`** | Legacy Pipeline | C++ | A legacy standalone node (commented out in CMake). Subscribes to point clouds on `/cubeeye_camera_node/points`, performs coordinate transformation to `stand_link` via TF, crops points using a `pcl::CropBox`, voxelizes them, projects them to $Y=0$, extracts the largest Euclidean cluster, and calculates the width. This node serves as a backup reference for direct 3D point cloud processing. |

---

## 3. ROS 2 Architecture Mapping

```mermaid
graph TD
    DepthSensor["Depth Image Source (/camera/reconstructed_depth/image_raw)"] --> LTT["layer_tangent_tracker_node"]
    TF["tf2_ros (ugello_link -> camera_link)"] --> LTT
    LTT -->|"/printer/layer_target_pose"| RobotCtrl["Robot Controller / Planner"]
    LTT -->|"/misura/flattened_roi"| PM["profile_measurement_node"]
    LTT -->|"/printer/centerline"| RViz["RViz Visualization"]
    LTT -->|"/printer/approximated_path"| RViz
    LTT -->|"/printer/nozzle_point"| RViz
    LTT -->|"Broadcast: layer_target_frame"| TF_Tree["tf2 Tree"]
    PM -->|"/misura/larghezza"| MA["moving_average_node"]
    PM -->|"/debug/feature_points"| RViz
    MA -->|"/misura/larghezza_media"| UserHMI["User Interface / Closed-loop Control"]
```

### 3.1 Node Interface Details

#### 1. `layer_tangent_tracker_node`
* **Subscribers**:
  * `/camera/reconstructed_depth/image_raw` (`sensor_msgs/msg/Image`): Raw depth image (`32FC1`).
* **Publishers**:
  * `/printer/layer_target_pose` (`geometry_msgs/msg/PoseStamped`): The 3D target point position and tangent orientation.
  * `/printer/nozzle_point` (`geometry_msgs/msg/PointStamped`): The detected seed point projected into 3D.
  * `/printer/centerline` (`nav_msgs/msg/Path`): Refined 3D centerline path for RViz.
  * `/printer/approximated_path` (`nav_msgs/msg/Path`): Centerline approximated by geometric models.
  * `/debug/real_nozzle_center` (`geometry_msgs/msg/PointStamped`): Input nozzle location projection.
  * `/debug/search_area` (`nav_msgs/msg/Path`): Bounding path showing the seed search area.
  * `/misura/flattened_roi` (`sensor_msgs/msg/PointCloud2`): The extracted cross-sectional slice in `layer_target_frame` coordinates.

#### 2. `profile_measurement_node`
* **Subscribers**:
  * `/misura/flattened_roi` (`sensor_msgs/msg/PointCloud2`): The flattened cross-sectional point cloud.
* **Publishers**:
  * `/misura/larghezza` (`std_msgs/msg/Float64`): Raw layer width measurement (in mm).
  * `/debug/feature_points` (`sensor_msgs/msg/PointCloud2`): Points representing the left and right edges.

#### 3. `moving_average_node`
* **Subscribers**:
  * `/misura/larghezza` (`std_msgs/msg/Float64`): Raw layer width measurements.
* **Publishers**:
  * `/misura/larghezza_media` (`std_msgs/msg/Float64`): Smoothed layer width measurements.

### 3.2 Coordinate Frames (TF2 Tree)
* **`ugello_link`**: The reference frame at the nozzle center.
* **`camera_link`**: The coordinate frame of the depth camera. A static transformation from `ugello_link` is defined in the launch file:
  * Offset: $x=0.1\text{ m}$ ($10\text{ cm}$ forward), $y=0.0175\text{ m}$, $z=0.27\text{ m}$.
  * Rotation: $1.5708\text{ rad}$ ($90^\circ$ pitch downwards) to face the print bed.
* **`layer_target_frame`**: A dynamic frame broadcast by the tracker node. It is located at the measurement target point. The frame axes are oriented such that:
  * **X-axis**: Aligned with the layer tangent vector.
  * **Y-axis**: Transverse to the layer, pointing to the right edge.
  * **Z-axis**: Normal to the layer surface.

### 3.3 Quality of Service (QoS) Profiles
* **Depth Image Subscription**: Configured with `rclcpp::SensorDataQoS()` (Best Effort, Volatile reliability, queue size of 5) to minimize transmission latency for high-bandwidth depth images.
* **Command & Measurement Topics**: Configured with default reliable settings (Reliable, Transient Local, queue size of 10) to guarantee delivery of target poses and measurements.

---

## 4. Parameters & Configuration

### 4.1 `layer_tangent_tracker_node` Parameters

| Parameter Name | Data Type | Default Value | Mechanical and Algorithmic Impact |
| :--- | :--- | :--- | :--- |
| **`fx`**, **`fy`** | `double` | `253.0` | Camera focal length parameters (in pixels) used for pinhole model projection. Directly scales the mapping from 3D meters to 2D pixels. |
| **`cx`**, **`cy`** | `double` | `240.0`, `135.0` | Camera principal point offsets (in pixels). Identifies the optical center of the image. |
| **`nozzle_x`**, **`nozzle_y`**, **`nozzle_z`** | `double` | `0.02`, `0.105`, `0.27` | The 3D coordinates (in meters) of the nozzle tip relative to the camera center. Incorrect values misalign the projected seed search ring. |
| **`nozzle_radius_m`** | `double` | `0.02` | Outer radius of the physical nozzle tip ($2\text{ cm}$). Defines the inner radius of the seed search ring. |
| **`seed_search_margin_m`** | `double` | `0.005` | Width ($5\text{ mm}$) of the seed search ring. The ring boundaries span from `nozzle_radius_m` to `nozzle_radius_m + seed_search_margin_m`. |
| **`search_half_y`** | `int` | `1` | Restricts the angular search sector for the seed: `1` for the upper half (image $v < v_N$), `-1` for the lower half ($v > v_N$), and `0` for a full $360^\circ$ search. |
| **`fixed_seed_angle_deg`** | `double` | `-1.0` | If $\ge 0.0$, disables search and locks the seed direction to this angle (in degrees) relative to the nozzle. |
| **`seed_max_depth_offset_m`**| `double` | `0.005` | Maximum distance ($5\text{ mm}$) below the nozzle height where concrete is expected. Filters out points that are too deep (like the print bed). |
| **`depth_tolerance_m`** | `double` | `0.003` | Depth tolerance ($3\text{ mm}$) used by symmetric flood fill. |
| **`use_asymmetric_tolerance`** | `bool` | `false` | Enable asymmetric flood fill depth tolerances. |
| **`depth_tolerance_low_m`** | `double` | `0.003` | Lower depth tolerance (shallower points) when asymmetric mode is active. |
| **`depth_tolerance_up_m`** | `double` | `0.003` | Upper depth tolerance (deeper points) when asymmetric mode is active. |
| **`use_morphology`** | `bool` | `false` | Enable morphological opening to break narrow bridges between parallel beads. |
| **`morphology_kernel_size`** | `int` | `3` | Kernel size (e.g. 3 for 3x3) for the morphological opening structuring element. |
| **`target_distance_m`** | `double` | `0.03` | The distance ($3\text{ cm}$) behind the nozzle along the centerline where the cross-sectional slice is extracted. |
| **`min_path_length_m`** | `double` | `0.08` | Minimum total path length ($8\text{ cm}$) required to output a target pose. Avoids tracking distortion from boundary artifacts on short segments. |
| **`slice_thickness_m`** | `double` | `0.001` | Thickness ($1\text{ mm}$) of the extracted cross-sectional slice. |
| **`slice_width_m`** | `double` | `0.035` | Half-width of the crop box ($3.5\text{ cm}$, for a $7\text{ cm}$ total width). |
| **`slice_height_m`** | `double` | `0.05` | Half-height of the crop box ($5\text{ cm}$, for a $10\text{ cm}$ total height). |

### 4.2 `profile_measurement_node` Parameters

| Parameter Name | Data Type | Default Value | Mechanical and Algorithmic Impact |
| :--- | :--- | :--- | :--- |
| **`deriv_threshold`** | `double` | `1.3` | The threshold value for the derivative $|\frac{dZ}{dY}|$. Identifies where the flat top of the bead transitions into the steep side slope. Higher values require steeper slopes to trigger edge detection. |
| **`dstep`** | `int` | `2` | Step size (in $0.5\text{ mm}$ bins) for calculating the central difference derivative. A larger step size smooths out local surface roughness but reduces edge precision. |
| **`ema_alpha`** | `double` | `0.5` | Exponential Moving Average (EMA) smoothing factor ($\alpha \in (0, 1]$) for edge coordinates. Lower values reduce measurement noise but increase response latency. |
| **`max_jump_mm`** | `double` | `5.0` | Maximum allowed change ($5\text{ mm}$) in edge position between consecutive frames. If exceeded, the frame is rejected to prevent measurement spikes. |

---

## 5. Build & Run Instructions

Ensure your ROS 2 Humble workspace is set up and all dependencies (OpenCV, PCL, and cv_bridge) are installed.

### 5.1 Compilation
Build the package in your ROS 2 workspace:
```bash
cd ~/ros2_humble_ws
colcon build --packages-select misura_layer
```
Source the workspace overlay:
```bash
source install/setup.bash
```

### 5.2 Launching the Pipeline
To run the static transform publisher, tracking node, measurement node, and moving average filter together, run the launch file:
```bash
ros2 launch misura_layer misura_launch.py
```

To run with simulation time (e.g. when playing back data from a rosbag):
```bash
ros2 launch misura_layer misura_launch.py use_sim_time:=true
```

### 5.3 Customizing Flood Fill & Segmentation Settings
You can select different segmentation techniques directly from the command line:

* **To run with Asymmetric Flood Fill (No Morphology)**:
  ```bash
  ros2 run misura_layer layer_tangent_tracker_node --ros-args -p use_asymmetric_tolerance:=true -p depth_tolerance_low_m:=0.004 -p depth_tolerance_up_m:=0.002
  ```

* **To run with Morphological Opening (Symmetric Flood Fill)**:
  ```bash
  ros2 run misura_layer layer_tangent_tracker_node --ros-args -p use_morphology:=true -p morphology_kernel_size:=3
  ```

* **To run with BOTH Asymmetric Flood Fill and Morphological Opening**:
  ```bash
  ros2 run misura_layer layer_tangent_tracker_node --ros-args -p use_asymmetric_tolerance:=true -p depth_tolerance_low_m:=0.004 -p depth_tolerance_up_m:=0.002 -p use_morphology:=true -p morphology_kernel_size:=3
  ```
