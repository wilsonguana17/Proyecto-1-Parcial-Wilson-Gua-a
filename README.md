# 🏎️ F1TENTH Sepang | Reactive Follow the Gap — Parts 1, 2 & 3

**English** · [Español](README_ES.md)  
**ROS 2 Humble · Ubuntu 22.04 · LiDAR · Ackermann steering**

This repository contains **Part 1 (one car)**, **Part 2 (two cars and five obstacles)**, and **Part 3 (four cars with a synchronized start and independent ten-lap timers)** on Sepang, without a predefined global racing line. The project includes a **10-lap timer**, Sepang map, and setup script. The controller uses current LiDAR measurements to steer and odometry to monitor vehicle motion.

**Contents:** [Part 1 — original controller](#-how-follow-the-gap-works) · [Part 2 — competition controller V3.9](#-part-2--five-static-obstacles-and-one-dynamic-opponent) · [Part 3 — four synchronized cars](#part-3-four-autonomous-cars)

## 📦 ROSBAG and CSV datasets (Google Drive)

The original ROS 2 recordings and exported CSV files are organized by project part in Google Drive, since the LiDAR datasets are too large for conventional Git hosting. The Part 3 folders have been created; its new ROSBAG and CSV files must be uploaded after recording the run.

**[📂 Open the complete F1TENTH ROSBAG and CSV dataset](https://drive.google.com/drive/folders/1CUjisEyBILl4In-C4Yy8_Xs24bgN_pDS)**

| Experiment | ROSBAG recordings | CSV exports |
|---|---|---|
| **Part 1 — original Sepang, no obstacles** | [Open ROSBAG folder](https://drive.google.com/drive/folders/1hCO6fNXVfoJPA19a9S6TPIwIv9XBfzCJ) | [Open CSV folder](https://drive.google.com/drive/folders/1tlukOU190m4xqttDeGW7VTc2KgRsNCzc) |
| **Part 2 — five obstacles, two vehicles** | [Open ROSBAG folder](https://drive.google.com/drive/folders/11R60ocxo97vMolEIvtGHnTb9iTQGmV-x) | [Open CSV folder](https://drive.google.com/drive/folders/1LdSyq7ZuIHasoXsMaqI2xtHCLeXO5xvq) |
| **Part 3 — four vehicles, original Sepang without static obstacles** | [Open ROSBAG folder](https://drive.google.com/drive/folders/1xHCg8b3SBPOJEP4od8gLM1YPtt_li4_J) | [Open CSV folder](https://drive.google.com/drive/folders/1TJxUpXgJVosmVAxef6sn0lCKtX7UXTpK) |
| **Part 3 — four vehicles, Sepang with five static obstacles** | [Open ROSBAG folder](https://drive.google.com/drive/folders/1SxOAUjMHMnN3vQPA4CzuFYq9rbxXlNS2) | [Open CSV folder](https://drive.google.com/drive/folders/1DkinC8EfR567htaxTcwEurRcsu0pCk0m) |

**Topics:** Part 1 records `/scan`, `/ego_racecar/odom`, and `/drive`. Part 2 also records the opponent's `/opp_scan`, `/opp_racecar/odom`, and `/opp_drive`. Part 3 records 12 topics: four independent LiDAR scans, four odometries, and four Ackermann drive commands.


## 🎥 10-lap demonstration

[![Watch the 10-lap Sepang demonstration](https://img.youtube.com/vi/9m-QhL65yLw/hqdefault.jpg)](https://youtu.be/9m-QhL65yLw)

**[▶ Watch on YouTube](https://youtu.be/9m-QhL65yLw)** — Click the preview to open the video.

### 🎬 Original unedited 10-lap recording (Part 1)

[![Watch the original unedited 10-lap recording](https://img.youtube.com/vi/5wyF8lTBg24/hqdefault.jpg)](https://youtu.be/5wyF8lTBg24)

**[▶ Watch the original unedited recording on YouTube](https://youtu.be/5wyF8lTBg24)** — Click the thumbnail to open the complete original recording.

## 💡 How Follow the Gap works

1. **Read LiDAR:** `preprocess_lidar()` selects the frontal ±90° scan, handles invalid readings, caps distances at 4.5 m and smooths with a 5-sample window.
2. **Safety bubble:** `choose_gap()` masks a region around the closest obstacle, using a **0.60 m bubble radius**.
3. **Find free space:** It finds contiguous regions with processed distance greater than **1.20 m** and chooses the widest gap.
4. **Choose a target:** The target index blends **60% of the farthest point** in the selected gap and **40% of its center**.
5. **Steer and set speed:** `scan_callback()` limits and smooths steering, then limits speed for turning, lateral acceleration and frontal clearance.
6. **Straight-line speed adjustment:** When steering, yaw rate and recent odometry indicate stable movement, the controller checks a local LiDAR corridor and may increase the frontal speed limit by a bounded amount. When confidence or clearance is low, it keeps the conservative braking limit.
7. **Drive:** Publish an `AckermannDriveStamped` command to `/drive`.

**ROS 2 data flow:** `/scan` + `/ego_racecar/odom` → **Follow the Gap V3.1** → `/drive`. The timer reads odometry independently; it never commands the vehicle.

## 🧩 Code explained

Main file: [`controllers/gap_follow_sepang_v31_en.py`](controllers/gap_follow_sepang_v31_en.py)

### ROS interfaces

The node subscribes to LiDAR and odometry and publishes Ackermann commands:

~~~python
self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
self.odom_sub = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
~~~

### Key functions

| Function or stage | Responsibility |
|---|---|
| `preprocess_lidar()` | Clean, crop and smooth LiDAR ranges |
| `choose_gap()` | Apply the safety bubble, find the widest gap and select a target |
| Frontal clearance estimation | Obtain a reference distance from the 20th percentile of valid LiDAR measurements within ±12° |
| `corridor_clearance()` | Estimate free distance along a finite-width local Ackermann corridor |
| `confidence_component()` | Turn steering/yaw conditions into a confidence value for the straight-line boost |
| `odom_callback()` | Update measured speed, yaw rate and position |
| `scan_callback()` | Compute steering, speed constraints, boost, acceleration limits and the `/drive` message |

The target selection is **not** simply the center of the gap. The relevant code is:

~~~python
best_rel = int(np.argmax(processed[gap_start:gap_end + 1]))
center = (gap_start + gap_end) // 2
return int(0.6 * (gap_start + best_rel) + 0.4 * center)
~~~

The chosen LiDAR angle is clipped to **±0.4189 rad** (approximately 24°). Subsequent steering commands are smoothed using `steer_alpha = 0.65`.

**Speed logic:** The controller compares the configured maximum with limits for steering, cornering and frontal clearance. The lowest sets the target speed. When enough space and straight-line confidence are available, corridor analysis can increase the frontal limit by up to `front_boost_max × confidence`, without overriding the other limits. Acceleration and braking rate limits are applied afterward.

### How does the controller calculate speed?

Inside `scan_callback()`, the controller computes **three independent limits**: `speed_original` reduces speed for larger steering angles, `speed_curve` accounts for the configured lateral acceleration limit, and a frontal braking limit depends on the available distance. Two of the calculations are shown below:

~~~python
speed_original = max(self.MIN_SPEED, self.max_speed * (
    1.0 - (abs(steering) / self.MAX_STEER_ANGLE) ** 1.8
))
speed_curve = math.sqrt(
    self.lateral_accel_max * self.WHEELBASE_M /
    max(abs(math.tan(steering)), 1e-5)
)
~~~

The **frontal braking limit** uses LiDAR clearance after subtracting a safety margin: `v_front = √(2 × braking_deceleration × max(0, frontal_distance − margin))`. Less distance to stop results in a lower permitted speed.

The controller also uses `corridor_clearance()` to sample a short local path, checking its center and lateral edges. If recent odometry, small steering/yaw rate and frontal clearance support stable movement, `straight_confidence` lets it **gradually increase** the frontal speed limit. When confidence drops, the boost deactivates and the conservative limit remains. Steering and cornering limits still apply.

~~~python
target = max(0.0, min(
    self.max_speed, speed_original, speed_curve, speed_front
))
drive.drive.steering_angle = float(steering)
drive.drive.speed = float(command)
self.drive_pub.publish(drive)
~~~

`target` is the desired speed, while `command` is the speed actually sent **after rate-limiting its changes** using `accel_limit` and `decel_limit`. This prevents sudden commanded speed jumps as LiDAR readings change.

**Run configuration used for this project:**

~~~bash
python3 controllers/gap_follow_sepang_v31_en.py --ros-args -p max_speed:=12.0 -p front_boost_max:=0.8
~~~

These values are controller settings, not a guarantee of attained vehicle speed.

## 📂 Repository structure

~~~text
Proyecto-1-Parcial-Wilson-Gua-a/
├── README.md                          # English guide
├── README_ES.md                       # Spanish guide
├── controllers/
│   └── gap_follow_sepang_v31_en.py    # Reactive control + English telemetry
├── timing/
│   └── lap_timer_sepang.py            # Independent 10-lap timer
├── maps/
│   ├── Sepang_map.png
│   └── Sepang_map.yaml
├── scripts/
│   └── configure_sepang.py            # Map/spawn configuration helper
├── results/
│   └── summary.csv                    # Previous experimental log
└── .gitignore
~~~

The simulator is an **external dependency** and is not bundled in this repository.

## ⚙️ Install on Ubuntu 22.04

**1. Install ROS 2 Humble Desktop** using the [official Ubuntu instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Check the installation:

~~~bash
source /opt/ros/humble/setup.bash
ros2 --help
~~~

**2. Install system and ROS dependencies:**

~~~bash
sudo apt update
sudo apt install -y git python3-pip python3-numpy python3-colcon-common-extensions python3-rosdep2
sudo apt install -y ros-humble-ackermann-msgs ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager ros-humble-xacro ros-humble-robot-state-publisher
~~~

Initialize `rosdep` once if required (`sudo rosdep init`), then run `rosdep update`.

**3. Install F1TENTH Gym and download the ROS simulator and this project:**

~~~bash
cd ~
git clone https://github.com/f1tenth/f1tenth_gym.git
cd ~/f1tenth_gym
python3 -m pip install -e .

cd ~
git clone https://github.com/widegonz/F1Tenth-Repository.git
git clone https://github.com/wilsonguana17/Proyecto-1-Parcial-Wilson-Gua-a.git
~~~

See the [F1TENTH Gym](https://github.com/f1tenth/f1tenth_gym) and [ROS simulator](https://github.com/widegonz/F1Tenth-Repository) repositories for their environment requirements.

**4. Configure the Sepang map and build the simulator:**

~~~bash
python3 ~/Proyecto-1-Parcial-Wilson-Gua-a/scripts/configure_sepang.py \
  --workspace ~/F1Tenth-Repository

cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
rosdep install -i --from-paths src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash
~~~

The helper copies both map files and backs up `sim.yaml` before setting `map_path`, `map_img_ext`, `num_agent` and the Sepang start pose (`sx=-14.14`, `sy=-1.14`, `stheta=0.08`).

If you already have a working simulator in `~/FollowTheGap-F1Tenth`, pass that path as `--workspace` instead; use the same workspace when sourcing its `install/setup.bash`.

> **Compatibility note:** The controller was tested in an existing Ubuntu/ROS 2 Humble environment; fresh-machine installation may require adjusting external simulator/Python dependencies.

## 🚀 Run Sepang (3 terminals)

**Terminal 1 — simulator:**

~~~bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
~~~

**Terminal 2 — start the timer while the car is stationary:**

~~~bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
python3 timing/lap_timer_sepang.py
~~~

**Terminal 3 — start the controller last:**

~~~bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
python3 controllers/gap_follow_sepang_v31_en.py --ros-args \
  -p max_speed:=12.0 -p front_boost_max:=0.8
~~~

Use `Ctrl+C` to stop the controller. **Do not run multiple driving controllers at once.** The timer does **not** stop the car automatically.

## ⏱️ Timer, telemetry and troubleshooting

### How does the lap timer work?

File: [`timing/lap_timer_sepang.py`](timing/lap_timer_sepang.py). This is a **separate ROS 2 node** that subscribes to `/ego_racecar/odom` but never publishes driving commands to `/drive`.

- **Starting reference:** `odom_callback()` stores the first `(x, y)` coordinates and initial heading; `yaw_from_quaternion()` extracts the yaw angle from ROS orientation.
- **Timer start:** it waits for the car to move **0.4 m** from the initial position, then sets `lap_start_time` with `time.monotonic()`.
- **Lap detection:** the car must travel at least **5 m** away to re-arm the finish area, then return within **2 m** of the start. It must also meet **20 s** minimum lap time, **80 m** estimated travel distance and a compatible heading.
- **Recording:** it increments `count`, updates lap/best times and writes a CSV row. Counting finishes after **10 laps**, but it **does not stop the driving controller**.

This code prevents false lap counts:

~~~python
if distance_to_start >= self.REARM_RADIUS_M:
    self.armed = True

if not self.armed or distance_to_start > self.START_RADIUS_M:
    return

elapsed = now - self.lap_start_time
heading_dot = math.cos(yaw - self.start_yaw)
if (
    elapsed < self.MIN_LAP_TIME_S
    or self.lap_distance < self.MIN_LAP_DISTANCE_M
    or heading_dot < self.MIN_HEADING_DOT
):
    return

self.count += 1
~~~

Distance is **estimated by summing position changes from odometry**, ignoring jumps larger than 20 m. Each run writes `sepang_lap_results_YYYYMMDD_HHMMSS.csv` to the working directory. Timing uses elapsed monotonic time (not necessarily simulation time), and **collisions are not detected**.

The controller logs English fields such as `ActualSpeed`, `CommandSpeed`, `TargetSpeed`, `CorridorDistance`, `Confidence`, `Mode` and `LimitedBy`. The `Mode` field indicates whether straight-line speed enhancement is disabled, partially active or fully enabled.

- **No vehicle motion:** Check topics with `ros2 topic list` and make sure only one controller publishes to `/drive`.
- **Wrong map:** Rerun `configure_sepang.py` for the correct workspace, then restart the simulator.
- **Missing ROS imports:** Source both ROS 2 and the built simulator workspace.
- **Incorrect lap count:** Start the timer before moving the car and avoid resetting/teleporting mid-run.

**Sources:** [F1TENTH Gym](https://github.com/f1tenth/f1tenth_gym) · [F1TENTH Gym ROS](https://github.com/f1tenth/f1tenth_gym_ros) · [ROS 2 Humble simulator setup](https://github.com/widegonz/F1Tenth-Repository). The included Sepang map comes from the map files supplied for this project; its redistribution terms should be checked. This controller is intended for **simulation**, not validated physical-vehicle operation.

---

# 🏁 Part 2 — Five static obstacles and one dynamic opponent

**Final competition controller: [Follow the Gap V3.9](controllers/gap_follow_sepang_v39.py).**
Both cars run **the same Python algorithm**; only ROS topic remappings and the maximum speed setting differ. This section documents the final controller, not the intermediate experiments.

## 🎥 Part 2 — Competition videos

### ✂️ Edited demonstration

[![Watch the edited Part 2 F1TENTH Sepang video](https://img.youtube.com/vi/JS3bR9aOZVI/hqdefault.jpg)](https://youtu.be/JS3bR9aOZVI)

**[▶ Watch the edited Part 2 demonstration on YouTube](https://youtu.be/JS3bR9aOZVI)** — Click the thumbnail to open the video.

### 🎬 Original unedited recording

[![Watch the original unedited Part 2 F1TENTH Sepang video](https://img.youtube.com/vi/p4yZi22uheM/hqdefault.jpg)](https://youtu.be/p4yZi22uheM)

**[▶ Watch the full original unedited Part 2 video on YouTube](https://youtu.be/p4yZi22uheM)** — Click the thumbnail to open the recording.

## 🎯 Competition tasks and observed outcome

| Test | Setup | Observed outcome |
|---|---|---|
| Static obstacle avoidance | Sepang with five manually added occupancy-map obstacles | Ten consecutive laps reported without collision |
| Dynamic opponent | Same five-obstacle map, two autonomous cars, opponent initially ~5 m ahead | Ten laps for each car and **one successful overtake** reported without collision |

## 📊 Part 2 — Final two-car race results (22 November 2026)

Both cars ran **Follow the Gap V3.9** on the same Sepang track with five static obstacles. The ego vehicle started about 5 m behind the opponent and performed one observed overtake during the race.

| Metric | Ego vehicle (main car) | Opponent vehicle |
|---|---:|---:|
| Reactive controller | Follow the Gap V3.9 | Follow the Gap V3.9 |
| Configured maximum speed | 12 m/s | 6 m/s |
| **Laps completed** | **10 / 10 ✅** | **10 / 10 ✅** |
| **Best lap time** | **81.24 s 🥇** | **93.43 s 🥈** |
| Fastest lap number | 6 | 6 |
| **Total time (10 laps)** | **847.96 s** | **944.78 s** |

The main car completed its ten laps **96.82 s faster** (difference between the two timer totals). The exact results have been verified against the **original 10-lap CSV logs**, now available in this repository:

- **Ego / main car:** [`results/sepang_lap_results_ego_20261122_160532.csv`](results/sepang_lap_results_ego_20261122_160532.csv) — best lap **81.239 s** (lap 6), total **847.960 s**.
- **Opponent:** [`results/sepang_lap_results_opp_20261122_160552.csv`](results/sepang_lap_results_opp_20261122_160552.csv) — best lap **93.431 s** (lap 6), total **944.780 s**.

The summary table above rounds the original values to two decimal places for readability.

## 🧠 Reactive approach: Follow the Gap V3.9

The controller uses a local reactive policy rather than a predefined global racing line:

1. **Scan preprocessing:** `preprocess_lidar()` takes the front 180° of `/scan`, handles missing returns conservatively, caps range, and applies a 3-ray local minimum to preserve obstacle boundaries.
2. **Safe-gap selection:** `choose_gap()` searches contiguous free regions within ±65°, using a speed-dependent lookahead (`lookahead_base + lookahead_gain × actual_speed`, capped at 12 m). A local bubble discourages steering toward protruding frontal obstacles.
3. **Steering and corridor checks:** `refine_steering()` examines alternate steering angles when the nominal path is too short. `path_clearance()` estimates reachable free distance along an Ackermann arc, checking the path center and both lateral edges.
4. **Adaptive speed:** the chosen speed is the minimum of maximum-speed, steering, lateral-acceleration and path-clearance limits. Acceleration and deceleration commands are rate-limited. **A configured maximum of 12 m/s does not imply that the car always reaches 12 m/s.**
5. **Opportunistic overtaking:** `opp_callback()` receives the moving opponent's odometry. `_relative()` measures relative pose; `_overtake()` evaluates candidate corridors to the left and right and enters `OVERTAKE` only when a feasible corridor is identified. `_pass_path()` checks candidate lateral paths and models the opponent's future occupancy; `_filtered()` separates the opponent's approximate LiDAR silhouette from static returns while retaining a separate dynamic collision check. Once the opponent is behind, the controller resumes `NORMAL`.
6. **ROS output:** `scan_callback()` publishes an `AckermannDriveStamped` command through the car's mapped drive topic.

**Sensor scope:** normal wall/obstacle avoidance uses LiDAR and own odometry. Dynamic overtaking **also uses the opponent's odometry** published by this simulator; it is not a LiDAR-only opponent tracker. The local path checks are estimates, not formal collision guarantees.

### Code organization and ROS interfaces

| Path | Purpose |
|---|---|
| [`controllers/gap_follow_sepang_v39.py`](controllers/gap_follow_sepang_v39.py) | Part 2 final reactive controller, adaptive speed, static obstacle avoidance and overtaking |
| [`timing/lap_timer_sepang_dual.py`](timing/lap_timer_sepang_dual.py) | Two independent 10-lap timers: `vehicle:=ego` and `vehicle:=opp` |
| [`scripts/configure_sepang_part2.py`](scripts/configure_sepang_part2.py) | Copies Part 2 map and sets `num_agent: 2`, initial poses and map location |
| [`maps/Sepang_5obs_map.yaml`](maps/Sepang_5obs_map.yaml) | Occupancy-map metadata; references `Sepang_5obs_map.png` |
| [`maps/Sepang_5obs_map.png`](maps/Sepang_5obs_map.png) | Final Sepang occupancy map with five static obstacles, included in this repository |
| `results/` | Optional race evidence (CSV logs/screenshots/video links) |
| [`controllers/gap_follow_sepang_v31_en.py`](controllers/gap_follow_sepang_v31_en.py) | Original Part 1 controller, preserved unchanged |
| [`timing/lap_timer_sepang.py`](timing/lap_timer_sepang.py) | Original Part 1 lap timer, preserved unchanged |

ROS topics for the two cars:

| Signal | Ego / main car | Opponent |
|---|---|---|
| LaserScan | `/scan` | `/opp_scan` |
| Own odometry | `/ego_racecar/odom` | `/opp_racecar/odom` |
| Other car's odometry | `/ego_racecar/opp_odom` | `/opp_racecar/opp_odom` |
| Drive command | `/drive` | `/opp_drive` |

## ⚙️ Part 2 setup (same repository and simulator as Part 1)

Follow the Part 1 dependency instructions above first. The ROS simulator remains an **external** workspace, here assumed to be `~/F1Tenth-Repository`.

**Final map included:** [`Sepang_5obs_map.png`](maps/Sepang_5obs_map.png), edited in GIMP to include the five static obstacles, and its [`Sepang_5obs_map.yaml`](maps/Sepang_5obs_map.yaml) are already available in this repository. The YAML retains the original map resolution (0.05944 m/pixel) and origin.

Configure the simulator using the repository's map files:

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
python3 scripts/configure_sepang_part2.py --workspace ~/F1Tenth-Repository

cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
~~~

The setup script backs up `sim.yaml` and configures:

~~~yaml
map_path: '/home/wilson/F1Tenth-Repository/src/f1tenth_gym_ros/maps/Sepang_5obs_map'
map_img_ext: '.png'
num_agent: 2
sx: -14.14
sy: -1.14
stheta: 0.08
sx1: -9.16
sy1: -0.74
stheta1: 0.08
~~~

The `map_path` shown above is an **example** for the author's Ubuntu account: the script automatically uses the supplied workspace path on other machines. The two spawn centers are about 5 m apart along the initial heading; **verify both poses are on the road, free from obstacles, in RViz**. Do **not** rerun the Part 1 setup script for this test: it resets `num_agent` to 1.

## 🚀 Run two cars and time ten laps (five terminals)

**Terminal 1 — ROS simulator:**

~~~bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
~~~

Start **both timers while the vehicles are stationary**, before either driving controller.

**Terminal 2 — ego timer:**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
python3 timing/lap_timer_sepang_dual.py --ros-args -r __node:=lap_timer_ego -p vehicle:=ego
~~~

**Terminal 3 — opponent timer:**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
python3 timing/lap_timer_sepang_dual.py --ros-args -r __node:=lap_timer_opponent -p vehicle:=opp
~~~

**Terminal 4 — opponent, V3.9 at a maximum of 6 m/s:**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
python3 controllers/gap_follow_sepang_v39.py --ros-args \
  -r __node:=controller_opponent \
  -r /scan:=/opp_scan \
  -r /ego_racecar/odom:=/opp_racecar/odom \
  -r /ego_racecar/opp_odom:=/opp_racecar/opp_odom \
  -r /drive:=/opp_drive \
  -p max_speed:=6.0 -p accel_limit:=5.0
~~~

**Terminal 5 — ego, the same V3.9 at a maximum of 12 m/s:**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
python3 controllers/gap_follow_sepang_v39.py --ros-args \
  -r __node:=controller_ego \
  -p max_speed:=12.0 -p accel_limit:=5.0
~~~

In two-agent mode this version of the gym bridge advances the simulation **only after both drive topics have received commands**. The opponent may stay still until the ego controller starts. Do **not** publish two controllers to the same drive topic.

### Optional: static-obstacles-only run

To test Part 2 Task 1 independently, keep `Sepang_5obs_map` but set `num_agent: 1` in the simulator's `sim.yaml`, rebuild if required and restart. Run **one** V3.9 controller on the ego topics and the original or dual ego lap timer. Restore `num_agent: 2` before the overtaking test.

## ⏱️ Evidence, logs and troubleshooting


### How `lap_timer_sepang_dual.py` is structured

The [dual lap timer](timing/lap_timer_sepang_dual.py) is an **independent ROS 2 node**. The same file runs twice: once with `vehicle:=ego` (subscribing to `/ego_racecar/odom`) and once with `vehicle:=opp` (subscribing to `/opp_racecar/odom`). It never sends steering or speed commands.

| Main component | Role |
|---|---|
| `__init__()` | Selects the vehicle and odometry topic, initializes lap counters, and creates a separate CSV file. |
| `yaw_from_quaternion()` | Converts the orientation quaternion to heading (yaw). |
| `odom_callback()` | Reads positions, starts timing after initial movement, checks each return to the start, and records lap/best/total times until 10 laps. |
| `destroy_node()` | Closes the CSV file cleanly. |
| `main()` | Starts the ROS 2 node and keeps it listening for odometry updates. |

To avoid false counts, a completed lap must satisfy the start-area rearming distance, minimum travel distance and time, and compatible heading. **Collision detection is not part of this timer.**


- `lap_timer_sepang_dual.py` uses each car's own odometry and the **same 10-lap counting criteria** as the original timer: leave the start by 5 m, return within 2 m, satisfy a minimum of 20 s / 80 m, and match the starting heading. Timing begins after 0.4 m initial movement.
- Separate CSV files are produced in the current working directory: `sepang_lap_results_ego_YYYYMMDD_HHMMSS.csv` and `sepang_lap_results_opp_YYYYMMDD_HHMMSS.csv`. They report lap, lap time, best lap, elapsed time and estimated distance.
- The controller prints measured/commanded/target speed, steering, local clearance, current coordinates and `PASS START`, `PASS WAIT`, `PASS ABORT`, `PASS COMPLETE` during overtaking attempts.
- **A `PASS COMPLETE` message is not independent proof of a safe pass.** Use an RViz screen recording to confirm the physical order of the cars changes without contact. The counters do not detect crashes, stop cars or verify overtaking.
- **If the cars do not move**, check `num_agent: 2`, both `/drive` and `/opp_drive`, and both running controllers. Use `ros2 topic list`.
- **If the wrong map appears**, check `map_path`, matching PNG/YAML names and whether the map was copied and the simulator restarted.
- **If counting is incorrect**, restart the simulator and both lap timers from stationary starting poses; do not teleport during a timed run.

**Scope:** F1Tenth simulation only. The original Part 1 demonstration remains available above.

---

## Part 3: Four autonomous cars

### 🎬 1. Original Sepang — four vehicles without static obstacles

[![Watch four vehicles on original Sepang without static obstacles](https://img.youtube.com/vi/VDkZ6miVLaA/hqdefault.jpg)](https://youtu.be/VDkZ6miVLaA)

**[▶ Watch the four-vehicle race without static obstacles on YouTube](https://youtu.be/VDkZ6miVLaA)**

### 🎬 2. Sepang — four vehicles with five static obstacles

[![Watch the edited four-vehicle race with five static obstacles](https://img.youtube.com/vi/V8UXPjtvdic/hqdefault.jpg)](https://youtu.be/V8UXPjtvdic)

**[▶ Watch the edited five-obstacle race on YouTube](https://youtu.be/V8UXPjtvdic)**

**📦 Experimental data — 4 cars with 5 static obstacles:** [ROSBAG (Google Drive)](https://drive.google.com/drive/folders/1SxOAUjMHMnN3vQPA4CzuFYq9rbxXlNS2) · [8 odometry and drive CSV files (Google Drive)](https://drive.google.com/drive/folders/1DkinC8EfR567htaxTcwEurRcsu0pCk0m).

> Upload verification: the CSV folder contains 8 telemetry files. The ROSBAG folder currently shows `metadata.yaml`, but no `.db3` data file; upload the corresponding `.db3` to make the bag usable.


**Requirements:** Ubuntu 22.04, ROS 2 Humble, and the working four-agent `dev-humble` F1TENTH simulator in `~/F1Tenth-4Cars`. The simulator is a separate workspace; this repository contains the Sepang map, [V3.9 controller](controllers/gap_follow_sepang_v39.py), [four-car start gate](scripts/start_4cars_sync.py), [four-car lap timer](timing/lap_timer_sepang_4cars.py), and [setup helper](scripts/configure_sepang_4cars.py). Run the controller **only once through the gate**; do not start four extra controllers.

**Step 1 — Prepare the map and four-car configuration (once):**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
python3 scripts/configure_sepang_4cars.py --workspace ~/F1Tenth-4Cars
~~~

**Terminal 1 — Simulator (four cars and five static obstacles):**

~~~bash
cd ~/F1Tenth-4Cars
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py \
  config:="$HOME/F1Tenth-4Cars/src/f1tenth_gym_ros/config/sim_4cars.yaml" \
  num_agent:=4 open_foxglove:=false
~~~

**Terminal 2 — RViz:**

~~~bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-4Cars/install/local_setup.bash
if [ -f ~/F1Tenth-4Cars/sepang_4cars.rviz ]; then
  rviz2 -d ~/F1Tenth-4Cars/sepang_4cars.rviz
else
  rviz2
fi
~~~

**Terminal 3 — Start the English 10-lap timers BEFORE moving the cars:**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-4Cars/install/local_setup.bash
python3 timing/lap_timer_sepang_4cars.py
~~~

**Terminal 4 — Four-car synchronized start (tested configuration):**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-4Cars/install/local_setup.bash
python3 scripts/start_4cars_sync.py \
  --manual \
  --ego-speed 8.0 \
  --opp1-speed 5.0 \
  --opp2-speed 5.5 \
  --opp3-speed 6.0 \
  --accel 2.5
~~~

When `Ready 4/4` appears, **press Enter** for the synchronized start. To inspect the latest lap results after the run:

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
cat "$(ls -td results/4cars_laps/* | head -1)/resumen_4cars.csv"
~~~

Four CSV lap logs and `resumen_4cars.csv` are saved under `results/4cars_laps/<timestamp>/`. This recorded configuration runs **V3.9 on all four cars** using independent LiDAR/odometry/drive topics; its dedicated opponent-overtaking mode is **disabled** (`pass_enabled=false`). The timer counts completed laps, not collisions or successful passes.

### Alternative run: original Sepang track (no static obstacles)


To repeat the **same four-car, synchronized, ten-lap experiment** on the original map, generate a separate simulator config; the existing five-obstacle setup remains unchanged:

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
python3 scripts/configure_sepang_4cars_original.py --workspace ~/F1Tenth-4Cars
~~~

Restart the simulator using the **original** map configuration:

~~~bash
cd ~/F1Tenth-4Cars
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py \
  config:="$HOME/F1Tenth-4Cars/src/f1tenth_gym_ros/config/sim_4cars_original.yaml" \
  num_agent:=4 open_foxglove:=false
~~~

Then run the **same RViz, English four-car timer, and synchronized V3.9 gate** shown above, in that order. The other three cars remain moving obstacles; only the five added *static* obstacles are removed. Start the timer before pressing Enter on the gate. Results are written in a new `results/4cars_laps/<timestamp>/` folder. This alternative is an execution procedure, not a claimed race result.

### Part 3 — recording four cars with five static obstacles (light mode)

This run is separate from **original Sepang without obstacles**. **Do not execute** `configure_sepang_4cars.py` again when the previously working `sim_4cars.yaml` is available; the helper overwrites the file. Verify the existing config still points to `Sepang_5obs_map`.

The four-car five-obstacle dataset has dedicated Google Drive folders: [Part 3 with five obstacles](https://drive.google.com/drive/folders/1Qkh-XVySEgSysToPy2g2-_Q3gF2HvDuO) · [ROSBAG](https://drive.google.com/drive/folders/1SxOAUjMHMnN3vQPA4CzuFYq9rbxXlNS2) · [CSV](https://drive.google.com/drive/folders/1DkinC8EfR567htaxTcwEurRcsu0pCk0m). The eight lightweight CSV telemetry files are already in the CSV folder. The ROSBAG folder currently contains only `metadata.yaml`; the `.db3` recording file is still required to read or replay the ROSBAG.

1. Stop any old ROS simulators and controllers. In **Terminal 1**, launch the existing five-obstacle config:
   ~~~bash
   cd ~/F1Tenth-4Cars
   source /opt/ros/humble/setup.bash
   source install/local_setup.bash
   ros2 launch f1tenth_gym_ros gym_bridge_launch.py \
     config:="$HOME/F1Tenth-4Cars/src/f1tenth_gym_ros/config/sim_4cars.yaml" \
     num_agent:=4 open_foxglove:=false
   ~~~
2. In **Terminal 2**, verify `ros2 param get /bridge map_path` ends in `Sepang_5obs_map` and `ros2 topic info /ego_racecar/odom -v` reports **Publisher count: 1**. Open RViz using software rendering if the GLB mesh problem reappears:
   ~~~bash
   source /opt/ros/humble/setup.bash
   source ~/F1Tenth-4Cars/install/local_setup.bash
   LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d ~/F1Tenth-4Cars/sepang_4cars.rviz
   ~~~
3. In **Terminal 3**, record lightweight telemetry (4 odometries + 4 drive topics, without LiDAR):
   ~~~bash
   cd ~/Proyecto-1-Parcial-Wilson-Gua-a
   bash scripts/record_part3_4cars.sh --five-obstacles --light
   ~~~
   It saves to `results/part3_4cars_5obs/<timestamp>/rosbag/`, independently of the no-obstacles run.
4. In **Terminal 4**, start the four-car lap counter:
   ~~~bash
   cd ~/Proyecto-1-Parcial-Wilson-Gua-a
   source /opt/ros/humble/setup.bash
   source ~/F1Tenth-4Cars/install/local_setup.bash
   python3 timing/lap_timer_sepang_4cars.py
   ~~~
5. In **Terminal 5**, start the stable V3.9 synchronized gate and press Enter at `Ready 4/4`:
   ~~~bash
   cd ~/Proyecto-1-Parcial-Wilson-Gua-a
   source /opt/ros/humble/setup.bash
   source ~/F1Tenth-4Cars/install/local_setup.bash
   python3 scripts/start_4cars_sync.py --manual \
     --ego-speed 8.0 --opp1-speed 5.0 \
     --opp2-speed 5.5 --opp3-speed 6.0 --accel 2.5
   ~~~
   Upon finishing, stop the ROSBAG terminal with Ctrl+C to finalize metadata. Export and plot:
   ~~~bash
   cd ~/Proyecto-1-Parcial-Wilson-Gua-a
   source /opt/ros/humble/setup.bash
   source ~/F1Tenth-4Cars/install/local_setup.bash
   RUN="$(cat results/part3_4cars_5obs/latest_run.txt)"
   python3 scripts/export_part3_4cars_csv.py "$RUN/rosbag"
   python3 scripts/plot_part3_4cars_odometry.py "$RUN/CSV"
   ~~~
   Check the four odometry CSVs before uploading `rosbag/` and `CSV/` to the corresponding Google Drive folders.

### Part 3 experimental data — ROSBAG, CSV and four-robot odometry

Drive storage: [Part 3 folder](https://drive.google.com/drive/folders/1h3_oSARJh7m71EAcfqrBu2S0DDjJexAO) · [ROSBAG](https://drive.google.com/drive/folders/1xHCg8b3SBPOJEP4od8gLM1YPtt_li4_J) · [CSV](https://drive.google.com/drive/folders/1TJxUpXgJVosmVAxef6sn0lCKtX7UXTpK). These folders are ready; **data does not appear there until you upload a completed run**.

**Terminal A — start recording before releasing the four cars:** After starting the original Sepang simulator and confirming that /bridge uses Sepang_map (not Sepang_5obs_map), run:

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
bash scripts/record_part3_4cars.sh
~~~

**Lower-load recording recommended when RViz uses software rendering:** use `bash scripts/record_part3_4cars.sh --light` instead. This captures all four odometries and four drive topics (8 topics), **but not LiDAR**; the normal command above captures 12 topics including all four full LiDAR streams. Do not run both recorders at once.

Keep this recording terminal open. Then start the existing lap timer and synchronized V3.9 gate in their respective terminals, as documented above. When the run ends, **press Ctrl+C in the recording terminal** to finalize its ROSBAG and metadata.yaml. The output is saved at results/part3_4cars_original/<timestamp>/rosbag/.

**Optional real-time view — four odometry topics together:** In an additional terminal (simulator running):

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-4Cars/install/local_setup.bash
python3 scripts/monitor_part3_4cars_odometry.py
~~~

This read-only monitor shows the live X/Y position, yaw in degrees, and speed in m/s for EGO, OPP1, OPP2, and OPP3. It does not control any car.

**After recording — export CSV and generate odometry plots:**

~~~bash
cd ~/Proyecto-1-Parcial-Wilson-Gua-a
source /opt/ros/humble/setup.bash
source ~/F1Tenth-4Cars/install/local_setup.bash
RUN="$(cat results/part3_4cars_original/latest_run.txt)"
python3 scripts/export_part3_4cars_csv.py "$RUN/rosbag"
python3 scripts/plot_part3_4cars_odometry.py "$RUN/CSV"
ls "$RUN/CSV"
~~~

Full-mode ROSBAG exports twelve CSV files: odom_ego/opp1/opp2/opp3, scan_ego/opp1/opp2/opp3, and drive_ego/opp1/opp2/opp3. Light-mode ROSBAG exports eight CSV files (four odometry and four drive; no scan CSV). Each odometry CSV records position (m), heading (rad/degrees), velocity (m/s), yaw rate (rad/s), cumulative distance (m), and timestamps. LiDAR CSV files contain per-scan statistics; the raw ROSBAG preserves **all LiDAR rays**. To include every ray in the CSV too, re-run the exporter with --full-lidar (expect much larger files).

Three PNGs are generated in the same CSV folder: trayectorias_4robots.png (all four XY tracks), velocidades_4robots.png (speed vs time), and orientacion_4robots.png (heading vs time). If matplotlib is missing, install it with sudo apt install python3-matplotlib. Upload the finalized rosbag directory to the linked Drive ROSBAG folder, and CSV files + PNGs to the Drive CSV folder; **do not commit large datasets to GitHub**.
