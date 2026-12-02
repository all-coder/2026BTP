# Doosan M1013 — Kinematics, Telemetry Logging & Static Gravity Identification

This branch (`Shivani`) contains the ROS 1 Python nodes and offline analysis scripts for the 6-DOF **Doosan M1013** manipulator located under `dsr_example/py/scripts/simple/`. It covers closed-form analytical inverse kinematics, real-time joint and end-effector telemetry logging, automated static pose excitation, and static gravitational parameter identification.

---

## 1. Repository Files (`dsr_example/py/scripts/simple/`)

| File | Description |
| :--- | :--- |
| **`IK_test.py`** | Closed-form analytical inverse kinematics solver (up to 8 shoulder/elbow/wrist branches) with weighted least-squares branch selection and `movej` execution. |
| **`joint_space_reader.py`** | Subscribes to `/dsr01m1013/state` to print and log joint angles (`current_posj`), velocities (`current_velj`), joint torque sensors (`actual_jts`), external torques (`actual_ejt`), dynamic torques (`dynamic_tor`), and motor torques (`actual_mt`). |
| **`Ee_vel_acc_reader.py`** | Subscribes to `/dsr01m1013/state` to log flange pose (`current_posx`, ZYZ Euler angles), Cartesian/angular velocity (`current_velx`), and low-pass filtered acceleration. |
| **`id_logger.py`** | Records timestamped joint angles, velocities, and measured torques (`~/catkin_ws/id_data.csv`) during trajectories for dynamic parameter identification. |
| **`static_gravity_poses.py`** | Commands the robot through 14 static calibration poses (supports unidirectional or bidirectional `±offset` approach), waits until joint velocities settle (`< 0.05 deg/s`), and averages 50 samples from `/ft_joint1..6` and `/dsr01m1013/state`. |
| **`loaded_gravity_solver.py`** | Offline weighted least-squares solver that estimates per-link masses, link-frame Centres of Mass (CoM), and isolates the mounted payload mass and CoM from static pose CSV logs. |
| **`loaded_gravity_solver_2.py`** | Pure Ordinary Least Squares (OLS) solver using QR column pivoting ($\widehat{\boldsymbol{\phi}}_b = (Y_b^T Y_b)^{-1} Y_b^T \boldsymbol{\tau}$) to recover the 10 uniquely identifiable static base parameter combinations without any URDF prior. |

---

## 2. Prerequisites & Workspace Setup

### Requirements
* **OS & ROS:** Ubuntu 20.04 with **ROS Noetic** (Python 3)
* **Doosan Packages:** `doosan-robot` Catkin workspace (`~/catkin_ws`) with `dsr_launcher`, `dsr_example`, and `dsr_msgs`
* **Python Libraries:** `numpy`, `scipy`

### Installation
```bash
# 1. Create or navigate to your Catkin workspace source folder
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

# 2. Clone the Shivani branch of this repository
git clone -b Shivani https://github.com/all-coder/2026BTP.git

# 3. Build and source the workspace
cd ~/catkin_ws
catkin_make
source devel/setup.bash

# 4. Make all Python scripts executable
chmod +x ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/*.py
```

---

## 3. Switching to a Modified URDF in Gazebo

If you modify link inertial values or attach a calibration payload to `m1013.urdf.xacro` / `m1013.urdf`, update the active robot description before launching Gazebo:

```bash
# Option A — Replace the M1013 xacro in dsr_description and rebuild:
cp /path/to/your/modified_m1013.urdf.xacro ~/catkin_ws/src/doosan-robot/dsr_description/xacro/m1013.urdf.xacro
cd ~/catkin_ws && catkin_make && source devel/setup.bash
roslaunch dsr_launcher single_robot_gazebo.launch model:=m1013 mode:=virtual

# Option B — Override robot_description directly on the ROS parameter server:
rosparam set /dsr01m1013/robot_description -t /path/to/your/modified_m1013.urdf

# Verify the active inertial parameters loaded in ROS/Gazebo:
rosparam get /dsr01m1013/robot_description | grep -A 4 "<inertial>"
```

---

## 4. Running the Simulation & Scripts

### Step 1: Launch Doosan M1013 in Gazebo (Virtual Mode)
Open **Terminal 1** and start the Gazebo simulation and robot controller:
```bash
source ~/catkin_ws/devel/setup.bash
roslaunch dsr_launcher single_robot_gazebo.launch model:=m1013 mode:=virtual
```

### Step 2: Run Analytical Inverse Kinematics
In **Terminal 2**, execute `IK_test.py` to compute all valid analytical IK branches and move the manipulator to the lowest-cost configuration:
```bash
source ~/catkin_ws/devel/setup.bash
rosrun dsr_example IK_test.py
```

### Step 3: Run Real-Time Telemetry & Identification Loggers
* **Log Joint Angles, Velocities & Torques:**
  ```bash
  rosrun dsr_example joint_space_reader.py _ns:=dsr01m1013 _print_hz:=5 _log_csv:=/home/$USER/joint_log.csv
  ```
* **Log End-Effector Pose, Velocity & Filtered Acceleration:**
  ```bash
  rosrun dsr_example Ee_vel_acc_reader.py _ns:=dsr01m1013 _print_hz:=10 _alpha:=0.3 _log_csv:=/home/$USER/ee_log.csv
  ```
* **Log Dynamic Identification Data (`q`, `qd`, `tau`):**
  ```bash
  rosrun dsr_example id_logger.py
  # Press Ctrl+C after motion completes to save ~/catkin_ws/id_data.csv
  ```

---

## 5. Static Gravitational Parameter Identification Workflow

### Step A: Collect Static Pose Torque Data (`static_gravity_poses.py`)
With Gazebo running and `/ft_joint1` through `/ft_joint6` active, collect static joint angles and torques across the 14 calibration poses:

```bash
# Simulation / Virtual Mode (14 unidirectional poses)
python3 ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/static_gravity_poses.py \
  _vel:=10 _acc:=10 _n_samples:=50 _settle:=1.0 _out:=/home/$USER/static_loaded_14.csv

# Real Robot Mode (28 bidirectional poses, approaches from +8 deg and -8 deg to average friction)
python3 ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/static_gravity_poses.py \
  _vel:=10 _acc:=10 _bidir:=1 _offset:=8.0 _out:=/home/$USER/static_loaded_28.csv
```

### Step B: Run Offline Gravity Parameter Identification
* **Pure OLS Base Parameter Solver (`loaded_gravity_solver_2.py` — no URDF prior):**
  ```bash
  python3 ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/loaded_gravity_solver_2.py \
    /home/$USER/static_loaded_14.csv
  ```
* **Full-Link & Payload Solver (`loaded_gravity_solver.py`):**
  ```bash
  python3 ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/loaded_gravity_solver.py \
    /home/$USER/static_loaded_14.csv \
    --payload-mass 2.500 \
    --payload-com 0.015 -0.020 0.085 \
    --sign 1.0
  ```

#### Solver Command-Line Options
* `--sign 1.0`: Use `+1.0` when torques come from Gazebo `/ft_joint1..6` sensors; use `-1.0` when torques come from controller `actual_jts`.
* `--payload-mass` / `--payload-com`: Ground-truth calibration payload mass (kg) and CoM `[x, y, z]` (m) in Link 6 frame.
* `--validate /path/to/val.csv`: Evaluates out-of-sample torque prediction RMS error on an unseen pose CSV.
* **Outputs:** Saves `loaded_link_params_estimate.csv` and `loaded_gravity_params.npz` in your current working directory.
