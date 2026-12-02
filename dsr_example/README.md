# Doosan M1013 — Kinematics, Telemetry Logging & Static Gravity Identification

This branch (`Shivani`) contains the ROS 1 Python nodes, offline analysis scripts, and robot description files for the 6-DOF **Doosan M1013** manipulator located under `dsr_example/`. It covers analytical inverse kinematics, real-time joint and end-effector telemetry logging, automated static pose excitation, and pure Ordinary Least Squares (OLS) static gravitational parameter identification.

---

## 1. Repository Structure (`dsr_example/`)

### URDF Models (`dsr_example/urdf/`)
* **`m1013_with_payload.urdf`** — Modified M1013 URDF with the known $2.500\text{ kg}$ calibration payload (`payload_link`, CoM at $[0.015, -0.020, 0.085]\text{ m}$ in `link6` frame) rigidly attached to excite wrist axes (Joints 5 and 6).
* **`m1013_original.urdf`** — Nominal bare-robot M1013 URDF backup without the calibration payload.
* **`m1013.urdf`** — Active bare-robot M1013 URDF.

### Python Scripts (`dsr_example/py/scripts/simple/`)
| File | Description |
| :--- | :--- |
| **`IK_test.py`** | Closed-form analytical inverse kinematics solver (up to 8 shoulder/elbow/wrist branches) with weighted least-squares branch selection and `movej` execution. |
| **`joint_space_reader.py`** | Subscribes to `/dsr01m1013/state` to print and log joint angles (`current_posj`), velocities (`current_velj`), joint torque sensors (`actual_jts`), external torques (`actual_ejt`), dynamic torques (`dynamic_tor`), and motor torques (`actual_mt`). |
| **`Ee_vel_acc_reader.py`** | Subscribes to `/dsr01m1013/state` to log flange pose (`current_posx`, ZYZ Euler), velocity (`current_velx`), and low-pass filtered linear/angular acceleration. |
| **`id_logger.py`** | Records timestamped joint positions, velocities, and measured torques (`~/catkin_ws/id_data.csv`) during motion for dynamic parameter identification. |
| **`static_gravity_poses.py`** | Commands the robot through 14 static calibration poses (supports unidirectional or bidirectional `±offset` approach), waits until joint velocities settle (`< 0.05 deg/s`), and averages 50 samples from `/ft_joint1..6` and `/dsr01m1013/state`. |
| **`loaded_gravity_solver_2.py`** | Standalone offline Ordinary Least Squares (OLS) gravity parameter solver (QR column pivoting, zero URDF priors) that identifies the 10 observable base parameter combinations and subtracts the known payload to isolate bare Link 6 transverse moments. |

---

## 2. Prerequisites & Workspace Setup

1. **System & ROS Environment**
   * Ubuntu 20.04 with **ROS Noetic** (Python 3) and the `doosan-robot` Catkin workspace (`~/catkin_ws`).
   * Python packages: `numpy`, `scipy`.

2. **Clone & Build the Workspace**
   ```bash
   mkdir -p ~/catkin_ws/src
   cd ~/catkin_ws/src
   git clone -b Shivani https://github.com/all-coder/2026BTP.git
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash
   ```

3. **Make Scripts Executable**
   ```bash
   chmod +x ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/*.py
   ```

---

## 3. Switching Active URDF in Gazebo (`m1013_with_payload.urdf` vs. `m1013.urdf`)

### Option A: Parameter Server Override (No Rebuild Required)
Load either URDF directly onto `/dsr01m1013/robot_description`:
```bash
# Switch to the payload-mounted URDF (for loaded calibration runs)
rosparam set /dsr01m1013/robot_description -t ~/catkin_ws/src/2026BTP/dsr_example/urdf/m1013_with_payload.urdf

# Switch back to the bare nominal URDF
rosparam set /dsr01m1013/robot_description -t ~/catkin_ws/src/2026BTP/dsr_example/urdf/m1013.urdf

# Verify whether payload_link is active in the loaded description
rosparam get /dsr01m1013/robot_description | grep "payload_link"
```

### Option B: Replace Default Description in `dsr_description` and Rebuild
```bash
cp ~/catkin_ws/src/2026BTP/dsr_example/urdf/m1013_with_payload.urdf \
   ~/catkin_ws/src/doosan-robot/dsr_description/urdf/m1013.urdf
cd ~/catkin_ws && catkin_make && source devel/setup.bash
```

---

## 4. Running the Simulation & Scripts

### Step 1: Launch Doosan M1013 in Gazebo (Virtual Mode)
```bash
source ~/catkin_ws/devel/setup.bash
roslaunch dsr_launcher single_robot_gazebo.launch model:=m1013 mode:=virtual
```

### Step 2: Analytical Inverse Kinematics (`IK_test.py`)
```bash
rosrun dsr_example IK_test.py
```

### Step 3: Real-Time State & End-Effector Loggers
```bash
# Joint angles, velocities & torques
rosrun dsr_example joint_space_reader.py _ns:=dsr01m1013 _print_hz:=5 _log_csv:=/home/$USER/joint_log.csv

# End-effector pose, velocity & filtered acceleration
rosrun dsr_example Ee_vel_acc_reader.py _ns:=dsr01m1013 _print_hz:=10 _alpha:=0.3 _log_csv:=/home/$USER/ee_log.csv

# Dynamic identification trajectory logger (Ctrl+C saves ~/catkin_ws/id_data.csv)
rosrun dsr_example id_logger.py
```

---

## 5. Static Gravitational Parameter Identification Workflow

### Step A: Collect Static Pose Torque Data (`static_gravity_poses.py`)
With `m1013_with_payload.urdf` active in Gazebo and `/ft_joint1..6` publishing:
```bash
# Unidirectional run (14 poses)
python3 ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/static_gravity_poses.py \
  _vel:=10 _acc:=10 _n_samples:=50 _settle:=1.0 _out:=/home/$USER/static_loaded_14.csv

# Bidirectional run (28 poses, ±8 deg approach to average static joint friction)
python3 ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/static_gravity_poses.py \
  _vel:=10 _acc:=10 _bidir:=1 _offset:=8.0 _out:=/home/$USER/static_loaded_28.csv
```

### Step B: Run Pure OLS Base Parameter Identification (`loaded_gravity_solver_2.py`)
```bash
python3 ~/catkin_ws/src/2026BTP/dsr_example/py/scripts/simple/loaded_gravity_solver_2.py \
  /home/$USER/static_loaded_14.csv \
  --payload-mass 2.500 \
  --payload-com 0.015 -0.020 0.085 \
  --sign 1.0
```
* **Outputs:** Prints regressor rank (`10/24`), torque-fit RMSE (`~0.0009 N·m`), the 10 observable base parameter combinations, and bare Link 6 transverse first moments ($m_6 c_{6x}, m_6 c_{6y}$).
