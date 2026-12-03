# Full Guide

### Dependencies installation for new machines
```bash
sudo apt install ros-jazzy-eigen-stl-containers
rosdep update --rosdistro=$ROS_DISTRO
sudo apt-get update
rosdep install --from-paths src --ignore-src -r -y
sudo apt install ros-jazzy-pinocchio
```

### Add all subfolders to Python import
Open `~/.bashrc`:
```bash
nano ~/.bashrc
```
and add:
```bash
source /opt/ros/jazzy/setup.bash
for d in "$HOME/ROS2_BA/src/my_code"/*/; do
    d="${d%/}"
    case "$(basename "$d")" in __pycache__|.*) continue ;; esac
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$d"
done
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$HOME/ROS2_BA/src/my_code"
export PYTHONPATH="$PYTHONPATH:$HOME/ROS2_BA/src"
traj_OMPL() { ls -t ~/ROS2_BA/src/my_code/OMPL_traj/*.json | head -1; }
traj() { ls -t ~/ROS2_BA/src/my_code/b_splines_traj/*.json | head -1; }
```
Then reload it:
```bash
source ~/.bashrc
```

### Launching simulation environment
```bash
cd ROS2_BA
./run.sh
```

### Adding obstacles
```bash
python3 src/my_code/scenes/scene_loader.py stage_...
```

### OMPL planning
```bash
python3 src/my_code/OMPL_planning/plan_joint_space.py ...
```

### Plotting OMPL planning
```bash
python3 src/my_code/OMPL_planning/plot_path.py "$(traj_OMPL)" --deg
```

### Creating B-splines
```bash
python3 src/my_code/b_splines/bspline_traj.py "$(traj_OMPL)" --dts 1.5 1.5 ...
```

### Plotting B-splines
```bash
python3 src/my_code/b_splines/plot_traj.py "$(traj)" --deg
```

### Test objective functions
* **Time:**
  ```bash
  python3 src/my_code/Objective_Functions/test_f1.py "$(traj)"
  ```
* **Energy:**
  ```bash
  python3 src/my_code/Objective_Functions/test_f2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf "$(traj)"
  ```
* **Jerk:**
  ```bash
  python3 src/my_code/Objective_Functions/test_f3.py "$(traj)"
  ```

### Check constraints and find better timings
```bash
python3 src/my_code/Constraints/test_constraints.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml "$(traj)"
```

### Evaluate the trajectory with different timings
```bash
python3 src/my_code/Evaluation/test_evaluate.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml "$(traj)"
```

### Optimization (New Terminal)
* **Create Virtual Environement:**
```bash
python3 -m venv --system-site-packages ~/nsga_venv
source ~/nsga_venv/bin/activate
python -m pip install pymoo "numpy<2"
```
* **Run:**
```bash
python src/my_code/Optimization/run_nsga2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml "$(traj)" --pop 20 --gen 20
```

### Play the trajectory
```bash
python3 src/my_code/play.py path/<file>.json --gazebo
```
