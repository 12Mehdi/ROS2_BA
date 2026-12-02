# ROS2_BA

Dependencies installation for new machines:
    sudo apt install ros-jazzy-eigen-stl-containers
    rosdep update --rosdistro=$ROS_DISTRO
    sudo apt-get update
    rosdep install --from-paths src --ignore-src -r -y
    sudo apt install ros-jazzy-pinocchio

Add all subfolders to Python import:
    nano ~/.bashrc

    # Add this:
    source /opt/ros/jazzy/setup.bash
    for d in "$HOME/ROS2_BA/src/my_code"/*/; do
        d="${d%/}"
        case "$(basename "$d")" in __pycache__|.*) continue ;; esac
        export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$d"
    done
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$HOME/ROS2_BA/src/my_code"
    export PYTHONPATH="$PYTHONPATH:$HOME/ROS2_BA/src"
    
    source ~/.bashrc

Launching simulation environement:
    cd ROS2_BA
    ./run.sh
    cd src/my_code/

Adding obstacles:
    python3 scenes/scene_loader.py stage_...

OMPL planning:
    python3 OMPL_planning/plan_joint_space.py ...

Plotting OMPL planning:
    python3 OMPL_planning/plot_path.py path/<file>.json --deg

Creating B-splines:
    python3 b_splines/bspline_traj.py path/<file>.json --dts 1.5 1.5 ...

Plotting B-splines:
    python3 b_splines/plot_traj.py path<file>.json --deg

Test time function:
    python3 Objective_Functions/test_f1.py path<file>.json

Test jerk function:
    python3 Objective_Functions/test_f3.py path<file>.json

Test Energy function:
    python3 Objective_Functions/test_f2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf path<file>.json

Check Constraints and find better timings:
    python3 Constraints/test_constraints.py   ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf   ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml path<file>.json

Evaluate the trajectory with different timings:
    python3 Evaluation/test_evaluate.py   ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf   ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml path<file>.json

Optimization: New Terminal
    python3 -m venv --system-site-packages ~/nsga_venv
    source ~/nsga_venv/bin/activate
    python -m pip install pymoo "numpy<2"
    python Optimization/run_nsga2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml path<file>.json --pop 20 --gen 20

Play the trajectory:
    python3 play.py path<file>.json --gazebo
