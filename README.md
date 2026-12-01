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
    cd ROS2_BA/my_code
    ./run.sh

Adding obstacles:
    cd scenes/
    python3 scene_loader.py stage_...

OMPL planning:
    cd OMPL_planning/
    python3 plan_joint_space.py ...

Plotting OMPL planning:
    cd OMPL_planning/
    python3 plot_path.py path/<file>.json --deg

Creating B-splines:
    cd b_splines
    python3 bspline_traj.py path/<file>.json --dts 1.5 1.5 ...

Plotting B-splines:
    cd b_splines
    python3 plot_traj.py path<file>.json --deg

Test time function:
    cd Objective_Functions/
    python3 test_f1.py path<file>.json

Test jerk function:
    cd Objective_Functions/
    python3 test_f3.py path<file>.json

Test Energy function:
    cd Objective_Functions/
    python3 test_f2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf path<file>.json

Check Constraints and find better timings:
    cd Constraints/
    python3 test_constraints.py   ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf   ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml path<file>.json

Evaluate the trajectory with different timings:
    cd Evaluation/
    python3 test_evaluate.py   ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf   ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml path<file>.json

Optimization: New Terminal
    python3 -m venv --system-site-packages ~/nsga_venv
    source ~/nsga_venv/bin/activate
    python -m pip install pymoo "numpy<2"
    python ~/ROS2_BA/src/my_code/Optimization/run_nsga2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml path<file>.json --pop 20 --gen 20

Play the trajectory:
    python3 play.py path<file>.json --gazebo
