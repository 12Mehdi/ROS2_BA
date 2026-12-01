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
    cd ROS2_BA/
    ./run.sh

Adding obstacles:
    cd src/my_code/scenes/
    python3 scene_loader.py stage_...

OMPL planning:
    cd src/my_code/OMPL_planning/
    python3 plan_joint_space.py ...

Plotting OMPL planning:
    cd src/my_code/OMPL_planning/
    python3 plot_path.py path/<file>.json --deg

Creating B-splines:
    cd src/my_code/b_splines
    python3 bspline_traj.py path/<file>.json --dts 1.5 1.5 ...

Plotting B-splines:
    cd src/my_code/b_splines
    python3 plot_traj.py path<file>.json --deg

Test time function:
    cd src/my_code/Objective_Functions/
    python3 test_f1.py path<file>.json

Test jerk function:
    cd src/my_code/Objective_Functions/
    python3 test_f3.py path<file>.json

Test Energy function:
    cd src/my_code/Objective_Functions/
    python3 test_f2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf path<file>.json

Check Constraints and find better timings:
    cd src/my_code/Constraints/
    python3 test_constraints.py   ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf   ~/ROS2_BA/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml path<file>.json

Play the trajectory:
    cd src/my_code
    python3 play.py path<file>.json --gazebo
