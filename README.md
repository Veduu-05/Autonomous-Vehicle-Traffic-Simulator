# Autonomous car in a virtual city

Webots, ROS 2 Lyrical, OpenCV, YOLO and PPO, on Ubuntu 26.04. Set up for a low-spec laptop.
Do the steps in order. Go to the next step only when the check at the end of a step is OK.

## Step 1. Install (once)

    sudo apt update
    sudo apt install ros-lyrical-ackermann-msgs ros-lyrical-rviz2 ros-lyrical-vision-msgs \
        ros-lyrical-tf2-geometry-msgs ros-lyrical-tinyxml2-vendor ros-lyrical-pluginlib \
        libyaml-cpp-dev python3-dev python3-venv python3-colcon-common-extensions build-essential git

    cd ~/city_car_sim
    wget https://github.com/cyberbotics/webots/releases/download/R2027a/webots_2027a_amd64.deb
    sudo apt install ./webots_2027a_amd64.deb
    git clone --depth 1 https://github.com/cyberbotics/webots_ros2.git
    cp -r webots_ros2/webots_ros2_driver webots_ros2/webots_ros2_msgs src/

    python3 -m venv venv
    venv/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
    venv/bin/pip install -r requirements.txt pytest

The driver is built from source, because apt for Lyrical does not have it. The first pip line installs
the small CPU version of PyTorch; without it, pip downloads several GB of NVIDIA files.

Check: `webots --version` prints R2027a.

## Step 2. Build and test the logic (no simulator)

    MAKEFLAGS=-j2 bash ~/city_car_sim/build.sh
    source ~/city_car_sim/env.sh
    (cd ~/city_car_sim/src/city_car && python3 -m pytest -q test)

Check: `6 passed`.
In every new terminal, run `source ~/city_car_sim/env.sh` first.

## Step 3. The city and the car (objectives 1, 2, 3)

    ros2 launch city_car city.launch.py drive:=false yolo:=false

The first start needs internet, because Webots downloads the pedestrian model.
In a second terminal:

    ros2 topic hz /scan
    ros2 topic echo /odom --once
    ros2 topic pub -r 10 /cmd_ackermann ackermann_msgs/msg/AckermannDrive "{speed: 1.0, steering_angle: 0.0}"

Check: the last command makes the car roll forward slowly. Stop it with Ctrl+C and the car brakes.

## Step 4. Computer vision (objective 4)

    ros2 launch city_car city.launch.py drive:=false rviz:=true

Check: the RViz image shows a lane offset close to 0. The light colour and the YOLO boxes appear when
the car gets closer to a light or a pedestrian, so add `rviz:=true` in step 5 to see them. YOLO downloads its small weights file into models/ on the first start.

## Step 5. Autonomous drive (objective 5)

    ros2 launch city_car city.launch.py

The car keeps left, stops at red, waits for pedestrians, passes the orange barrier and drives one lap.
Check: the terminal ends with a RESULT block.

Choose another route (junctions SW S SE NW N NE):

    ros2 launch city_car city.launch.py goals:=N,SW

Pause and continue with the ROS 2 service:

    ros2 service call /enable_driving std_srvs/srv/SetBool "{data: false}"
    ros2 service call /enable_driving std_srvs/srv/SetBool "{data: true}"

## Step 6. Reinforcement learning (objective 6)

    ros2 run city_car train_rl
    ros2 launch city_car city.launch.py mode:=rl

Training runs in a fast 2D copy of the road, without Webots. It prints a score before training and
after each quarter; keep these lines for your report. The trained agent steers and picks the speed.
The rules for lights and obstacles can still slow it down, and they do the overtaking.

## Step 7. Evaluation (objective 7)

    ros2 launch city_car city.launch.py world:=city_fog.wbt
    ros2 launch city_car city.launch.py world:=city_night.wbt
    ros2 launch city_car city.launch.py mode:=rl world:=city_fog.wbt

Each run adds one row to results/runs.csv: route completion, collisions, lane error, time and speed.

## The second map: town

    ros2 launch city_car city.launch.py world:=town.wbt

Two crossroads with traffic lights, right turns, and five surprises that start when the car gets near:
a stray cow, a jaywalker behind a parked van, a car that pulls out and breaks down, a car that jumps
its red light, and a car on the wrong side of the road. Junctions for goals:= are A B C D X F G H I J.
town_fog.wbt and town_night.wbt also exist. Change the surprises under EVENTS in maps.py.

## How it fits together

    Webots car   -> /camera/image_color, /scan, /odom, /collision
    perception   -> /lane_offset, /traffic_light, /detections, /perception/image
    driver       -> /route, /cmd_ackermann, /driver/status      service /enable_driving
    evaluator    -> results/runs.csv

| File in src/city_car/city_car | What it does |
|---|---|
| maps.py | Both maps: roads, lights, buildings, surprises |
| city_map.py | Shortest route (Dijkstra), lane path |
| make_world.py | Builds the Webots worlds |
| car_plugin.py, traffic_plugin.py | Motors and sensors; lights, pedestrians, other car |
| vision.py, perception_node.py | Lane, light colour, YOLO |
| brain.py, driver_node.py | Driving decisions |
| rl_env.py, train_rl.py | PPO training |
| evaluator_node.py | Measurements |

To change a map, edit maps.py, then:

    cd ~/city_car_sim/src/city_car
    python3 -m city_car.make_world worlds
    CITY_MAP=town python3 -m city_car.make_world worlds
    bash ~/city_car_sim/build.sh

## If the laptop is slow

1. Add `yolo:=false`. The car still stops for people, using the distance sensor.
2. Make the Webots window small.
3. The speed shown in Webots may be below 1.00x. The drive stays correct, it only takes longer.
