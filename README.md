# Robotics 2026 Pathfinding Project
## Lawrence Ivan Kring IV and Melvin Chino-Hernandez
In this project we developed a pathfinding program for the Rosmaster X3plus robot. The program is able to reach a set of target coordinates using its LiDAR sensor to avoid any obstacles and reach its goal most efficiently.
Our program requires Ubuntu 20.04, Python 3.15, ROS-Noetic, and the Rosmaster X3plus robot platform.

To setup the program:
catkin_make
source ~/catkin_ws/devel/setup.bash
chmod +X project_main.py
chmod +X robot_movement.py
chmod +X set_objective.py

To run the program:
Terminal 1 -
roslaunch yahboomcar_bringup bringup.launch
Terminal 2 -
roslaunch yahboomcar_nav laser_bringup.launch
Terminal 3 -
rosrun set_objective.py
rosrun robot_movement.py
rosrun project_main.py

X is the x-coordinate of the point you want to pathfind to and Y is the y-coordinate.
roscall set_objective X Y

Limitations:
The backtracking functionality of the program is incomplete, so the robot might get lost deep into a pathing branch. 
The program also tends to take corners very tight, so any protrusions from the side of the robot might result in collision.

AI-Use Disclosure: Gemini was used for troubleshooting and debugging the code in this project.
