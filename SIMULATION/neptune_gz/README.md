# NEPTUNE Gazebo simulation (runs in Ubuntu / WSL)
1. cd simulation/neptune_gz && gz sim -r neptune.sdf
2. In another terminal: cd tools && python3 gazebo_rov_server.py
3. On Windows: run topside/main.py and set thruster power above 0%

Movement, depth and orientation come from Gazebo. Water quality and
battery values are simulated. Mass and drag are estimates.