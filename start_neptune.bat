@echo off
set "ROOT=D:\FINALY YEAR PROJECT\software\NEPTUNE_GUI"

wt -w new new-tab --title Simulator wsl.exe --cd "%ROOT%\SIMULATION\neptune_gz" -- bash -lic "gz sim -r neptune_pool.sdf" ; new-tab --title Bridge wsl.exe --cd "%ROOT%\tools" -- bash -lic "sleep 10 && python3 gazebo_rov_server.py" ; new-tab --title GUI -d "%ROOT%" cmd /k "timeout /t 20 && .venv\Scripts\python.exe topside\main.py" ; new-tab --title Detector -d "%ROOT%" cmd /k "timeout /t 25 && .venv\Scripts\python.exe tools\crack_detector.py"