LOOP EXIT TEST
Copy main.py, cup.py and loop.py to Romi using these exact names. Keep your current garage.py, including your adjusted backup distance. main.py is based on the earlier memory-fix main.py; retain any independent changes you made to your own main.py.

The loop module tracks unwrapped IMU heading and forward wheel distance starting after the CP3 corner line is reacquired. At 360 degrees and at least 1.10 m, it commands a straight exit. After 0.22 m it looks for a normal line; it stops if no line is found by 0.45 m or 15 seconds. These are initial test values, not guaranteed physical positions. Follow the robot closely.

Settings in loop.py: exit_angle_degrees, min_distance, exit_speed, blind_distance, max_exit_distance, and timeouts. Tune only after observing whether Romi covers all loop checkpoints and where it leaves. If it leaves early or late, adjust the exit angle. The blind distance must be long enough to leave the circle, but short enough not to pass the CP5 line. IMU drift, wheel slip, startup heading and sensor location change the geometry; 360 degrees does not prove one valid checkpoint lap.

If startup reports MemoryError, capture the traceback. The early import is a mitigation, not a guarantee. This code does not implement the slalom or reverse finish.
