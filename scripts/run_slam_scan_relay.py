#!/usr/bin/env python3
"""Start the lidar scan relay for SLAM Toolbox.

With the built workspace sourced and a LaserScan publisher on /scan, run:

    ros2 run articubot_one run_slam_scan_relay.py --ros-args -p mapping_range_m:=11.9

The relay publishes adjusted scans on /scan_slam.
"""

from articubot_one.slam_scan_relay import main

if __name__ == '__main__':
    main()
