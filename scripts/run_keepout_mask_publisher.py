#!/usr/bin/env python3

"""Run the adapter that sends a YAML keep-in polygon to Vector Object Server.

With the built workspace sourced and the map, localization, and mask servers
running, invoke:
    ros2 run articubot_one run_keepout_mask_publisher.py

Vector Object Server publishes keepout_filter_mask when it receives the polygon.
Use keepout_mask_publisher.launch.py to start the adapter and mask servers together.
"""

from articubot_one.keepout_mask_publisher import main

if __name__ == '__main__':
    main()
