#!/bin/bash

#
# Remove generated colcon directories from the current directory.
#
# Run this from the workspace you intend to clean. It recursively deletes
# build/, install/, and log/ there. Source files in src/ are left in place.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/clean.sh
#
# A successful run leaves those three directories absent.
#

set -x
rm -rf build/ install/ log/
set +x

