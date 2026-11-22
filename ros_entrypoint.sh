#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source /opt/vendor_ws/install/setup.bash
if [ -f /mxck2_ws/install/setup.bash ]; then
    source /mxck2_ws/install/setup.bash
fi
exec "$@"
