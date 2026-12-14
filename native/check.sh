#!/bin/sh
# From a checkout beside the robotics packages. No interpreter or simulator required.
set -eu
cd "$(dirname "$0")"
mkdir -p build/tests
for test in tests/*.cpp; do
    name=$(basename "$test" .cpp)
    "${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -pedantic -O2 -Iinclude \
        -I../../robotics-belief/include -I../../perception-lab/include \
        -I../../prediction-lab/src/prediction_lab/include -I../../motion-planning-lab/include \
        -I../../reasoning-lab/src/reasoning_lab/include -I../../control-lab/src/control_lab/include \
        -I../../robotics-safety/include "$test" -o "build/tests/$name"
    "build/tests/$name"
    echo "$name passed"
done
