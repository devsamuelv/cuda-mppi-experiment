#!/bin/bash

rm -rf /workspace/cuda-mppi-experiment/build
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_CXX_STANDARD=20
