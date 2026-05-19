#!/bin/bash

cd lib
cmake .
make

cd ..
colcon build