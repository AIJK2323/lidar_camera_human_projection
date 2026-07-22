## USING A VIRTUAL ENVIRONMENT TO RUN MEDIAPIPE ON ROS2

cd ~

python3 -m venv mediapipe_env

## ACTIVATE IT

source ~/mediapipe_env/bin/activate 

(mediapipe_env)

## INSTALL NEEDED TOOLS

pip install --upgrade pip setuptools wheel

## DEPENDENCIES 

MediaPipe 0.10.21
NumPy 1.26.4
protobuf 4.25.3
OpenCV 4.11.0

## INSTALLING THEM:

pip install protobuf==4.25.3

pip install opencv-python==4.11.0.86

pip install mediapipe==0.10.21

python3 -m pip show mediapipe protobuf numpy

## TESTING: 

python3

import mediapipe as mp
import numpy as np

print(mp.__version__)
print(np.__version__)

pose = mp.solutions.pose.Pose()

print("MediaPipe works")

exit()

## HOW TO RUN MEDIAPIPE NODE:

source /opt/ros/jazzy/setup.bash

source ~/mediapipe_env/bin/activate

export PYTHONNOUSERSITE=1

export PYTHONPATH=$HOME/mediapipe_env/lib/python3.12/site-packages:$PYTHONPATH

source install/setup.bash

ros2 run mediapipe_pose pose_node
