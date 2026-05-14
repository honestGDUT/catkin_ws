#!/usr/bin/env zsh

dir=$( cd -- "$( dirname -- "${(%):-%x}" )" &> /dev/null && pwd )
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:${dir}/models
export GAZEBO_RESOURCE_PATH=$GAZEBO_RESOURCE_PATH:${dir}/urdf
export GAZEBO_PLUGIN_PATH=$GAZEBO_PLUGIN_PATH:${dir}/plugins
