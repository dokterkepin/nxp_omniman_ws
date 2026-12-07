#!/usr/bin/env python3
"""
Building trip, part 1: from the lab on the 4th floor of building A, down the
elevator, to the exit on the 1st floor. A person presses the elevator buttons
and confirms the floor; everything else is autonomous.

    building trip                      mission
     ├─ start on A4F                   SwitchMap: map A4F, AMCL at a4f_lab
     ├─ to the elevator                Navigate: a4f_elevator (facing the door)
     ├─ door opens                     WaitDoorOpen: free distance ahead
     ├─ into the car                   DriveStraight: +elevator_drive_m
     ├─ ride down                      WaitFloor: 1 (a person confirms on /elevator/arrived)
     ├─ door opens behind              WaitDoorOpen: free distance behind
     ├─ out of the car                 DriveStraight: -elevator_drive_m (backwards)
     ├─ now on A1F                     SwitchMap: map A1F, AMCL at a1f_elevator
     └─ to the exit                    Navigate: a1f_exit

The inside of the elevator is on no map: the robot drives straight in and
straight back out, so it ends where it started relative to the door - which
is why a4f_elevator and a1f_elevator must be at the same distance from their
doors, facing them. Mecanum drives backwards just as well, so it never turns
in the car.

Needs, before it can run:
  - maps A4F and A1F (mission.yaml `maps:`) in omniman_navigation/maps/
  - places in poses.yaml, each in its own map's coordinates:
      a4f_lab, a4f_elevator   (map A4F)
      a1f_elevator, a1f_exit  (map A1F)
  - Nav2 with the drive_on_heading behaviour (nav2_params.yaml) and the
    control arbiter (control_launch.py)
Settings (door distances, speeds, timeouts) in config/mission.yaml.

Run:  ros2 run omniman_vla building_trip.py
      ros2 run omniman_vla building_trip.py a4f   4th floor only: lab ->
          elevator -> wait for the door -> into the car, then stop (needs
          only map A4F and the places a4f_lab, a4f_elevator)
"""

import os
import sys

import py_trees
from rclpy.utilities import remove_ros_args

from omniman_vla.mission import (Abort, DriveStraight, Navigate, SwitchMap, WaitDoorOpen,
                                 WaitFloor, run_mission)
from omniman_vla.mission.steps import map_path

ONLY_A4F = 'a4f' in remove_ros_args(sys.argv)[1:]
MAPS = ['A4F'] if ONLY_A4F else ['A4F', 'A1F']
PLACES = (['a4f_lab', 'a4f_elevator'] if ONLY_A4F else
          ['a4f_lab', 'a4f_elevator', 'a1f_elevator', 'a1f_exit'])
START = 'a4f_lab'


def missing(robot):
    """What this mission needs that is not there yet, as a list of lines."""
    lines = []
    maps = robot.cfg.get('maps') or {}
    for name in MAPS:
        if name not in maps:
            lines.append(f'map {name}: not under `maps:` in mission.yaml')
            continue
        for key in ('map', 'keepout'):
            if maps[name].get(key) and not os.path.exists(map_path(maps[name][key])):
                lines.append(f'map {name}: {key} file {map_path(maps[name][key])} not found')
    lines += [f'place {p}: not in poses.yaml' for p in PLACES if p not in robot.cfg['poses']]
    return lines


def build(robot):
    problems = missing(robot)
    if problems:
        return Abort(robot, 'missing - ' + '; '.join(problems))
    ride = float(robot.settings['elevator_drive_m'])
    if ONLY_A4F:
        return py_trees.composites.Sequence('4th floor trip', memory=True, children=[
            SwitchMap(robot, 'A4F', 'a4f_lab'),
            Navigate(robot, 'a4f_elevator'),
            WaitDoorOpen(robot, 'front'),
            DriveStraight(robot, +ride),
        ])
    return py_trees.composites.Sequence('building trip', memory=True, children=[
        SwitchMap(robot, 'A4F', 'a4f_lab'),
        Navigate(robot, 'a4f_elevator'),
        WaitDoorOpen(robot, 'front'),
        DriveStraight(robot, +ride),
        WaitFloor(robot, 1),
        WaitDoorOpen(robot, 'back'),
        DriveStraight(robot, -ride),
        SwitchMap(robot, 'A1F', 'a1f_elevator'),
        Navigate(robot, 'a1f_exit'),
    ])


if __name__ == '__main__':
    run_mission(build, node_name='building_trip', initial_pose=START)
