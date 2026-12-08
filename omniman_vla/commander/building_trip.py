#!/usr/bin/env python3
"""
Building A trip: lab on 4F -> elevator -> ride down -> exit on 1F.

  1. Nav2 to a4f_elevator (facing the door), sent again until it arrives.
  2. Wait for the door ahead to open, drive straight into the car.
  3. Wait for the door behind to close, switch to map A1F with the robot at
     a1f_elevator (where it stands in the car, in the A1F map).
  4. Nav2 to a1f_exit, sent again until it arrives. While the car is moving
     the door is shut and Nav2 keeps failing; once it opens on 1F the path
     is free and the robot drives out.

Needs: Nav2 running on map A4F, robot localised (set the pose in RViz), and
the places a4f_elevator (A4F), a1f_elevator and a1f_exit (A1F) in poses.yaml.

Run:  ros2 run omniman_vla building_trip.py
"""

from omniman_vla.trip import Trip

NEXT_MAP = 'A1F_v4'
PLACES = ['a4f_elevator', 'a1f_elevator', 'a1f_exit']


def main():
    trip = Trip('building_trip')
    try:
        problems = trip.missing(PLACES, [NEXT_MAP])
        if problems:
            for line in problems:
                trip.log.error(line)
            return
        trip.wait_for_nav2()
        input('Building A trip. Press Enter to start (the robot will move)... ')

        trip.go('a4f_elevator')
        trip.wait_door('front', True)
        if not trip.drive(float(trip.settings['elevator_drive_m'])):
            trip.log.error('could not drive into the elevator - stopping')
            return
        trip.wait_door('back', False)
        if not trip.switch_map(NEXT_MAP, 'a1f_elevator'):
            return
        trip.go('a1f_exit')
        trip.log.info('building A trip done')
    except KeyboardInterrupt:
        trip.stop()
    finally:
        trip.close()


if __name__ == '__main__':
    main()
