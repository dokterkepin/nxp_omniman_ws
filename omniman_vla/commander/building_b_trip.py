#!/usr/bin/env python3
"""
Building B trip: B 1F -> elevator -> ride up -> goal on 4F.

  1. Nav2 to b1f_elevator (facing the door), sent again until it arrives.
  2. Wait for the door ahead to open, drive straight into the car.
  3. Wait for the door behind to close, switch to map B4F with the robot at
     b4f_elevator (where it stands in the car, in the B4F map).
  4. Nav2 to b4f_goal, sent again until it arrives. While the car is moving
     the door is shut and Nav2 keeps failing; once it opens on 4F the path
     is free and the robot drives out.

Needs: Nav2 running on map A1F (it includes B 1F), robot localised (set the
pose in RViz), and the places b1f_elevator (A1F), b4f_elevator and b4f_goal (B4F)
in poses.yaml.

Run:  ros2 run omniman_vla building_b_trip.py
"""

from omniman_vla.trip import Trip

NEXT_MAP = 'B4F'
PLACES = ['b1f_elevator', 'b4f_elevator', 'b4f_goal']


def main():
    trip = Trip('building_b_trip')
    try:
        problems = trip.missing(PLACES, [NEXT_MAP])
        if problems:
            for line in problems:
                trip.log.error(line)
            return
        trip.wait_for_nav2()
        input('Building B trip. Press Enter to start (the robot will move)... ')

        trip.go('b1f_elevator')
        trip.wait_door('front', True)
        if not trip.drive(float(trip.settings['elevator_drive_m'])):
            trip.log.error('could not drive into the elevator - stopping')
            return
        trip.wait_door('back', False)
        if not trip.switch_map(NEXT_MAP, 'b4f_elevator'):
            return
        trip.go('b4f_goal')
        trip.log.info('building B trip done')
    except KeyboardInterrupt:
        trip.stop()
    finally:
        trip.close()


if __name__ == '__main__':
    main()
