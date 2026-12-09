#!/usr/bin/env python3
"""
Building B trip: B 1F -> elevator -> ride up -> office on 4F.

  0. The robot stands at b1f_enter (the same spot every time); the trip tells
     AMCL it is there, so nobody sets the pose in RViz.
  1. Nav2 to b1f_elevator (inside the car), sent again until it arrives. While
     the door is shut Nav2 keeps failing and replanning; once it opens the
     robot drives in.
  2. Straight away: switch to map B4F with the robot at b4f_elevator (the same
     spot inside the car, in the B4F map).
  3. Nav2 to b4f_office, sent again until it arrives. The car is moving, the
     door is shut and Nav2 keeps failing; once it opens on 4F the robot
     drives out.

Needs: Nav2 running on map A1F (it includes B 1F), and the places b1f_enter
and b1f_elevator (A1F), b4f_elevator and b4f_office (B4F) in poses.yaml.

Run:  ros2 run omniman_vla building_b_trip.py
"""

from omniman_vla.trip import Trip

NEXT_MAP = 'B4F'
PLACES = ['b1f_enter', 'b1f_elevator', 'b4f_elevator', 'b4f_office']


def main():
    trip = Trip('building_b_trip')
    try:
        problems = trip.missing(PLACES, [NEXT_MAP])
        if problems:
            for line in problems:
                trip.log.error(line)
            return
        trip.wait_for_nav2()
        trip.set_pose('b1f_enter')

        trip.go('b1f_elevator')
        trip.switch_map(NEXT_MAP, 'b4f_elevator')
        trip.go('b4f_office')
        trip.log.info('building B trip done')
    except KeyboardInterrupt:
        trip.stop()
    finally:
        trip.close()


if __name__ == '__main__':
    main()
