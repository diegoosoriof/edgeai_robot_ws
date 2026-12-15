"""Physical robot assignments and the driver interface shared by both stages."""

import os

ROBOTS = {
    'robot1': ('Dopey', 3),
    'robot2': ('Grumpy', 5),
    'robot3': ('Bashful', 0),
    'robot4': ('Happy', 2),
}
EXPLORER, EXPLORER_DOMAIN = ROBOTS['robot1']
NAV_ODOM = '/part1/nav_odom'


def cmd_vel_gain():
    """The repository adapter multiplies Twist by ten. A standard SI driver uses one."""
    value = os.environ.get('EDGEAI_CMD_VEL_GAIN', '10')
    if value not in ('1', '10'):
        raise ValueError('EDGEAI_CMD_VEL_GAIN must match the driver: 10 for the team adapter or 1 for SI')
    return float(value)


if __name__ == '__main__':
    # The hardware control shell must reach the same domain as the launch.
    print(EXPLORER_DOMAIN)
