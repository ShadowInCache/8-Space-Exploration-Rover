#!/usr/bin/env python3
"""
Mars Rover Teleop — WASD / Arrow Keys
======================================
Controls:
  W  or Arrow-UP     : forward
  S  or Arrow-DOWN   : backward
  A  or Arrow-LEFT   : turn left  (move + rotate)
  D  or Arrow-RIGHT  : turn right (move + rotate)
  Q                  : rotate left  in place
  E                  : rotate right in place
  Space              : full stop
  Ctrl-C             : quit

Speed adjustment:
  +  (or =)  : increase linear speed
  -           : decrease linear speed
  [           : increase angular speed
  ]           : decrease angular speed
"""

import sys
import tty
import termios
import select
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# --------------------------------------------------------------------------- #
# Key codes
# --------------------------------------------------------------------------- #
KEY_W     = 'w'
KEY_S     = 's'
KEY_A     = 'a'
KEY_D     = 'd'
KEY_Q     = 'q'
KEY_E     = 'e'
KEY_SPACE = ' '
KEY_PLUS  = '+'
KEY_EQ    = '='
KEY_MINUS = '-'
KEY_LBKT  = '['
KEY_RBKT  = ']'

# Arrow keys are escape sequences: ESC [ A/B/C/D
ARROW_UP    = '\x1b[A'
ARROW_DOWN  = '\x1b[B'
ARROW_RIGHT = '\x1b[C'
ARROW_LEFT  = '\x1b[D'

# --------------------------------------------------------------------------- #
# Default speeds
# --------------------------------------------------------------------------- #
LIN_SPEED_DEFAULT  = 0.4   # m/s
ANG_SPEED_DEFAULT  = 0.8   # rad/s
LIN_SPEED_STEP     = 0.05
ANG_SPEED_STEP     = 0.1
LIN_SPEED_MIN      = 0.05
LIN_SPEED_MAX      = 1.5
ANG_SPEED_MIN      = 0.1
ANG_SPEED_MAX      = 2.5

BANNER = """
╔══════════════════════════════════════════╗
║      Mars Rover Teleop  (WASD/Arrows)    ║
╠══════════════════════════════════════════╣
║  W / ↑  : forward                        ║
║  S / ↓  : backward                       ║
║  A / ←  : turn left                      ║
║  D / →  : turn right                     ║
║  Q      : rotate left  (in place)        ║
║  E      : rotate right (in place)        ║
║  SPACE  : stop                           ║
║  + / -  : adjust linear speed            ║
║  [ / ]  : adjust angular speed           ║
║  Ctrl-C : quit                           ║
╚══════════════════════════════════════════╝
"""


def get_key(timeout=0.1):
    """Read one keypress (or escape sequence) from stdin, non-blocking."""
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if not rlist:
            return ''
        ch = sys.stdin.read(1)
        # Detect escape sequences (arrow keys)
        if ch == '\x1b':
            rlist2, _, _ = select.select([sys.stdin], [], [], 0.05)
            if rlist2:
                seq = sys.stdin.read(2)
                ch = ch + seq
        return ch
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


class MarsTeleop(Node):

    def __init__(self):
        super().__init__('mars_teleop')
        self._pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._lin = LIN_SPEED_DEFAULT
        self._ang = ANG_SPEED_DEFAULT
        self._last_twist = Twist()

    def _publish(self, linear: float, angular: float):
        msg = Twist()
        msg.linear.x  = linear
        msg.angular.z = angular
        self._pub.publish(msg)
        self._last_twist = msg

    def _stop(self):
        self._publish(0.0, 0.0)

    def _status(self):
        print(f'\r  lin={self._lin:.2f} m/s  ang={self._ang:.2f} rad/s    ', end='', flush=True)

    def run(self):
        print(BANNER)
        self._status()
        try:
            while rclpy.ok():
                key = get_key(timeout=0.1)

                if not key:
                    # No key held — stop
                    self._stop()
                    continue

                k = key.lower()

                if k in ('\x03', '\x04'):        # Ctrl-C / Ctrl-D
                    break
                elif k in (KEY_W, ARROW_UP):
                    self._publish(self._lin, 0.0)
                elif k in (KEY_S, ARROW_DOWN):
                    self._publish(-self._lin, 0.0)
                elif k in (KEY_A, ARROW_LEFT):
                    self._publish(self._lin * 0.5, self._ang)
                elif k in (KEY_D, ARROW_RIGHT):
                    self._publish(self._lin * 0.5, -self._ang)
                elif k == KEY_Q:
                    self._publish(0.0, self._ang)
                elif k == KEY_E:
                    self._publish(0.0, -self._ang)
                elif k == KEY_SPACE:
                    self._stop()
                elif k in (KEY_PLUS, KEY_EQ):
                    self._lin = min(self._lin + LIN_SPEED_STEP, LIN_SPEED_MAX)
                    self._status()
                elif k == KEY_MINUS:
                    self._lin = max(self._lin - LIN_SPEED_STEP, LIN_SPEED_MIN)
                    self._status()
                elif k == KEY_LBKT:
                    self._ang = min(self._ang + ANG_SPEED_STEP, ANG_SPEED_MAX)
                    self._status()
                elif k == KEY_RBKT:
                    self._ang = max(self._ang - ANG_SPEED_STEP, ANG_SPEED_MIN)
                    self._status()

        except Exception as exc:
            self.get_logger().error(f'Teleop error: {exc}')
        finally:
            self._stop()
            print('\nStopped.')


def main(args=None):
    rclpy.init(args=args)
    node = MarsTeleop()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
