#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Map joystick (sensor_msgs/Joy) to MAVROS RC input (/iris_0/mavros/rc/in).

- Axes are mapped to roll, pitch, throttle, yaw by default.
- Buttons can toggle AUX channels.
- Outputs PWM in [1000, 2000], with configurable center and scaling.

ROS Params (all optional):
- ~topic_joy: string, Joy topic to subscribe (default: /joy)
- ~topic_rcin: string, RCIn topic to publish (default: /iris_0/mavros/rc/in)
- ~axis_map: dict, mapping names to axis indices, e.g. {roll:0, pitch:1, throttle:2, yaw:3}
- ~axis_invert: dict, booleans to invert axes, e.g. {roll:false, pitch:true, throttle:false, yaw:false}
- ~buttons_map: dict, mapping AUX channel indices (5..8) to button indices, e.g. {5:0, 6:1}
- ~pwm_min: int, default 1000
- ~pwm_max: int, default 2000
- ~pwm_center: int, default 1500 (used for centered axes)
- ~deadzone: float, default 0.05
- ~rssi: int, default 100

Usage:
- Ensure a joystick driver publishes /joy (e.g., joy_node).
- Run this script and adjust params via rosparam or a launch file.
"""

import rospy
from sensor_msgs.msg import Joy
from mavros_msgs.msg import RCIn

class JoyToRCIn:
    def __init__(self):
        self.topic_joy = rospy.get_param('~topic_joy', '/joy')
        self.topic_rcin = rospy.get_param('~topic_rcin', '/iris_0/mavros/rc/in')
        self.axis_map = rospy.get_param('~axis_map', {
            'roll': 0,
            'pitch': 1,
            'throttle': 2,
            'yaw': 3,
        })
        self.axis_invert = rospy.get_param('~axis_invert', {
            'roll': False,
            'pitch': True,
            'throttle': False,
            'yaw': False,
        })
        self.buttons_map = rospy.get_param('~buttons_map', {
            "5": 0,
            "6": 1,
            "7": 2,
            "8": 3,
        })
        # Map AUX channels (5..8) from joystick axes indices for 3-position switches
        # Example: {"5": 4, "6": 5, "7": 6, "8": 7}
        self.aux_axes = rospy.get_param('~aux_axes', {
            "5": 4,
            "6": 5,
            "7": 6,
            "8": 7,
        })
        self.pwm_min = int(rospy.get_param('~pwm_min', 1000))
        self.pwm_max = int(rospy.get_param('~pwm_max', 2000))
        self.pwm_center = int(rospy.get_param('~pwm_center', 1500))
        self.deadzone = float(rospy.get_param('~deadzone', 0.05))
        self.rssi = int(rospy.get_param('~rssi', 100))

        self.pub = rospy.Publisher(self.topic_rcin, RCIn, queue_size=10)
        self.sub = rospy.Subscriber(self.topic_joy, Joy, self.cb_joy, queue_size=10)
        rospy.loginfo('joy_to_rcin: joy=%s -> rcin=%s', self.topic_joy, self.topic_rcin)

    def axis_to_pwm(self, val, centered=True, invert=False):
        val = max(-1.0, min(1.0, val))
        if invert:
            val = -val
        if abs(val) < self.deadzone:
            val = 0.0
        if centered:
            half_range = (self.pwm_max - self.pwm_min) / 2.0
            pwm = int(round(self.pwm_center + val * half_range))
        else:
            t = (val + 1.0) / 2.0
            pwm = int(round(self.pwm_min + t * (self.pwm_max - self.pwm_min)))
        return max(self.pwm_min, min(self.pwm_max, pwm))

    def cb_joy(self, msg):
        channels = [self.pwm_center] * 18
        axes = msg.axes if msg.axes is not None else []
        idx = self.axis_map.get('roll', None)
        if idx is not None and idx < len(axes):
            channels[0] = self.axis_to_pwm(axes[idx], centered=True, invert=self.axis_invert.get('roll', False))
        idx = self.axis_map.get('pitch', None)
        if idx is not None and idx < len(axes):
            channels[1] = self.axis_to_pwm(axes[idx], centered=True, invert=self.axis_invert.get('pitch', False))
        idx = self.axis_map.get('throttle', None)
        if idx is not None and idx < len(axes):
            channels[2] = self.axis_to_pwm(axes[idx], centered=False, invert=self.axis_invert.get('throttle', False))
        idx = self.axis_map.get('yaw', None)
        if idx is not None and idx < len(axes):
            channels[3] = self.axis_to_pwm(axes[idx], centered=True, invert=self.axis_invert.get('yaw', False))

        buttons = msg.buttons if msg.buttons is not None else []
        for ch_key, bidx in self.buttons_map.items():
                # rosparam may load keys as strings; normalize to int
                try:
                    ch = int(ch_key)
                except Exception:
                    rospy.logwarn("joy_to_rcin: invalid buttons_map key=%s", str(ch_key))
                    continue
                if 1 <= ch <= 18:
                    if bidx is not None and bidx < len(buttons):
                        channels[ch - 1] = self.pwm_max if buttons[bidx] else self.pwm_min

        # AUX axes mapping for 3-position switches: low/mid/high -> min/center/max
        for ch_key, axis_idx in self.aux_axes.items():
            try:
                ch = int(ch_key)
            except Exception:
                rospy.logwarn("joy_to_rcin: invalid aux_axes key=%s", str(ch_key))
                continue
            if not isinstance(axis_idx, int) or axis_idx >= len(axes):
                continue
            val = axes[axis_idx]
            # Tri-state: [-1] -> min, [~0] -> center, [+1] -> max
            if val > 0.5:
                channels[ch - 1] = self.pwm_max
            elif val < -0.5:
                channels[ch - 1] = self.pwm_min
            else:
                channels[ch - 1] = self.pwm_center

        rcin = RCIn()
        rcin.header.stamp = rospy.Time.now()
        rcin.rssi = self.rssi
        rcin.channels = channels
        self.pub.publish(rcin)


def main():
    rospy.init_node('joy_to_rcin')
    JoyToRCIn()
    rospy.spin()

if __name__ == '__main__':
    main()
