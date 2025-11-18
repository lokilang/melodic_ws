#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Twist
import time
import qwiic_scmd

# Initialize ROS node FIRST
rospy.init_node('motor_drive', anonymous=True, log_level=rospy.INFO)

MAX_PWM = 255

class MotorControllerSparkfun:
    """
    Complete motor controller for Qwiic SCMD motor driver - Rover 5 Edition
    """
    
    def __init__(self):
        # Parameters
        self.left_trim = rospy.get_param('~left_trim', 0.0)
        self.right_trim = rospy.get_param('~right_trim', 0.0)
        self.max_pwm = rospy.get_param('~max_pwm', 255)
        
        # Rover 5 physical dimensions from datasheet
        self.wheel_diameter = rospy.get_param('~wheel_diameter', 0.122)
        self.wheel_separation = rospy.get_param('~wheel_separation', 0.26)
        self.max_rpm = rospy.get_param('~max_rpm', 100)
        
        # Calculate maximum theoretical speeds
        wheel_circumference = math.pi * self.wheel_diameter
        self.max_linear_speed = (self.max_rpm / 60.0) * wheel_circumference
        self.max_angular_speed = (2.0 * self.max_linear_speed) / self.wheel_separation
        
        rospy.loginfo("Rover 5 Motor Controller Initialized:")
        rospy.loginfo("  Wheel Diameter: %.3f m", self.wheel_diameter)
        rospy.loginfo("  Wheel Separation: %.3f m", self.wheel_separation)
        rospy.loginfo("  Max Linear Speed: %.3f m/s", self.max_linear_speed)
        rospy.loginfo("  Max Angular Speed: %.3f rad/s", self.max_angular_speed)
        
        # Initialize Qwiic motor driver
        try:
            self.driver = qwiic_scmd.QwiicScmd()
            
            # Begin communication with motor driver
            if self.driver.begin():
                rospy.loginfo("Qwiic SCMD motor driver connected for Rover 5")
                # Enable the motor driver
                self.driver.enable()
                rospy.loginfo("Motor driver enabled")
            else:
                rospy.logerr("Failed to connect to Qwiic SCMD motor driver")
                rospy.logerr("Please check I2C connection and try: i2cdetect -y 1")
                rospy.signal_shutdown("Motor driver connection failed")
                return
                
        except Exception as e:
            rospy.logerr("Error initializing motor driver: %s", str(e))
            rospy.signal_shutdown("Motor driver initialization failed")
            return
        
        # Create subscriber
        self.sub = rospy.Subscriber('cmd_vel', Twist, self.twist_listener, queue_size=10)
        
        rospy.loginfo("Rover 5 Motor Controller Ready - Listening for cmd_vel messages...")
        
        self.last_x = -999
        self.last_rot = -999
        
        rospy.on_shutdown(self.stop)
        
    def set_speed(self, left, right):
        """
        Sets motor speeds between [-1.0, 1.0] for Rover 5
        """
        try:
            # Convert normalized speed to PWM (0-255)
            left_pwm = int(abs(left) * MAX_PWM)
            right_pwm = int(abs(right) * MAX_PWM)
            
            # Determine direction (0=forward, 1=reverse for Qwiic driver)
            left_dir = 0 if left >= 0 else 1
            right_dir = 0 if right >= 0 else 1
            
            # Set motor commands
            self.driver.set_drive(0, left_dir, left_pwm)
            self.driver.set_drive(1, right_dir, right_pwm)
            
            rospy.logdebug("Motors: L=%d(%s@%d) R=%d(%s@%d)", 
                          left_dir, "FWD" if left_dir == 0 else "REV", left_pwm,
                          right_dir, "FWD" if right_dir == 0 else "REV", right_pwm)
            
        except Exception as e:
            rospy.logerr("Error setting motor speeds: %s", str(e))
            
    def stop(self):
        """Stop both Rover 5 motors"""
        rospy.loginfo("Stopping Rover 5 motors")
        try:
            self.driver.set_drive(0, 0, 0)
            self.driver.set_drive(1, 0, 0)
            # Optional: disable the motor driver
            # self.driver.disable()
        except Exception as e:
            rospy.logerr("Error stopping motors: %s", str(e))

    def twist_listener(self, msg):
        x = msg.linear.x
        rot = msg.angular.z
        
        if x == self.last_x and rot == self.last_rot:
            return
            
        self.last_x = x
        self.last_rot = rot
        
        # Apply speed limits
        x = max(min(x, self.max_linear_speed), -self.max_linear_speed)
        rot = max(min(rot, self.max_angular_speed), -self.max_angular_speed)
        
        # Differential drive kinematics
        left = x - (rot * self.wheel_separation / 2.0)
        right = x + (rot * self.wheel_separation / 2.0)
        
        # Normalize to [-1, 1] range
        max_wheel_speed = self.max_linear_speed + (self.max_angular_speed * self.wheel_separation / 2.0)
        
        left = max(min(left, max_wheel_speed), -max_wheel_speed) / max_wheel_speed
        right = max(min(right, max_wheel_speed), -max_wheel_speed) / max_wheel_speed
        
        # Apply motor trim
        left = left * (1.0 + self.left_trim)
        right = right * (1.0 + self.right_trim)
        
        # Clamp final values
        left = max(min(left, 1.0), -1.0)
        right = max(min(right, 1.0), -1.0)
        
        rospy.logdebug("CMD_VEL: x=%.3f rot=%.3f -> left=%.3f right=%.3f", x, rot, left, right)
        self.set_speed(left, right)

def main():
    try:
        controller = MotorControllerSparkfun()
        rospy.loginfo("Motor controller started successfully")
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("ROS interrupted")
    except Exception as e:
        rospy.logerr("Motor controller error: %s", str(e))
    finally:
        rospy.loginfo("Motor controller shutdown")

if __name__ == '__main__':
    main()
