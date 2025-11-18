#!/usr/bin/env python3
import rospy
import qwiic_scmd
import time
import sys

def main():
	motor_driver=qwiic_scmd.QwiicScmd()

	motor_driver.begin()

	motor_driver.enable()

	motor_driver.set_drive(0, 0, 127)
	motor_driver.set_drive(1, 0, 127)
	time.sleep(5)

	motor_driver.set_drive(0, 1, 127)
	motor_driver.set_drive(1, 1, 127)
	time.sleep(5)

	motor_driver.disable()


if __name__ == '__main__':
	main()
