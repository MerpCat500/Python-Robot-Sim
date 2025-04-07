from joystick import XboxController
import numpy as np
from utilities import (TargetPosition, PID)
from hardware import Robot

joy = XboxController()

# Controller Class
class ManualControl:
    def __init__(self, robot: Robot):
        self.robot = robot
    
    def update(self, MouseTarget):
        # Get Joystick Values
        left, right = (12 * joy.LeftJoystickY * -1, 12 * joy.RightJoystickY * -1)

        # Update Motor Voltages
        self.robot.leftMotor.setVoltage(left)
        self.robot.rightMotor.setVoltage(right)

# No Controller Class
class NoController:
    def __init__(self, robot: Robot):
        self.robot = robot

    def update(self, MouseTarget):
        # Stops robot and does nothing else, hence 'NoController'
        self.robot.leftMotor.setVoltage(0)
        self.robot.rightMotor.setVoltage(0)

# Positional PID Controller
class PidController:
    def __init__(self, linearPID:PID, angularPID: PID, robot: Robot):
        # Angular and Linear Controllers
        self.linearPID = linearPID
        self.angularPID = angularPID
        self.robot = robot

    def update(self, MouseTarget):
        # Make Inputs more useable
        target = np.array(MouseTarget) 
        currentPose = self.robot.getPosition()
        deltaPose = ((target[0] - currentPose[0]), (target[1] - currentPose[1]))
        
        # Calculate Error
        linearError = np.hypot(deltaPose[0], deltaPose[1])
        angularError = np.arctan2(deltaPose[1], deltaPose[0]) - currentPose[2]
        angularError = np.fmod(angularError, np.pi * 2.0)

        # # Sanatize Angular Error
        if np.fabs(angularError) > np.pi:
            if angularError > 0:
                angularError -= np.pi * 2.0
            else:
                angularError += np.pi * 2.0

        # Calculate PID Output
        linearOut = self.linearPID.update(linearError) * np.cos(angularError)
        angularOut = self.angularPID.update(angularError)

        # Add Settling Behavior
        if (np.fabs(linearError) < 7):
            angularOut = 0
            linearOut *= 0.6
        
        # Calculate Left / Right
        leftPower = linearOut + angularOut
        rightPower = linearOut - angularOut

        # Normalize Power
        ratio = max(np.fabs(leftPower), np.fabs(rightPower)) / 12.0
        if ratio > 1:
            leftPower /= ratio
            rightPower /= ratio

        # Update Motors if Controller Trigger is pressed
        if (joy.RightTrigger > 1):
            self.robot.leftMotor.setVoltage(leftPower)
            self.robot.rightMotor.setVoltage(rightPower)
        else:
            self.robot.leftMotor.setVoltage(0)
            self.robot.rightMotor.setVoltage(0)

class AutonSimulator:
    def __init__(self, robot: Robot, screenScalar: float, scene):
        # Initialize Robot and Scene
        self.robot = robot
        self.scene = scene
        self.scalar = screenScalar

        # Initialize Waypoints
        self.waypoints = []

        # Last Button Presses
        self.lastButtons = joy.readButtons()

    def update(self, MouseTarget):
        if (joy.A and not self.lastButtons['A']):
            self.waypoints.append(TargetPosition(MouseTarget[0], MouseTarget[1], 0, self.scene, self.scalar, len(self.waypoints)))
            
        if (joy.B and not self.lastButtons['B']):
            self.robot.setPosition(self.waypoints[0].x, self.waypoints[0].y, self.waypoints[0].theta)

        self.lastButtons = joy.readButtons()