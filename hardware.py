import numpy as np
from PyQt5.QtWidgets import (QGraphicsItemGroup, QGraphicsRectItem, QGraphicsEllipseItem)
from PyQt5.QtGui import (QColor)

class Motor:
    def __init__(self, rpm, momentOfInertia):
        self.state = np.array([
            [0.0], # Position (Radians)                   [0]
            [0.0], # Velocity (Radians / Seconds)         [1]
            [0.0], # Acceleration (Radians / Seconds^2)   [2] 
            ])
        
        self.dt = 0.01 # 100 Hz

        # Motor Constants
        self._RPM = rpm # Rotations Per Minute 
        self._MOI = momentOfInertia # Moment of Inertia (kg * m^2)
        self._MAX_VOLTAGE = 12.0 # Volts
        self._RESISTANCE = 2.5 # Ohms
        self._STALL_TORQUE = 2.1 * (100.0 / self._RPM) # Nm
        self._STALL_CURRENT = 2.5 # Amp
        self._TORQUE_CONSTANT = self._STALL_TORQUE / self._STALL_CURRENT
        self._BACK_EMF = (12.0 * 60) / (600.0 * 2.0 * np.pi) # Volts / Rad / Seconds
        self._MAX_VELOCITY = (self._RPM * 2 * np.pi) / 60.0 # Radians / Seconds

        self.voltage = 0.0 # Volts
        self.current = 0.0 # Amps
        self.torque = 0.0 # Nm

    def calculateFriction(self):
        # Coulomb Friction (Constant)
        coulomb = 0.11

        # Dynamic Friction (Proportional to Velocity)
        dynamic = 0.0025 * self.state[1][0]

        # Static Friction (Threshold)
        static = 0.03 if abs(self.state[1][0]) < 5 else 0.0

        # Return Frictional Force (Opposite of Velocity)
        return np.sign(self.state[1][0]) * (coulomb + static) + dynamic

    def update(self):

        # Calculate Acceleration
        self.current = (self.voltage - self.state[1][0] * self._BACK_EMF) / self._RESISTANCE
        self.torque = self._TORQUE_CONSTANT * self.current - self.calculateFriction()
        self.state[2][0] = self.torque / self._MOI

        # Update State
        self.state[1][0] += self.state[2][0] * self.dt
        self.state[0][0] += self.state[1][0] * self.dt

    def setVoltage(self, voltage):
        self.voltage = max(-self._MAX_VOLTAGE, min(voltage, self._MAX_VOLTAGE))

def lerpColors(color1, color2, t):
    r1, g1, b1 = color1
    r2, g2, b2 = color2
    
    r = int(r1 + (r2 - r1) * t)
    g = int(g1 + (g2 - g1) * t)
    b = int(b1 + (b2 - b1) * t)
    
    return QColor(r, g, b)

class Robot:
    def __init__(self, weight, motorCount, wheelDiameter, wheelRpm, trackWidth, trackLength, width, length, inchesToScreenScale, scene, momentOfInertia = None):
        self.state = np.array([
            [72.0], # X Position (Inches)                       [0]
            [72.0], # Y Position (Inches)                       [1]
            [0.0], # Theta (Radians)                            [2]
            [0.0], # Linear Velocity (Inches / Seconds^2)       [3]
            [0.0], # Angular Velocity (Radians / Seconds)       [4]
            [0.0], # Linear Acceleration (Inches / Seconds^2)   [5]
            [0.0], # Angular Acceleration (Radians / Seconds)   [6]
            ])
        
        self.dt = 0.01 # 100 Hz

        # Robot Constants
        self._WEIGHT = weight                 # Pounds
        self._MOTOR_COUNT = motorCount        # Scalar
        self._WHEEL_DIAMETER = wheelDiameter  # Inches
        self._WHEEL_RPM = wheelRpm            # Rotations Per Minute
        self._TRACK_WIDTH = trackWidth        # Inches
        self._TRACK_LENGTH = trackLength      # Inches
        self._WIDTH = width                   # Inches
        self._LENGTH = length                 # Inches
        self._TREAD_WIDTH = 2                 # Inches

        self._MOI = (
            ((0.5 * (self._WEIGHT * 0.45359237 * ((self._WHEEL_DIAMETER) / 39.3701) ** 2) / self._MOTOR_COUNT)) # Estimate Moment of Inertia
            if momentOfInertia == None 
            else momentOfInertia # Using Measured Moment of Inertia
        ) # kg * m^2

        # Hardware
        self.leftMotor = Motor(self._WHEEL_RPM, self._MOI)
        self.rightMotor = Motor(self._WHEEL_RPM, self._MOI)

        # Graphic
        self._SCALAR = inchesToScreenScale
        self.graphic = QGraphicsItemGroup()
        self.graphicItems = {
            'robot' : QGraphicsRectItem(0, 0, self._WIDTH * self._SCALAR, self._LENGTH * self._SCALAR),             # Robot Bounding Box
            'center': QGraphicsEllipseItem(0, 0, 10, 10),                                                           # Center Pos of robot
            'theta' : QGraphicsRectItem(0, 0, 0, self._LENGTH * self._SCALAR),                                      # Theta Indicator
            'left'  : QGraphicsRectItem(0, 0, self._TREAD_WIDTH * self._SCALAR, self._TRACK_LENGTH * self._SCALAR), # Left Wheels
            'right' : QGraphicsRectItem(0, 0, self._TREAD_WIDTH * self._SCALAR, self._TRACK_LENGTH * self._SCALAR), # Right Wheels
        }

        for item in self.graphicItems.values():
            self.graphic.addToGroup(item)

        self.scene = scene
        self.scene.addItem(self.graphic)

    def update(self):
        # Update Motors
        self.leftMotor.update()
        self.rightMotor.update()

        # Convert Motor Acceleration to Wheel Acceleration
        leftAccel = self.leftMotor.state[2][0] * self._WHEEL_DIAMETER / 2.0   # Inches / Seconds^2
        rightAccel = self.rightMotor.state[2][0] * self._WHEEL_DIAMETER / 2.0 # Inches / Seconds^2

        # Convert Wheel Acceleration to Robot Acceleration
        tangentAccel = (leftAccel - rightAccel) / 2.0                        # Inches / Seconds^2
        angularAccel = (leftAccel - rightAccel) / self._TRACK_WIDTH          # Radians / Seconds^2

        # Update Robot Acceleration
        self.state[5][0] = (rightAccel + tangentAccel)
        self.state[6][0] = (angularAccel)


        # Update Robot State
        self.state[4][0] += self.state[6][0] * self.dt # Update Angular Vel
        self.state[3][0] += self.state[5][0] * self.dt # Update Linear Vel
        self.state[2][0] += self.state[4][0] * self.dt # Update Theta
        self.state[2][0] = np.fmod(self.state[2][0], np.pi * 2.0)
        self.state[1][0] += self.state[3][0] * np.sin(self.state[2][0]) * self.dt # Update X
        self.state[0][0] += self.state[3][0] * np.cos(self.state[2][0]) * self.dt # Update Y


        # Update Graphics
        self.updateGraphics()

    def updateGraphics(self):
        # Update Graphic
        thetaDegrees = self.state[2][0] * 180.0 / np.pi - 90
        self.graphicItems['robot'].setPos(
            (-self._WIDTH / 2.0) * self._SCALAR, # Set to robot pos shifted to corner of robot
            (-self._LENGTH / 2.0) * self._SCALAR 
        )                                  
        self.graphicItems['robot'].setBrush(QColor('black'))
        self.graphicItems['robot'].setPen(QColor('yellow'))

        self.graphicItems['center'].setPos(-5,-5) # Set to the center of robot
        self.graphicItems['center'].setBrush(QColor('yellow'))

        self.graphicItems['theta'].setPos(0,0) # Set to the center of robot
        self.graphicItems['theta'].setPen(QColor('yellow'))

        self.graphicItems['right'].setPos(
            (0 - self._TRACK_WIDTH / 2.0) * self._SCALAR, # Set wheels to tl corner of robot
            (0 - self._TRACK_LENGTH / 2.0) * self._SCALAR 
        )
        self.graphicItems['right'].setPen(QColor('yellow'))
        self.graphicItems['right'].setBrush(lerpColors((0,0,0), (255, 255, 255), np.fabs(self.rightMotor.state[1][0]) / self.rightMotor._MAX_VELOCITY))

        self.graphicItems['left'].setPos(
            (self._TRACK_WIDTH / 2.0 - self._TREAD_WIDTH) * self._SCALAR, # Set wheels to tr corner of robot tw
            (-self._TRACK_LENGTH / 2.0) * self._SCALAR                     
        )
        self.graphicItems['left'].setPen(QColor('yellow'))
        self.graphicItems['left'].setBrush(lerpColors((0,0,0), (255, 255, 255), np.fabs(self.leftMotor.state[1][0]) / self.leftMotor._MAX_VELOCITY))
       

        # Move robot to robot pos
        self.graphic.setPos(self.state[0][0] * self._SCALAR, self.state[1][0] * self._SCALAR)
        self.graphic.setRotation(thetaDegrees)

    def setPosition(self, x, y, theta):
        self.state[0][0] = x
        self.state[1][0] = y
        self.state[2][0] = theta

    def getPosition(self):
        return np.array([self.state[0][0], self.state[1][0], self.state[2][0]])
    
