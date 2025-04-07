from PyQt5.QtWidgets import (QMainWindow, QGraphicsScene, QGraphicsView, QGridLayout, QWidget, QComboBox)
from PyQt5.QtGui import (QColor, QPainter, QCursor)
from PyQt5.QtCore import (QTimer)
from hardware import Robot
from controllers import *

class FieldWidget(QMainWindow):
    def __init__(self):
        super().__init__()

        # Constants
        self.WIDGET_WIDTH = 800
        self.WIDGET_HEIGHT = 800
        self.WIDTH_SCALAR =  self.WIDGET_WIDTH / 144
        self.HEIGHT_SCALAR = self.WIDGET_HEIGHT / 144
        self.MARGIN = 100


        # Window Size and Widgets
        self.setMinimumSize(self.WIDGET_WIDTH + self.MARGIN, self.WIDGET_HEIGHT + self.MARGIN)

        # Central Widget
        self.centralWidget = QWidget(self)
        self.setCentralWidget(self.centralWidget)
        
        # Scene and View Widgets
        self.scene = QGraphicsScene(0,0,self.WIDGET_WIDTH,self.WIDGET_HEIGHT, self)
        self.view = QGraphicsView(self.scene)
        self.view.setRenderHint(QPainter.Antialiasing)
        self.view.setMouseTracking(True) # Enable Mouse Tracking for Graphic Event Handling

        # Scene Graphics
        for i in range(0, 6):
            for j in range(0, 6):
                rect = self.scene.addRect(0, 0, 24 * self.WIDTH_SCALAR, 24 * self.HEIGHT_SCALAR, QColor("black"), QColor("grey"))
                rect.setPos(i * 24 * self.WIDTH_SCALAR, j * 24 * self.HEIGHT_SCALAR)

        # Instantiate Robot (Weight, Motor Count, Wheel Diameter, Wheel RPM, Track Width, Track Length, Width, Length, Inches to Screen Scale, Scene)
        self.robot = Robot(14.5, 6, 2.75, 450, 13.5, 13, 15.5, 15, self.WIDTH_SCALAR, self.scene)

        # Controller Options
        self.controllerOptionsWidget = QComboBox(self)
        self.controllerOptions = {
            'None' : NoController(self.robot),
            'Manual' : ManualControl(self.robot),
            'PID Controller' : PidController(PID((1, 0, 0)), PID((8, 0, 0)), self.robot),
            'Path Planner' : AutonSimulator(self.robot, self.WIDTH_SCALAR, self.scene) 
        }
        self.controllerOptionsWidget.addItems(self.controllerOptions.keys())

        # Layout to hold the view
        self.layout = QGridLayout(self.centralWidget)
        self.layout.addWidget(self.view, 1, 1)
        self.layout.addWidget(self.controllerOptionsWidget, 2, 1)
    
        # Render Window
        self.setWindowTitle("Robot Simulator | 2131H")

        # Threading
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update)
        self.timer.start(10)

    def update(self):
        # Get Motor Voltage from current controller
        controller = self.controllerOptions[self.controllerOptionsWidget.currentText()]

        # Calculate Mouse Target in Respect to Field
        cursorRaw = self.view.mapToScene(self.view.mapFromGlobal(QCursor().pos()))
        target = (cursorRaw.x() / self.WIDTH_SCALAR, cursorRaw.y() / self.HEIGHT_SCALAR)
        
        # Update the Controller
        controller.update(target)

        # Pass to Robot Class and update
        self.robot.update()