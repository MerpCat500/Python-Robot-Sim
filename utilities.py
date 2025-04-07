from PyQt5.QtWidgets import (QGraphicsEllipseItem, QDialog, QDialogButtonBox, QVBoxLayout, QLabel, QDoubleSpinBox)
from PyQt5.QtGui import (QColor)
import numpy as np


# PID Controller Class
class PID:
    def __init__(self, constants):
        self.kp, self.ki, self.kd = constants
        self.P, self.I, self.D = (0.0, 0.0, 0.0)
        self.errorPrev = 0.0
        self.dt = 0.01 # 100 Hz

    def update(self, error):
        self.P = error
        self.I += (error + self.errorPrev) / 2 * self.dt
        self.D = (error - self.errorPrev) / self.dt

        self.errorPrev = error
        return self.P * self.kp + self.I * self.ki + self.D * self.kd
    
class PositionDialog(QDialog):
    def __init__(self, title, parent=None, default=(0, 0, 0)):
        # Tie Dialog to Parent
        super().__init__(parent=parent)
        self.setWindowTitle(title)
        
        # Default Values
        self.x, self.y, self.theta = default

        # Create Buttons
        QBtn = QDialogButtonBox.Ok | QDialogButtonBox.Cancel

        self.buttonBox = QDialogButtonBox(QBtn)
        self.buttonBox.accepted.connect(self.accept)
        self.buttonBox.rejected.connect(self.reject)

        # Create Layout
        layout = QVBoxLayout()

        # Add all the widgets
        self.widgets = [QLabel("Set X Position"), QDoubleSpinBox(), QLabel("Set Y Position"), QDoubleSpinBox(), QLabel("Set Theta Position"), QDoubleSpinBox()]

        # Update to ranges
        self.widgets[1].setRange(0, 144)
        self.widgets[3].setRange(0, 144)
        self.widgets[5].setRange(-360, 360)

        # Update to current values
        self.widgets[1].setValue(self.x)
        self.widgets[3].setValue(self.y)
        self.widgets[5].setValue(self.theta)


        for widget in self.widgets:
            layout.addWidget(widget)

        layout.addWidget(self.buttonBox)
        self.setLayout(layout)
        
    def getValue(self):
        return (self.widgets[1].value(), self.widgets[3].value(), self.widgets[5].value())

class TargetPosition:
    def __init__(self, x, y, theta, scene, sceneScalar, index):
        # Positional Data (Respect to field)
        self.x = x          # Inches
        self.y = y          # Inches
        self.theta = theta  # Radians
        
        # Index in the Path
        self.index = index

        # Scene
        self.scene = scene
        self.scalar = sceneScalar

        # Scene Graphics
        self.width = 20
        self.height = 20
        self.graphic = QGraphicsEllipseItem(0, 0, self.width, self.height)
        self.graphic.setBrush(QColor("green"))
        self.graphic.setPos(x * self.scalar - self.width/2, y * self.scalar - self.height/2)

        # Allow for Selection
        self.graphic.mousePressEvent = self.onSelect

        # Add to Scene
        self.scene.addItem(self.graphic)

    def onSelect(self, event):
        self.graphic.setBrush(QColor("yellow"))

        # Open Dialog
        dialog = PositionDialog(f"Set Position of Point {self.index}", self.scene.views()[0].window(), (self.x, self.y, self.theta))

        # If excepted, update position
        if dialog.exec():
            self.x, self.y, self.theta = dialog.getValue()
            self.theta *= np.pi / 180
            self.graphic.setPos(self.x * self.scalar - self.width/2, self.y * self.scalar - self.height/2)

        self.unselect()

    def unselect(self):
        self.graphic.setBrush(QColor("green"))
        self.graphic.update()
        
