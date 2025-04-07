from PyQt5.QtWidgets import (QMainWindow, QGridLayout)

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()

        self.grid = QGridLayout(self)
        