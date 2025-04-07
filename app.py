if "__main__" == __name__:
    import os
    os.environ["XDG_SESSION_TYPE"] = "xcb"

    from PyQt5.QtWidgets import (QApplication, QMainWindow)
    from sys import argv

    from fieldWidget import FieldWidget

    app = QApplication(argv)
    win = FieldWidget()
    win.show()
    app.exec()