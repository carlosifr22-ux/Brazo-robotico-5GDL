import sys

from PySide6.QtWidgets import QApplication

from ventana import Ventana


def main():
    app = QApplication(sys.argv)
    ventana = Ventana()
    ventana.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
