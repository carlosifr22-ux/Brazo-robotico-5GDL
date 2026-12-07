"""Robotim — dibujo del brazo (vista lateral y vista superior)."""
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPalette, QPen
from PySide6.QtWidgets import QWidget

from cinematica import posiciones

COLORES = ["#e4572e", "#f3a712", "#a8c686", "#29b6b0", "#4f7cac", "#9b5de5"]


class VistaRobot(QWidget):
    """Dibuja los 6 eslabones y, si se da, el punto objetivo (cruz verde)."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(560, 300)
        self.puntos = posiciones([0.0] * 6)
        self.objetivo = None

    def actualizar(self, q, objetivo=None):
        self.puntos = posiciones(q)
        self.objetivo = objetivo
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        texto = self.palette().color(QPalette.ColorRole.Text)
        w, h = self.width(), self.height()
        # (título, índice horizontal, índice vertical, rango horizontal, rango vertical)
        paneles = [("Vista lateral  (X → derecha, Z ↑)", 0, 2, (-40, 40), (-8, 48)),
                   ("Vista superior  (X → derecha, Y ↑)", 0, 1, (-40, 40), (-40, 40))]
        for k, (titulo, ih, iv, (x0, x1), (y0, y1)) in enumerate(paneles):
            marco = QRectF(k * w / 2 + 6, 22, w / 2 - 12, h - 30)
            escala = min(marco.width() / (x1 - x0), marco.height() / (y1 - y0))
            ox = marco.center().x() - escala * (x0 + x1) / 2
            oy = marco.center().y() + escala * (y0 + y1) / 2

            def a_pantalla(u, v, escala=escala, ox=ox, oy=oy):
                return QPointF(ox + escala * u, oy - escala * v)

            p.setPen(texto)
            p.drawText(QPointF(marco.left(), 15), titulo)
            suave = QColor(texto)
            suave.setAlpha(45)
            p.setPen(QPen(suave, 1))
            for g in range(-40, 41, 10):          # cuadrícula cada 10 cm
                if x0 <= g <= x1:
                    p.drawLine(a_pantalla(g, y0), a_pantalla(g, y1))
                if y0 <= g <= y1:
                    p.drawLine(a_pantalla(x0, g), a_pantalla(x1, g))
            eje = QColor(texto)
            eje.setAlpha(140)
            p.setPen(QPen(eje, 1.5))
            p.drawLine(a_pantalla(x0, 0), a_pantalla(x1, 0))
            p.drawLine(a_pantalla(0, y0), a_pantalla(0, y1))
            p.drawText(a_pantalla(x0 + 1.5, y0 + 2.5), "cada cuadro = 10 cm")

            pts = [(pt[ih], pt[iv]) for pt in self.puntos]
            for i in range(6):
                if abs(pts[i][0] - pts[i + 1][0]) + abs(pts[i][1] - pts[i + 1][1]) < 1e-6:
                    continue
                pen = QPen(QColor(COLORES[i]), 6)
                pen.setCapStyle(Qt.PenCapStyle.RoundCap)
                p.setPen(pen)
                p.drawLine(a_pantalla(*pts[i]), a_pantalla(*pts[i + 1]))
            p.setPen(QPen(texto, 1))
            p.setBrush(self.palette().color(QPalette.ColorRole.Base))
            for u, v in pts[:-1]:
                p.drawEllipse(a_pantalla(u, v), 4, 4)
            p.setBrush(QColor("#d90429"))
            p.drawEllipse(a_pantalla(*pts[-1]), 5, 5)          # extremo (herramienta)
            p.setBrush(Qt.BrushStyle.NoBrush)
            if self.objetivo is not None:
                u, v = self.objetivo[ih], self.objetivo[iv]
                p.setPen(QPen(QColor("#2a9d4f"), 2))
                c = a_pantalla(u, v)
                p.drawLine(QPointF(c.x() - 7, c.y()), QPointF(c.x() + 7, c.y()))
                p.drawLine(QPointF(c.x(), c.y() - 7), QPointF(c.x(), c.y() + 7))
        p.end()
