"""Robotim — ventana principal.

Dos modos:
  • Cinemática DIRECTA:  muevo los ángulos θ  →  el programa muestra x, y, z, roll, pitch, yaw.
  • Cinemática INVERSA:  doy x, y, z, roll, pitch, yaw  →  el programa calcula los ángulos θ.
En los dos se ve el brazo, la tabla DH y cómo se resuelven las matrices.
"""
import math
import os
import shutil
import time
from pathlib import Path

from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QAction, QBrush, QColor, QFont
from PySide6.QtWidgets import (QAbstractItemView, QAbstractSpinBox, QCheckBox,
                               QComboBox, QDoubleSpinBox, QFileDialog,
                               QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                               QLineEdit, QMainWindow, QPlainTextEdit,
                               QPushButton, QRadioButton, QSlider, QSpinBox,
                               QSplitter, QTableWidget, QTableWidgetItem,
                               QTabWidget, QVBoxLayout, QWidget)

import cinematica as cin
from datos import Calibracion, Proyecto
from panel_secuencias import PanelSecuencias
from puerto import Conexion, ErrorPuerto, a_servo, listar_puertos
from vista import VistaRobot

RUTA_POR_DEFECTO = Path.home() / ".robotim" / "proyecto.json"
NOMBRES_POSE = ["x", "y", "z", "roll", "pitch", "yaw"]


def texto_solo_lectura(alto=None):
    w = QPlainTextEdit()
    w.setReadOnly(True)
    w.setFont(QFont("monospace", 9))
    w.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
    if alto:
        w.setMaximumHeight(alto)
    return w


class Senales(QObject):
    linea = Signal(str)       # líneas que llegan del ESP32 (desde el hilo lector)


class Ventana(QMainWindow):
    interrumpido = Signal()   # el usuario tocó algo: se detiene la secuencia en marcha

    def __init__(self, ruta_proyecto=None, conexion=None):
        super().__init__()
        self.setWindowTitle("Robotim")
        self.resize(1380, 900)
        self.modo = "directa"
        self.q = [0.0] * 6
        self.soluciones = []
        self.sol_activa = None
        self.objetivo_T = None
        self._anim = None

        self.ruta = Path(ruta_proyecto) if ruta_proyecto else RUTA_POR_DEFECTO
        self.proyecto = Proyecto()
        self._cargar_proyecto()

        self.senales = Senales()
        self.conexion = conexion or Conexion()
        self.conexion.al_recibir = self.senales.linea.emit
        self.senales.linea.connect(lambda t: self._log(f"← {t}"))

        self.timer_anim = QTimer(self)
        self.timer_anim.setInterval(25)
        self.timer_anim.timeout.connect(self._tick)
        self.timer_envio = QTimer(self)
        self.timer_envio.setSingleShot(True)
        self.timer_envio.setInterval(100)
        self.timer_envio.timeout.connect(lambda: self._enviar(self.q, 120))

        self.vista = VistaRobot()
        self._crear_ui()
        self._crear_menu()
        self._aplicar_rangos()
        self._mostrar_calibracion()
        self._refrescar_puertos()
        self._estado_conexion()
        self._aplicar_modo()
        self.refrescar()

    # ================= Proyecto =================

    def _cargar_proyecto(self):
        if not self.ruta.exists():
            return
        try:
            self.proyecto = Proyecto.cargar(self.ruta)
        except (ValueError, OSError) as e:
            respaldo = self.ruta.with_suffix(".json.danado")
            try:
                shutil.copy(self.ruta, respaldo)
            except OSError:
                pass
            self._aviso_inicial = f"⚠ No se pudo leer {self.ruta.name} ({e}). Copia en {respaldo.name}"
            self.proyecto = Proyecto()
            QTimer.singleShot(0, lambda: self.mensaje(self._aviso_inicial))

    def guardar_proyecto(self):
        try:
            self.proyecto.guardar(self.ruta)
        except OSError as e:
            self.mensaje(f"⚠ No se pudo guardar el proyecto: {e}")

    def mensaje(self, texto):
        self.statusBar().showMessage(texto, 8000)

    def _crear_menu(self):
        m = self.menuBar().addMenu("&Archivo")
        for texto, accion in [("Abrir proyecto…", self._abrir), ("Guardar proyecto como…", self._guardar_como)]:
            a = QAction(texto, self)
            a.triggered.connect(accion)
            m.addAction(a)
        salir = QAction("Salir", self)
        salir.triggered.connect(self.close)
        m.addAction(salir)

    def _abrir(self):
        ruta, _ = QFileDialog.getOpenFileName(self, "Abrir proyecto", str(self.ruta.parent), "Robotim (*.json)")
        if not ruta:
            return
        try:
            self.proyecto = Proyecto.cargar(ruta)
        except (ValueError, OSError) as e:
            self.mensaje(f"⚠ {e}")
            return
        self.ruta = Path(ruta)
        self._proyecto_cambiado()

    def _guardar_como(self):
        ruta, _ = QFileDialog.getSaveFileName(self, "Guardar proyecto", str(self.ruta), "Robotim (*.json)")
        if ruta:
            self.ruta = Path(ruta)
            self.guardar_proyecto()
            self.mensaje(f"Guardado en {ruta}")

    def _proyecto_cambiado(self):
        self.panel_sec.recargar()
        self._aplicar_rangos()
        self._mostrar_calibracion()
        self.refrescar()

    # ================= Interfaz =================

    def _crear_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        lay = QVBoxLayout(central)
        lay.addLayout(self._crear_barra())
        izq = self._crear_izquierda()
        der = QSplitter(Qt.Orientation.Vertical)
        der.addWidget(self._crear_arriba())
        self.panel_sec = PanelSecuencias(self)
        self.abajo = QTabWidget()
        self.abajo.addTab(self.panel_sec, "Puntos y secuencias")
        self.abajo.addTab(self._crear_calibracion(), "Calibración y límites")
        self.abajo.addTab(self._crear_registro(), "Registro del puerto")
        der.addWidget(self.abajo)
        der.setSizes([520, 330])
        sp = QSplitter(Qt.Orientation.Horizontal)
        sp.addWidget(izq)
        sp.addWidget(der)
        sp.setSizes([430, 950])
        lay.addWidget(sp, 1)

    def _crear_barra(self):
        fila = QHBoxLayout()
        self.r_directa = QRadioButton("Cinemática DIRECTA  (muevo los ángulos → veo x, y, z)")
        self.r_inversa = QRadioButton("Cinemática INVERSA  (doy x, y, z → veo los ángulos)")
        self.r_directa.setChecked(True)
        self.r_directa.toggled.connect(lambda *_: self._cambiar_modo())
        fila.addWidget(self.r_directa)
        fila.addWidget(self.r_inversa)
        fila.addStretch()
        self.combo_puerto = QComboBox()
        self.combo_puerto.setEditable(True)
        self.combo_puerto.setMinimumWidth(150)
        b_act = QPushButton("↻")
        b_act.setToolTip("Buscar puertos")
        b_act.setMaximumWidth(30)
        b_act.clicked.connect(self._refrescar_puertos)
        self.b_conectar = QPushButton("Conectar")
        self.b_conectar.clicked.connect(self._alternar_conexion)
        self.chk_enviar = QCheckBox("Enviar al robot")
        self.chk_enviar.setChecked(True)
        self.lbl_conexion = QLabel("")
        b_paro = QPushButton("PARO")
        b_paro.setStyleSheet("background:#c1121f; color:white; font-weight:bold; padding:4px 14px;")
        b_paro.clicked.connect(self.paro)
        for w in (QLabel("Puerto:"), self.combo_puerto, b_act, self.b_conectar,
                  self.chk_enviar, self.lbl_conexion, b_paro):
            fila.addWidget(w)
        return fila

    def _crear_izquierda(self):
        w = QWidget()
        lay = QVBoxLayout(w)

        # --- ángulos ---
        self.g_ang = QGroupBox("Ángulos θ")
        grid = QGridLayout(self.g_ang)
        self.sliders, self.spins_q, self.lbl_servo = [], [], []
        for i in range(6):
            sl = QSlider(Qt.Orientation.Horizontal)
            sp = QDoubleSpinBox()
            sp.setDecimals(1)
            sp.setSuffix("°")
            lbl = QLabel("servo 90°")
            lbl.setMinimumWidth(75)
            sl.valueChanged.connect(lambda v, i=i: self._desde_slider(i, v))
            sp.valueChanged.connect(lambda v, i=i: self._desde_spin(i, v))
            grid.addWidget(QLabel(f"θ{i + 1}"), i, 0)
            grid.addWidget(sl, i, 1)
            grid.addWidget(sp, i, 2)
            grid.addWidget(lbl, i, 3)
            self.sliders.append(sl)
            self.spins_q.append(sp)
            self.lbl_servo.append(lbl)
        grid.setColumnStretch(1, 1)
        b_home = QPushButton("Posición inicial (todo en 0°)")
        b_home.clicked.connect(lambda: self._manual_mover([0.0] * 6, 600))
        grid.addWidget(b_home, 6, 0, 1, 4)
        lay.addWidget(self.g_ang)

        # --- pose ---
        self.g_pose = QGroupBox("Posición y orientación del extremo")
        gp = QGridLayout(self.g_pose)
        self.spins_pose = []
        for k, nombre in enumerate(NOMBRES_POSE):
            sp = QDoubleSpinBox()
            sp.setDecimals(2)
            sp.setRange(-100, 100) if k < 3 else sp.setRange(-180, 180)
            sp.setSuffix(" cm" if k < 3 else "°")
            gp.addWidget(QLabel(nombre), k // 3, (k % 3) * 2)
            gp.addWidget(sp, k // 3, (k % 3) * 2 + 1)
            self.spins_pose.append(sp)
        self.b_resolver = QPushButton("Resolver cinemática inversa")
        self.b_resolver.setStyleSheet("font-weight:bold; padding:6px;")
        self.b_resolver.clicked.connect(self._resolver)
        gp.addWidget(self.b_resolver, 2, 0, 1, 6)
        lay.addWidget(self.g_pose)

        # --- soluciones ---
        self.g_sol = QGroupBox("Soluciones de la inversa (elige una)")
        ls = QVBoxLayout(self.g_sol)
        self.t_sol = QTableWidget(0, 7)
        self.t_sol.setHorizontalHeaderLabels([f"θ{i}" for i in range(1, 7)] + ["límites"])
        self.t_sol.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.t_sol.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.t_sol.cellClicked.connect(lambda f, c: self._elegir_fila(f))
        self.t_sol.setMaximumHeight(210)
        self.lbl_sol = QLabel("")
        self.lbl_sol.setWordWrap(True)
        ls.addWidget(self.t_sol)
        ls.addWidget(self.lbl_sol)
        lay.addWidget(self.g_sol)

        b_enviar = QPushButton("Enviar esta posición al robot ahora")
        b_enviar.clicked.connect(lambda: self._enviar(self.q, 400, forzar_mensaje=True))
        b_punto = QPushButton("Guardar como punto…")
        b_punto.clicked.connect(lambda: (self.abajo.setCurrentIndex(0), self.panel_sec._guardar_punto()))
        lay.addWidget(b_enviar)
        lay.addWidget(b_punto)
        lay.addStretch()
        return w

    def _crear_arriba(self):
        self.tabs = QTabWidget()
        self.tabs.addTab(self.vista, "Vista del brazo")
        self.t_dh = QTableWidget(6, 6)
        self.t_dh.setHorizontalHeaderLabels(["i", "θ_i (fórmula)", "θ_i actual", "d_i (cm)", "α_i", "a_i (cm)"])
        self.t_dh.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.t_dh.verticalHeader().setVisible(False)
        self.tabs.addTab(self.t_dh, "Tabla DH")
        self.txt_expl = texto_solo_lectura()
        self.tabs.addTab(self.txt_expl, "Cómo se resuelve")
        simb = QWidget()
        ls = QVBoxLayout(simb)
        b = QPushButton("Generar matrices simbólicas A1…A6 (con q como letras)")
        self.txt_simb = texto_solo_lectura()
        b.clicked.connect(lambda: (self.txt_simb.setPlainText("Generando…"),
                                   self.txt_simb.setPlainText(cin.texto_simbolico())))
        ls.addWidget(b)
        ls.addWidget(self.txt_simb)
        self.tabs.addTab(simb, "Matrices simbólicas")
        return self.tabs

    def _crear_calibracion(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.addWidget(QLabel(
            "servo = offset ± θ, y luego se recorta al rango físico del servo.   "
            "θ2 usa dos servos: aquí va el izquierdo; el ESP32 mueve el derecho en espejo."))
        self.t_cal = QTableWidget(6, 6)
        self.t_cal.setHorizontalHeaderLabels(["θ mín (°)", "θ máx (°)", "offset servo (°)", "invertir giro",
                                              "servo mín (°)", "servo máx (°)"])
        self.t_cal.setVerticalHeaderLabels([f"θ{i}" for i in range(1, 7)])
        self.spin_baud = QSpinBox()
        self.spin_baud.setRange(1200, 2000000)
        self.spin_baud.setValue(115200)
        fila = QHBoxLayout()
        fila.addWidget(QLabel("Baudios:"))
        fila.addWidget(self.spin_baud)
        b1 = QPushButton("Aplicar")
        b1.clicked.connect(self._aplicar_calibracion)
        b2 = QPushButton("Restablecer valores de fábrica del brazo")
        b2.clicked.connect(self._restablecer_calibracion)
        fila.addWidget(b1)
        fila.addWidget(b2)
        fila.addStretch()
        lay.addWidget(self.t_cal)
        lay.addLayout(fila)
        return w

    def _crear_registro(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        self.txt_log = texto_solo_lectura()
        self.txt_log.document().setMaximumBlockCount(500)
        self.cmd = QLineEdit()
        self.cmd.setPlaceholderText("Comando manual (por ejemplo  P  o  M 90 90 90 90 90 90 1000)")
        self.cmd.returnPressed.connect(self._enviar_manual)
        fila = QHBoxLayout()
        fila.addWidget(self.cmd, 1)
        b = QPushButton("Enviar")
        b.clicked.connect(self._enviar_manual)
        fila.addWidget(b)
        lay.addWidget(self.txt_log)
        lay.addLayout(fila)
        return w

    # ================= Modo =================

    def _cambiar_modo(self):
        self.modo = "directa" if self.r_directa.isChecked() else "inversa"
        self.sol_activa = None
        self.objetivo_T = None
        self.soluciones = []
        self.t_sol.setRowCount(0)
        self.lbl_sol.setText("")
        self._aplicar_modo()
        if self.modo == "inversa":
            self._poner_pose(cin.pose_de(cin.cinematica_directa(self.q)))
        self.refrescar()

    def _aplicar_modo(self):
        directa = self.modo == "directa"
        for sl, sp in zip(self.sliders, self.spins_q):
            sl.setEnabled(directa)
            sp.setReadOnly(not directa)
            sp.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.UpDownArrows if directa
                                else QAbstractSpinBox.ButtonSymbols.NoButtons)
        for sp in self.spins_pose:
            sp.setReadOnly(directa)
            sp.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons if directa
                                else QAbstractSpinBox.ButtonSymbols.UpDownArrows)
        self.b_resolver.setEnabled(not directa)
        self.g_sol.setEnabled(not directa)
        self.g_ang.setTitle("Ángulos θ" + ("" if directa else "  — resultado"))
        self.g_pose.setTitle("Posición y orientación del extremo" + ("  — resultado" if directa else "  — la que quiero"))

    # ================= Valores en pantalla =================

    def _aplicar_rangos(self):
        for sl, sp, (lo, hi) in zip(self.sliders, self.spins_q, self.proyecto.calibracion.limites):
            sl.blockSignals(True)
            sp.blockSignals(True)
            sl.setRange(math.floor(lo), math.ceil(hi))
            sp.setRange(lo, hi)
            sl.blockSignals(False)
            sp.blockSignals(False)
        self.q = [min(max(v, lo), hi) for v, (lo, hi) in zip(self.q, self.proyecto.calibracion.limites)]

    def _poner_widgets_q(self):
        servos = a_servo(self.q, self.proyecto.calibracion)
        for sl, sp, lbl, v, s in zip(self.sliders, self.spins_q, self.lbl_servo, self.q, servos):
            sl.blockSignals(True)
            sp.blockSignals(True)
            sl.setValue(round(v))
            sp.setValue(v)
            sl.blockSignals(False)
            sp.blockSignals(False)
            lbl.setText(f"servo {s:.0f}°")

    def _poner_pose(self, pose):
        for sp, v in zip(self.spins_pose, pose):
            sp.blockSignals(True)
            sp.setValue(v)
            sp.blockSignals(False)

    def refrescar(self, completo=True):
        self._poner_widgets_q()
        T = cin.cinematica_directa(self.q)
        if self.modo == "directa":
            self._poner_pose(cin.pose_de(T))
            objetivo = None
        else:
            objetivo = tuple(sp.value() for sp in self.spins_pose[:3])
        self.vista.actualizar(self.q, objetivo)
        if not completo:
            return
        for r, (i, simb, th, d, al, a) in enumerate(cin.filas_dh(self.q)):
            for c, t in enumerate([str(i), simb, f"{th:.2f}°", f"{d:g}", f"{al:g}°", f"{a:g}"]):
                self.t_dh.setItem(r, c, QTableWidgetItem(t))
        self.t_dh.resizeColumnsToContents()
        if self.modo == "directa":
            self.txt_expl.setPlainText(cin.texto_directa(self.q))
        elif self.objetivo_T is not None:
            self.txt_expl.setPlainText(cin.texto_inversa(self.objetivo_T, self.sol_activa))
        else:
            self.txt_expl.setPlainText("Escribe la posición y orientación deseadas y pulsa "
                                       "«Resolver cinemática inversa».\nAquí aparecerá el desarrollo paso a paso.")

    # ================= Entrada manual (modo directa) =================

    def _manual(self):
        self.detener_animacion()
        self.interrumpido.emit()

    def _manual_mover(self, q, ms):
        self._manual()
        self.mover_a(q, ms)

    def _desde_slider(self, i, v):
        self._manual()
        self.q[i] = float(v)
        self.refrescar()
        self.timer_envio.start()

    def _desde_spin(self, i, v):
        self._manual()
        self.q[i] = float(v)
        self.refrescar()
        self.timer_envio.start()

    # ================= Movimiento =================

    def mover_a(self, q, ms, al_terminar=None):
        """Mueve el robot (y el dibujo) de forma suave. Devuelve False si no se puede."""
        q = [float(v) for v in q]
        if not self.proyecto.calibracion.dentro_de_limites(q):
            self.mensaje("⚠ Ese movimiento sale de los límites de alguna articulación")
            return False
        self.detener_animacion()
        self.timer_envio.stop()
        if ms <= 0:
            self.q = q
            self.refrescar()
            self._enviar(q, 0)
            if al_terminar:
                al_terminar()
            return True
        self._anim = {"q0": list(self.q), "q1": q, "t0": time.monotonic(), "ms": ms, "fin": al_terminar}
        self._enviar(q, ms)
        self.timer_anim.start()
        return True

    def detener_animacion(self):
        self.timer_anim.stop()
        self._anim = None

    def _tick(self):
        a = self._anim
        if a is None:
            self.timer_anim.stop()
            return
        f = min(1.0, (time.monotonic() - a["t0"]) * 1000.0 / a["ms"])
        s = f * f * (3 - 2 * f)
        self.q = [x0 + (x1 - x0) * s for x0, x1 in zip(a["q0"], a["q1"])]
        if f >= 1.0:
            self.q = list(a["q1"])
            self.detener_animacion()
            self.refrescar()
            if a["fin"]:
                a["fin"]()
        else:
            self.refrescar(completo=False)

    def paro(self):
        self.detener_animacion()
        self.timer_envio.stop()
        self.interrumpido.emit()
        if self.conexion.conectado:
            try:
                self.conexion.parar()
                self._log("→ S   (paro)")
            except ErrorPuerto as e:
                self._log(f"⚠ {e}")
        self.mensaje("PARO")

    # ================= Cinemática inversa =================

    def _resolver(self):
        self._manual()
        vals = [sp.value() for sp in self.spins_pose]
        self.objetivo_T = cin.matriz_de_pose(*vals)
        self.soluciones = cin.cinematica_inversa_matriz(self.objetivo_T, self.proyecto.calibracion.limites)
        self.t_sol.setRowCount(len(self.soluciones))
        gris = QBrush(QColor(140, 140, 140))
        for r, (q, ep, eo, dentro) in enumerate(self.soluciones):
            for c, t in enumerate([f"{v:.1f}°" for v in q] + ["ok" if dentro else "fuera"]):
                item = QTableWidgetItem(t)
                if not dentro:
                    item.setForeground(gris)
                self.t_sol.setItem(r, c, item)
        self.t_sol.resizeColumnsToContents()
        self.sol_activa = None
        if not self.soluciones:
            self.lbl_sol.setText("Sin solución: ese punto está fuera del alcance del brazo.")
        else:
            elegida = cin.elegir_solucion(self.soluciones, self.q)
            if elegida is None:
                self.lbl_sol.setText(f"Hay {len(self.soluciones)} soluciones, pero ninguna cabe "
                                     "en los límites de las articulaciones.")
            else:
                fila = next(i for i, s in enumerate(self.soluciones) if s[0] == elegida[0])
                self.t_sol.selectRow(fila)
                validas = sum(1 for s in self.soluciones if s[3])
                self.lbl_sol.setText(f"{len(self.soluciones)} soluciones, {validas} dentro de límites. "
                                     "Se eligió la que menos mueve el robot; haz clic en otra para cambiar.")
                self.sol_activa = elegida[0]
                self.mover_a(elegida[0], 600)
        self.refrescar()

    def _elegir_fila(self, fila):
        if self.modo != "inversa" or not 0 <= fila < len(self.soluciones):
            return
        sol = self.soluciones[fila]
        if not sol[3]:
            self.mensaje("⚠ Esa solución sale de los límites; no se puede usar")
            return
        self._manual()
        self.sol_activa = sol[0]
        self.mover_a(sol[0], 600)
        self.refrescar()

    # ================= Robot (puerto serie) =================

    def _log(self, texto):
        self.txt_log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {texto}")

    def _enviar(self, q, ms, forzar_mensaje=False):
        if not (self.conexion.conectado and self.chk_enviar.isChecked()):
            if forzar_mensaje:
                self.mensaje("No hay conexión con el robot (o «Enviar al robot» está desmarcado)")
            return
        try:
            linea = self.conexion.mover(q, self.proyecto.calibracion, ms)
            self._log(f"→ {linea}")
        except ErrorPuerto as e:
            self._log(f"⚠ {e}")
            self.mensaje(f"⚠ {e}")
            self.conexion.cerrar()
            self._estado_conexion()

    def _enviar_manual(self):
        texto = self.cmd.text().strip()
        if not texto:
            return
        try:
            self.conexion.enviar(texto)
            self._log(f"→ {texto}")
            self.cmd.clear()
        except ErrorPuerto as e:
            self.mensaje(f"⚠ {e}")

    def _refrescar_puertos(self):
        actual = self.combo_puerto.currentText() or self.proyecto.calibracion.puerto
        self.combo_puerto.clear()
        self.combo_puerto.addItems(listar_puertos())
        self.combo_puerto.setCurrentText(actual)

    def _alternar_conexion(self):
        if self.conexion.conectado:
            self.conexion.cerrar()
            self._log("Desconectado")
        else:
            puerto = self.combo_puerto.currentText().strip()
            try:
                self.conexion.abrir(puerto, self.proyecto.calibracion.baudios)
            except ErrorPuerto as e:
                self.mensaje(f"⚠ {e}")
                self._log(f"⚠ {e}")
                return
            self.proyecto.calibracion.puerto = puerto
            self.guardar_proyecto()
            self._log(f"Conectado a {puerto} ({self.proyecto.calibracion.baudios} baudios)")
            QTimer.singleShot(1500, self._ping)      # el ESP32 se reinicia al abrir el puerto
        self._estado_conexion()

    def _ping(self):
        if self.conexion.conectado:
            try:
                self.conexion.ping()
                self._log("→ P")
            except ErrorPuerto as e:
                self._log(f"⚠ {e}")

    def _estado_conexion(self):
        c = self.conexion.conectado
        self.b_conectar.setText("Desconectar" if c else "Conectar")
        self.lbl_conexion.setText("<span style='color:#2a9d4f'>● conectado</span>" if c
                                  else "<span style='color:#888'>● sin conexión (simulación)</span>")

    # ================= Calibración =================

    def _mostrar_calibracion(self):
        cal = self.proyecto.calibracion
        for i in range(6):
            lo, hi = cal.limites[i]
            for c, t in enumerate([f"{lo:g}", f"{hi:g}", f"{cal.offset[i]:g}"]):
                self.t_cal.setItem(i, c, QTableWidgetItem(t))
            chk = QTableWidgetItem()
            chk.setFlags(chk.flags() | Qt.ItemFlag.ItemIsUserCheckable)
            chk.setCheckState(Qt.CheckState.Checked if cal.invertido[i] else Qt.CheckState.Unchecked)
            self.t_cal.setItem(i, 3, chk)
            for c, t in ((4, cal.servo_lim[i][0]), (5, cal.servo_lim[i][1])):
                self.t_cal.setItem(i, c, QTableWidgetItem(f"{t:g}"))
        self.spin_baud.setValue(cal.baudios)

    def _aplicar_calibracion(self):
        try:
            lims, offs, inv, slim = [], [], [], []
            for i in range(6):
                lims.append((float(self.t_cal.item(i, 0).text()), float(self.t_cal.item(i, 1).text())))
                offs.append(float(self.t_cal.item(i, 2).text()))
                inv.append(self.t_cal.item(i, 3).checkState() == Qt.CheckState.Checked)
                slim.append((float(self.t_cal.item(i, 4).text()), float(self.t_cal.item(i, 5).text())))
            cal = Calibracion(offset=offs, invertido=inv, limites=lims, servo_lim=slim,
                              puerto=self.proyecto.calibracion.puerto, baudios=self.spin_baud.value())
            cal.validar()
        except ValueError as e:
            self.mensaje(f"⚠ Calibración no válida: {e}")
            return
        self.proyecto.calibracion = cal
        self._aplicar_rangos()
        self.guardar_proyecto()
        self.refrescar()
        self.mensaje("Calibración aplicada")

    def _restablecer_calibracion(self):
        self.proyecto.calibracion = Calibracion(puerto=self.proyecto.calibracion.puerto,
                                                baudios=self.proyecto.calibracion.baudios)
        self._aplicar_rangos()
        self._mostrar_calibracion()
        self.guardar_proyecto()
        self.refrescar()

    # ================= Cierre =================

    def closeEvent(self, evento):
        self.detener_animacion()
        self.timer_envio.stop()
        self.conexion.cerrar()
        self.guardar_proyecto()
        super().closeEvent(evento)
