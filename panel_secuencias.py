"""Robotim — panel de puntos guardados y secuencias de movimientos."""
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox,
                               QHBoxLayout, QInputDialog, QLabel, QPushButton,
                               QSpinBox, QTableWidget, QTableWidgetItem,
                               QTabWidget, QVBoxLayout, QWidget)

from cinematica import cinematica_directa


def _boton(texto, accion):
    b = QPushButton(texto)
    b.clicked.connect(lambda *_: accion())
    return b


class PanelSecuencias(QWidget):
    def __init__(self, ventana):
        super().__init__()
        self.v = ventana
        self.reproduciendo = False
        self.indice = 0
        self._cargando = False

        sub = QTabWidget()
        sub.addTab(self._crear_puntos(), "Puntos")
        sub.addTab(self._crear_secuencias(), "Secuencias")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(sub)
        ventana.interrumpido.connect(self.detener)
        self.recargar()

    # ---------------- Puntos ----------------

    def _crear_puntos(self):
        w = QWidget()
        self.t_puntos = QTableWidget(0, 10)
        self.t_puntos.setHorizontalHeaderLabels(
            ["Nombre"] + [f"θ{i}" for i in range(1, 7)] + ["x", "y", "z"])
        self.t_puntos.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.t_puntos.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.t_puntos.cellDoubleClicked.connect(lambda *_: self._ir_a_punto())
        fila = QHBoxLayout()
        for texto, accion in [("Guardar posición actual…", self._guardar_punto),
                              ("Ir al punto", self._ir_a_punto),
                              ("Actualizar con la posición actual", self._actualizar_punto),
                              ("Renombrar…", self._renombrar_punto),
                              ("Eliminar", self._eliminar_punto)]:
            fila.addWidget(_boton(texto, accion))
        lay = QVBoxLayout(w)
        lay.addWidget(self.t_puntos)
        lay.addLayout(fila)
        return w

    def _punto_elegido(self):
        filas = self.t_puntos.selectionModel().selectedRows()
        if not filas:
            self.v.mensaje("Elige primero un punto de la tabla")
            return None
        return self.t_puntos.item(filas[0].row(), 0).text()

    def _guardar_punto(self):
        n = len(self.v.proyecto.puntos) + 1
        nombre, ok = QInputDialog.getText(self, "Guardar punto", "Nombre del punto:", text=f"P{n}")
        if ok:
            self.guardar_punto(nombre)

    def guardar_punto(self, nombre):
        try:
            self.v.proyecto.guardar_punto(nombre, self.v.q)
        except ValueError as e:
            self.v.mensaje(f"⚠ {e}")
            return
        self.v.guardar_proyecto()
        self.recargar()
        self.v.mensaje(f"Punto «{nombre.strip()}» guardado")

    def _ir_a_punto(self):
        nombre = self._punto_elegido()
        if nombre:
            self.detener()
            self.v.mover_a(self.v.proyecto.puntos[nombre].q, 800)

    def _actualizar_punto(self):
        nombre = self._punto_elegido()
        if nombre:
            self.guardar_punto(nombre)

    def _renombrar_punto(self):
        viejo = self._punto_elegido()
        if not viejo:
            return
        nuevo, ok = QInputDialog.getText(self, "Renombrar", "Nuevo nombre:", text=viejo)
        if ok:
            try:
                self.v.proyecto.renombrar_punto(viejo, nuevo)
            except ValueError as e:
                self.v.mensaje(f"⚠ {e}")
                return
            self.v.guardar_proyecto()
            self.recargar()

    def _eliminar_punto(self):
        nombre = self._punto_elegido()
        if nombre:
            del self.v.proyecto.puntos[nombre]
            self.v.guardar_proyecto()
            self.recargar()

    # ---------------- Secuencias ----------------

    def _crear_secuencias(self):
        w = QWidget()
        self.combo = QComboBox()
        self.combo.currentTextChanged.connect(lambda *_: self._recargar_pasos())
        self.t_pasos = QTableWidget(0, 10)
        self.t_pasos.setHorizontalHeaderLabels(
            ["Etiqueta"] + [f"θ{i}" for i in range(1, 7)] + ["Tiempo (ms)", "Pausa (ms)", "x,y,z (cm)"])
        self.t_pasos.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.t_pasos.itemChanged.connect(self._editado)
        self.t_pasos.cellDoubleClicked.connect(lambda *_: self._probar_paso())
        self.ms_defecto = QSpinBox()
        self.ms_defecto.setRange(0, 60000)
        self.ms_defecto.setValue(1000)
        self.ms_defecto.setSuffix(" ms")
        self.chk_repetir = QCheckBox("Repetir")
        self.estado = QLabel("")

        arriba = QHBoxLayout()
        arriba.addWidget(QLabel("Secuencia:"))
        arriba.addWidget(self.combo, 1)
        arriba.addWidget(_boton("Nueva…", self._nueva))
        arriba.addWidget(_boton("Eliminar", self._eliminar))
        medio = QHBoxLayout()
        medio.addWidget(QLabel("Tiempo por defecto:"))
        medio.addWidget(self.ms_defecto)
        for texto, accion in [("Agregar posición actual", self._agregar_actual),
                              ("Agregar punto guardado…", self._agregar_punto),
                              ("Quitar paso", self._quitar),
                              ("▲", lambda: self._mover(-1)), ("▼", lambda: self._mover(1)),
                              ("Ir a este paso", self._probar_paso)]:
            medio.addWidget(_boton(texto, accion))
        abajo = QHBoxLayout()
        self.b_play = _boton("▶ Reproducir", self.reproducir)
        abajo.addWidget(self.b_play)
        abajo.addWidget(_boton("■ Detener", self.detener))
        abajo.addWidget(self.chk_repetir)
        abajo.addWidget(self.estado, 1)
        lay = QVBoxLayout(w)
        lay.addLayout(arriba)
        lay.addLayout(medio)
        lay.addWidget(self.t_pasos)
        lay.addLayout(abajo)
        return w

    def secuencia_actual(self):
        return self.combo.currentText()

    def _pasos(self):
        return self.v.proyecto.secuencias.get(self.secuencia_actual(), [])

    def _nueva(self):
        nombre, ok = QInputDialog.getText(self, "Nueva secuencia", "Nombre:",
                                          text=f"Secuencia {len(self.v.proyecto.secuencias) + 1}")
        if ok:
            self.nueva_secuencia(nombre)

    def nueva_secuencia(self, nombre):
        try:
            self.v.proyecto.nueva_secuencia(nombre)
        except ValueError as e:
            self.v.mensaje(f"⚠ {e}")
            return
        self.v.guardar_proyecto()
        self.recargar()
        self.combo.setCurrentText(nombre.strip())

    def _eliminar(self):
        nombre = self.secuencia_actual()
        if nombre:
            self.detener()
            del self.v.proyecto.secuencias[nombre]
            self.v.guardar_proyecto()
            self.recargar()

    def _agregar(self, q, etiqueta=""):
        nombre = self.secuencia_actual()
        if not nombre:
            self.v.mensaje("⚠ Crea primero una secuencia (botón «Nueva…»)")
            return
        self.v.proyecto.agregar_paso(nombre, q, self.ms_defecto.value(), 0, etiqueta)
        self.v.guardar_proyecto()
        self._recargar_pasos()
        self.t_pasos.selectRow(self.t_pasos.rowCount() - 1)

    def _agregar_actual(self):
        self._agregar(self.v.q)

    def _agregar_punto(self):
        nombres = list(self.v.proyecto.puntos)
        if not nombres:
            self.v.mensaje("⚠ Todavía no hay puntos guardados")
            return
        nombre, ok = QInputDialog.getItem(self, "Agregar punto", "Punto:", nombres, 0, False)
        if ok:
            self._agregar(self.v.proyecto.puntos[nombre].q, nombre)

    def _paso_elegido(self):
        filas = self.t_pasos.selectionModel().selectedRows()
        return filas[0].row() if filas else None

    def _quitar(self):
        i = self._paso_elegido()
        if i is not None:
            del self._pasos()[i]
            self.v.guardar_proyecto()
            self._recargar_pasos()

    def _mover(self, d):
        i = self._paso_elegido()
        pasos = self._pasos()
        if i is None or not 0 <= i + d < len(pasos):
            return
        pasos[i], pasos[i + d] = pasos[i + d], pasos[i]
        self.v.guardar_proyecto()
        self._recargar_pasos()
        self.t_pasos.selectRow(i + d)

    def _probar_paso(self):
        i = self._paso_elegido()
        if i is not None:
            self.detener()
            self.v.mover_a(self._pasos()[i].q, self._pasos()[i].ms)

    def _editado(self, item):
        if self._cargando:
            return
        pasos = self._pasos()
        f, c = item.row(), item.column()
        if f >= len(pasos):
            return
        try:
            if c == 0:
                pasos[f].etiqueta = item.text()
            elif c in (7, 8):
                valor = int(item.text())
                if valor < 0:
                    raise ValueError
                if c == 7:
                    pasos[f].ms = valor
                else:
                    pasos[f].pausa = valor
        except ValueError:
            self.v.mensaje("⚠ El tiempo debe ser un número entero de milisegundos (≥ 0)")
            self._recargar_pasos()
            return
        self.v.guardar_proyecto()

    # ---------------- Reproducción ----------------

    def reproducir(self):
        pasos = self._pasos()
        if not pasos:
            self.estado.setText("⚠ La secuencia está vacía")
            return
        self.reproduciendo = True
        self.indice = 0
        self.b_play.setEnabled(False)
        self._siguiente()

    def _siguiente(self):
        if not self.reproduciendo:
            return
        pasos = self._pasos()
        if self.indice >= len(pasos):
            if self.chk_repetir.isChecked() and pasos:
                self.indice = 0
            else:
                self._terminar("Secuencia terminada")
                return
        paso = pasos[self.indice]
        self.estado.setText(f"Paso {self.indice + 1} de {len(pasos)}")
        self.t_pasos.selectRow(self.indice)
        self.indice += 1
        if not self.v.mover_a(paso.q, paso.ms, al_terminar=lambda p=paso: self._pausar(p.pausa)):
            self._terminar("⚠ Detenida: un paso no se puede alcanzar (revisa los límites)")

    def _pausar(self, ms):
        if self.reproduciendo:
            QTimer.singleShot(max(0, ms), self._siguiente)

    def _terminar(self, texto):
        self.reproduciendo = False
        self.b_play.setEnabled(True)
        self.estado.setText(texto)

    def detener(self):
        if self.reproduciendo:
            self._terminar("Detenida")
            self.v.detener_animacion()

    # ---------------- Tablas ----------------

    def recargar(self):
        self._cargando = True
        puntos = list(self.v.proyecto.puntos.values())
        self.t_puntos.setRowCount(len(puntos))
        for r, p in enumerate(puntos):
            T = cinematica_directa(p.q)
            textos = [p.nombre] + [f"{v:.1f}°" for v in p.q] + [f"{T[i][3]:.2f}" for i in range(3)]
            for c, t in enumerate(textos):
                self.t_puntos.setItem(r, c, QTableWidgetItem(t))
        self.t_puntos.resizeColumnsToContents()
        actual = self.combo.currentText()
        self.combo.blockSignals(True)
        self.combo.clear()
        self.combo.addItems(list(self.v.proyecto.secuencias))
        if actual in self.v.proyecto.secuencias:
            self.combo.setCurrentText(actual)
        self.combo.blockSignals(False)
        self._cargando = False
        self._recargar_pasos()

    def _recargar_pasos(self):
        self._cargando = True
        pasos = self._pasos()
        self.t_pasos.setRowCount(len(pasos))
        solo_lectura = ~Qt.ItemFlag.ItemIsEditable
        for r, s in enumerate(pasos):
            T = cinematica_directa(s.q)
            textos = [s.etiqueta] + [f"{v:.1f}°" for v in s.q] + [
                str(s.ms), str(s.pausa), ", ".join(f"{T[i][3]:.1f}" for i in range(3))]
            for c, t in enumerate(textos):
                item = QTableWidgetItem(t)
                if c not in (0, 7, 8):
                    item.setFlags(item.flags() & solo_lectura)
                self.t_pasos.setItem(r, c, item)
        self.t_pasos.resizeColumnsToContents()
        self._cargando = False
