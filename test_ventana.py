import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import time

import pytest

pytest.importorskip("PySide6")
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

import cinematica as cin
from datos import Proyecto
from puerto import Conexion
from ventana import Ventana


@pytest.fixture(scope="session")
def app():
    return QApplication.instance() or QApplication([])


class SerialFalso:
    def __init__(self, *a):
        self.escrito, self.cola = [], []

    def write(self, datos):
        self.escrito.append(datos.decode().strip())
        if datos.startswith(b"M"):
            self.cola.append(b"OK\n")
        if datos.startswith(b"P"):
            self.cola.append(b"PONG robotim\n")

    def readline(self):
        if self.cola:
            return self.cola.pop(0)
        time.sleep(0.01)
        return b""

    def close(self):
        pass


def esperar(app, condicion, seg=5.0):
    t = time.time()
    while not condicion() and time.time() - t < seg:
        app.processEvents()
        time.sleep(0.005)
    return condicion()


@pytest.fixture
def v(app, tmp_path):
    falso = SerialFalso()
    ventana = Ventana(ruta_proyecto=tmp_path / "p.json",
                      conexion=Conexion(fabrica=lambda p, b: falso))
    ventana.falso = falso
    ventana.show()
    yield ventana
    ventana.close()


def pose_pantalla(v):
    return [sp.value() for sp in v.spins_pose]


def test_modo_directa_muestra_xyz(v, app):
    esperado = cin.pose_de(cin.cinematica_directa([0.0] * 6))
    assert pose_pantalla(v) == pytest.approx(esperado, abs=0.01)
    v.spins_q[1].setValue(30.0)                       # como si el usuario moviera θ2
    esperado = cin.pose_de(cin.cinematica_directa([0, 30, 0, 0, 0, 0]))
    assert pose_pantalla(v) == pytest.approx(esperado, abs=0.01)
    assert v.sliders[1].value() == 30
    assert "30.00°" in v.t_dh.item(1, 2).text()
    assert "T0→6" in v.txt_expl.toPlainText()
    assert v.lbl_servo[1].text() == "servo 60°"       # θ2 invertido: 90 − 30


def test_en_directa_las_poses_son_solo_lectura_y_en_inversa_los_angulos(v, app):
    assert all(sp.isReadOnly() for sp in v.spins_pose) and not v.sliders[0].isHidden()
    v.r_inversa.setChecked(True)
    assert not any(sp.isReadOnly() for sp in v.spins_pose)
    assert all(sp.isReadOnly() for sp in v.spins_q) and not v.sliders[0].isEnabled()
    assert v.b_resolver.isEnabled()
    v.r_directa.setChecked(True)
    assert v.sliders[0].isEnabled() and v.spins_pose[0].isReadOnly() and not v.b_resolver.isEnabled()


def test_modo_inversa_calcula_los_angulos(v, app):
    q_real = [30, 40, -20, 10, 20, 10]
    v.r_inversa.setChecked(True)
    for sp, val in zip(v.spins_pose, cin.pose_de(cin.cinematica_directa(q_real))):
        sp.setValue(val)
    v._resolver()
    assert esperar(app, lambda: v._anim is None)
    # los campos de posición tienen 2 decimales, así que los ángulos coinciden hasta ~0.05°
    assert v.q == pytest.approx(q_real, abs=0.1)
    assert [sp.value() for sp in v.spins_q] == pytest.approx(q_real, abs=0.1)
    assert "R36" in v.txt_expl.toPlainText()
    assert v.t_sol.rowCount() == 8 and "dentro de límites" in v.lbl_sol.text()


def test_inversa_fuera_de_alcance_y_fuera_de_limites(v, app):
    v.r_inversa.setChecked(True)
    v.spins_pose[0].setValue(90)
    v._resolver()
    assert "fuera del alcance" in v.lbl_sol.text() and v._anim is None
    # alcanzable pero fuera de ±90°: q2 = 150°
    v.proyecto.calibracion.limites[1] = (-180.0, 180.0)
    v._aplicar_rangos()
    T = cin.cinematica_directa([0, 150, 40, 0, 0, 0])      # q3 ≠ 0: no está justo en el borde del alcance
    for sp, val in zip(v.spins_pose, cin.pose_de(T)):
        sp.setValue(val)
    v.proyecto.calibracion.limites[1] = (-90.0, 90.0)
    v._aplicar_rangos()
    v._resolver()
    assert "ninguna cabe" in v.lbl_sol.text() and v.sol_activa is None


def test_puntos_y_persistencia(v, app, tmp_path):
    v.spins_q[0].setValue(20.0)
    v.panel_sec.guardar_punto("A")
    v._manual_mover([0, 45, -20, 0, 30, 0], 0)
    v.panel_sec.guardar_punto("B")
    assert list(v.proyecto.puntos) == ["A", "B"] and v.panel_sec.t_puntos.rowCount() == 2
    v.panel_sec.t_puntos.selectRow(0)
    v.panel_sec._ir_a_punto()
    assert esperar(app, lambda: v._anim is None)
    assert v.q[0] == pytest.approx(20.0, abs=1e-6)
    v.close()
    reabierta = Ventana(ruta_proyecto=tmp_path / "p.json")
    assert list(reabierta.proyecto.puntos) == ["A", "B"]
    reabierta.close()


def test_secuencia_se_reproduce_y_manda_los_comandos(v, app):
    v.combo_puerto.setCurrentText("/dev/ttyFALSO")
    v._alternar_conexion()
    assert v.conexion.conectado and "conectado" in v.lbl_conexion.text()
    ps = v.panel_sec
    ps.nueva_secuencia("demo")
    for q, nombre in [([0, 0, 0, 0, 0, 0], "inicio"), ([30, 20, -20, 0, 10, 0], "arriba"),
                      ([-30, 20, -20, 0, 10, 0], "lado")]:
        v._manual_mover(q, 0)
        ps.guardar_punto(nombre)
        ps._agregar(v.q, nombre)
    v.falso.escrito.clear()
    for paso in v.proyecto.secuencias["demo"]:
        paso.ms, paso.pausa = 120, 30
    v._manual_mover([0] * 6, 0)
    v.falso.escrito.clear()
    ps.reproducir()
    assert esperar(app, lambda: not ps.reproduciendo, 8)
    movs = [l for l in v.falso.escrito if l.startswith("M")]
    assert len(movs) == 3
    assert movs[1] == "M 120.0 70.0 110.0 90.0 100.0 0.0 120"      # θ2 y θ3 invertidos, gripper = θ6
    assert movs[2].startswith("M 60.0 70.0")
    assert v.q == pytest.approx([-30, 20, -20, 0, 10, 0], abs=1e-6)
    assert "terminada" in ps.estado.text()
    # el robot "contestó" y quedó en el registro
    assert esperar(app, lambda: "← OK" in v.txt_log.toPlainText())


def test_paro_detiene_la_secuencia_y_avisa_al_robot(v, app):
    v.combo_puerto.setCurrentText("/dev/ttyFALSO")
    v._alternar_conexion()
    ps = v.panel_sec
    ps.nueva_secuencia("larga")
    v._manual_mover([40, 0, 0, 0, 0, 0], 0)
    ps._agregar(v.q)
    v.proyecto.secuencias["larga"][0].ms = 3000
    v._manual_mover([0] * 6, 0)
    ps.reproducir()
    assert ps.reproduciendo
    v.paro()
    assert not ps.reproduciendo and v._anim is None
    assert "S" in v.falso.escrito
    quieto = list(v.q)
    app.processEvents(); time.sleep(0.1); app.processEvents()
    assert v.q == quieto                              # ya no se mueve


def test_paso_fuera_de_limites_detiene_la_secuencia(v, app):
    ps = v.panel_sec
    ps.nueva_secuencia("mala")
    v.proyecto.secuencias["mala"].append(__import__("datos").Paso([0, 0, 0, 0, 0, 120], 100, 0))
    ps.reproducir()
    assert not ps.reproduciendo and "límites" in ps.estado.text()


def test_calibracion_cambia_el_servo_y_los_limites(v, app):
    v.t_cal.item(0, 3).setCheckState(Qt.CheckState.Checked)        # invertir θ1
    v.t_cal.item(1, 1).setText("45")                                 # θ2 máx 45°
    v._aplicar_calibracion()
    assert v.sliders[1].maximum() == 45
    v.spins_q[0].setValue(30.0)
    assert v.lbl_servo[0].text() == "servo 60°"                      # 90 − 30
    v.t_cal.item(2, 0).setText("100")                                # mín > máx
    v._aplicar_calibracion()
    assert "no válida" in v.statusBar().currentMessage()
    assert v.proyecto.calibracion.limites[2] == (-25.0, 90.0)        # no se aplicó nada
    v._restablecer_calibracion()
    assert v.sliders[1].maximum() == 90 and not v.proyecto.calibracion.invertido[0]


def test_sin_conexion_simula_y_no_falla(v, app):
    assert not v.conexion.conectado and "simulación" in v.lbl_conexion.text()
    v._enviar(v.q, 100, forzar_mensaje=True)
    assert "No hay conexión" in v.statusBar().currentMessage()
    v.combo_puerto.setCurrentText("")
    v._alternar_conexion()
    assert "Elige un puerto" in v.statusBar().currentMessage()


def test_proyecto_danado_no_se_pierde(app, tmp_path):
    ruta = tmp_path / "p.json"
    ruta.write_text("{ esto no es json")
    w = Ventana(ruta_proyecto=ruta)
    assert w.proyecto.puntos == {} and (tmp_path / "p.json.danado").exists()
    assert (tmp_path / "p.json.danado").read_text() == "{ esto no es json"
    w.close()


def test_simbolico_y_texto_de_inversa(v, app):
    v.tabs.setCurrentIndex(3)
    cin.texto_simbolico()          # no debe lanzar errores (con o sin sympy)
