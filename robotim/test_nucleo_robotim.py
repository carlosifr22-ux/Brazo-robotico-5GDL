import json
import math
import random
import time

import pytest

import cinematica as c
from datos import Calibracion, Proyecto
from puerto import Conexion, ErrorPuerto, a_servo, comando_mover

PI = math.pi


def ang(x):
    return math.atan2(math.sin(x), math.cos(x))


def cerca(T1, T2, tol=1e-9):
    return all(abs(T1[i][j] - T2[i][j]) < tol for i in range(4) for j in range(4))


def mm4(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def dh_del_robot(q):
    """Réplica independiente del código original del robot: filas [θ, α, a, d]."""
    q1, q2, q3, q4, q5, q6 = (math.radians(v) for v in q)
    a1, a2, a3, a4, a5 = 5.38, 0.0, 11.217, 12.876, 4.405
    filas = [[q1, PI / 2, a2, a1], [q2, 0, a3, 0], [q3 + PI / 2, PI / 2, 0, 0],
             [q4, -PI / 2, 0, a4], [q5, PI / 2, 0, 0], [q6, 0, 0, a5]]
    H = c._identidad()
    for t, al, a, d in filas:
        H = mm4(H, [[math.cos(t), -math.sin(t) * math.cos(al), math.sin(t) * math.sin(al), a * math.cos(t)],
                    [math.sin(t), math.cos(al) * math.cos(t), -math.cos(t) * math.sin(al), a * math.sin(t)],
                    [0, math.sin(al), math.cos(al), d], [0, 0, 0, 1]])
    return H


# ===================== cinemática =====================

def test_directa_coincide_con_la_formula_del_robot():
    random.seed(0)
    for _ in range(50):
        q = [random.uniform(-90, 90) for _ in range(6)]
        assert cerca(c.cinematica_directa(q), dh_del_robot(q))


def test_posicion_inicial():
    T = c.cinematica_directa([0] * 6)
    assert [T[i][3] for i in range(3)] == pytest.approx([c.A3 + c.A4 + c.A5, 0, c.A1])
    assert all(abs(T[i][j] - c.R_INICIAL[i][j]) < 1e-9 for i in range(3) for j in range(3))


def test_posiciones_para_dibujar():
    pts = c.posiciones([10, 20, 30, 40, 50, 60])
    assert len(pts) == 7 and pts[0] == (0, 0, 0)
    T = c.cinematica_directa([10, 20, 30, 40, 50, 60])
    assert pts[-1] == pytest.approx((T[0][3], T[1][3], T[2][3]))
    assert pts[4] == pytest.approx(pts[5])          # muñeca esférica: marcos 4 y 5 coinciden


def test_pose_y_matriz_son_inversas():
    random.seed(1)
    for _ in range(100):
        T = c.cinematica_directa([random.uniform(-90, 90) for _ in range(6)])
        assert cerca(c.matriz_de_pose(*c.pose_de(T)), T)


@pytest.mark.parametrize("roll", [90, -90])
def test_roll_90_singular(roll):
    T = c.matriz_de_pose(10, 5, 8, roll, 30, 20)
    assert cerca(c.matriz_de_pose(*c.pose_de(T)), T)


def test_inversa_recupera_los_angulos():
    random.seed(2)
    for _ in range(100):
        q = [random.uniform(-170, 170) for _ in range(6)]
        T = c.cinematica_directa(q)
        sols = c.cinematica_inversa_matriz(T, limites=[(-180, 180)] * 6)
        assert len(sols) == 8
        assert all(cerca(c.cinematica_directa(s[0]), T, 1e-5) for s in sols)
        assert any(max(abs(ang(math.radians(a - b))) for a, b in zip(s[0], q)) < 1e-4 for s in sols)


@pytest.mark.parametrize("q", [[30, 40, 50, 60, 0, 20], [30, 40, 50, 60, 180, 20],
                               [20, 90, 0, 10, 30, 40], [150, 120, 30, 10, 50, 20]])
def test_casos_singulares(q):
    T = c.cinematica_directa(q)
    sols = c.cinematica_inversa_matriz(T, limites=[(-180, 180)] * 6)
    assert sols and all(cerca(c.cinematica_directa(s[0]), T, 1e-5) for s in sols)


def test_fuera_de_alcance():
    assert c.cinematica_inversa(100, 0, 0, 0, 0, 0) == []


def test_limites_de_90_marcan_y_eligen():
    q = [30, 40, -50, 30, 60, -20]
    T = c.cinematica_directa(q)
    sols = c.cinematica_inversa_matriz(T)               # límites ±90 por defecto
    assert any(s[3] for s in sols) and any(not s[3] for s in sols)
    elegida = c.elegir_solucion(sols, [0] * 6)
    assert elegida is not None and all(abs(v) <= 90 + 1e-9 for v in elegida[0])
    assert max(abs(a - b) for a, b in zip(elegida[0], q)) < 1e-4    # la única dentro de ±90


def test_elegir_la_mas_cercana():
    q = [10, 20, 30, 40, 50, 60]
    T = c.cinematica_directa(q)
    sols = c.cinematica_inversa_matriz(T, limites=[(-180, 180)] * 6)
    e = c.elegir_solucion(sols, [12, 18, 33, 38, 52, 59])
    assert max(abs(a - b) for a, b in zip(e[0], q)) < 1e-4
    assert c.elegir_solucion([], q) is None


def test_textos_explicativos():
    q = [10, 20, 30, 40, 50, 60]
    assert "A6" in c.texto_directa(q) and "T0→6" in c.texto_directa(q)
    assert "q3 + 90°" in c.texto_tabla_dh(q)
    T = c.cinematica_directa(q)
    sol = c.elegir_solucion(c.cinematica_inversa_matriz(T, [(-180, 180)] * 6), q)
    t = c.texto_inversa(T, sol[0])
    assert "R36" in t and "q5" in t
    assert "fuera del alcance" in c.texto_inversa(c.matriz_de_pose(100, 0, 0, 0, 0, 0))


def test_texto_inversa_sigue_la_rama_pedida():
    q = [150, 120, 30, 10, 50, 20]                      # brazo hacia atrás
    T = c.cinematica_directa(q)
    assert "hacia atrás" in c.texto_inversa(T, q)


# ===================== datos =====================

def test_proyecto_guarda_y_carga(tmp_path):
    p = Proyecto()
    p.guardar_punto("home", [0] * 6)
    p.guardar_punto("alto", [0, 45, -45, 0, 30, 0])
    p.nueva_secuencia("demo")
    p.agregar_paso("demo", [0] * 6, 800, 100, "inicio")
    p.agregar_paso("demo", [10, 20, 30, 40, 50, 60], 1500)
    p.calibracion.invertido[2] = True
    p.calibracion.limites[0] = (-45.0, 45.0)
    ruta = tmp_path / "sub" / "p.json"
    p.guardar(ruta)
    q = Proyecto.cargar(ruta)
    assert list(q.puntos) == ["home", "alto"] and q.puntos["alto"].q == [0, 45, -45, 0, 30, 0]
    assert [s.ms for s in q.secuencias["demo"]] == [800, 1500]
    assert q.secuencias["demo"][0].etiqueta == "inicio"
    assert q.calibracion.invertido[2] and q.calibracion.limites[0] == (-45.0, 45.0)


def test_validaciones_de_datos():
    p = Proyecto()
    with pytest.raises(ValueError, match="6 ángulos"):
        p.guardar_punto("x", [0, 0])
    with pytest.raises(ValueError, match="nombre"):
        p.guardar_punto("  ", [0] * 6)
    with pytest.raises(ValueError, match="no es número"):
        p.guardar_punto("x", ["a"] * 6)
    with pytest.raises(ValueError, match="infinito"):
        p.guardar_punto("x", [float("nan")] * 6)
    p.nueva_secuencia("s")
    with pytest.raises(ValueError, match="Ya existe"):
        p.nueva_secuencia("s")
    with pytest.raises(ValueError, match="negativos"):
        p.agregar_paso("s", [0] * 6, ms=-1)
    with pytest.raises(KeyError):
        p.agregar_paso("nada", [0] * 6)


def test_renombrar_punto():
    p = Proyecto()
    p.guardar_punto("a", [0] * 6)
    p.guardar_punto("b", [1] * 6)
    p.renombrar_punto("a", "c")
    assert set(p.puntos) == {"b", "c"} and p.puntos["c"].nombre == "c"
    with pytest.raises(ValueError, match="Ya existe"):
        p.renombrar_punto("c", "b")


def test_archivo_danado(tmp_path):
    ruta = tmp_path / "malo.json"
    ruta.write_text("{ esto no es json")
    with pytest.raises(ValueError, match="JSON válido"):
        Proyecto.cargar(ruta)
    ruta.write_text(json.dumps({"puntos": [{"nombre": "x"}]}))
    with pytest.raises(ValueError, match="Falta un dato"):
        Proyecto.cargar(ruta)
    ruta.write_text(json.dumps({"version": 99}))
    with pytest.raises(ValueError, match="más nueva"):
        Proyecto.cargar(ruta)


def test_guardar_no_deja_archivo_a_medias(tmp_path):
    ruta = tmp_path / "p.json"
    Proyecto().guardar(ruta)
    original = ruta.read_text()
    p = Proyecto()
    p.puntos["x"] = object()                             # no serializable → falla a la mitad
    with pytest.raises(Exception):
        p.guardar(ruta)
    assert ruta.read_text() == original
    assert [f.name for f in tmp_path.iterdir()] == ["p.json"]


def test_limites_invalidos():
    with pytest.raises(ValueError, match="mayor"):
        Calibracion.de_dict({"limites": [[10, -10]] * 6})


# ===================== puerto =====================

class SerialFalso:
    def __init__(self, *a):
        self.escrito, self.cola, self.cerrado = [], [], False

    def write(self, datos):
        self.escrito.append(datos.decode())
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
        self.cerrado = True


def test_a_servo_centro_y_limites():
    cal = Calibracion(offset=[90.0] * 6, invertido=[False] * 6, servo_lim=[(0.0, 180.0)] * 6)
    assert a_servo([0] * 6, cal) == [90.0] * 6
    assert a_servo([-90, 90, 45, -45, 0, 10], cal) == [0, 180, 135, 45, 90, 100]
    assert a_servo([-200, 200, 0, 0, 0, 0], cal)[:2] == [0.0, 180.0]      # se recorta a 0..180
    cal.invertido[0] = True
    cal.offset[1] = 80
    assert a_servo([30, 30, 0, 0, 0, 0], cal)[:2] == [60.0, 110.0]


def test_calibracion_de_fabrica_del_brazo_real():
    cal = Calibracion()
    assert a_servo([0] * 6, cal) == [90, 90, 90, 90, 90, 0]
    # θ2 sube → servo izquierdo baja; θ3 sube (antebrazo arriba) → servo baja hacia 0°
    assert a_servo([0, 30, 0, 0, 0, 0], cal)[1] == 60
    assert a_servo([0, 0, 90, 0, 0, 0], cal)[2] == 0
    # θ3 hacia abajo se detiene en el tope físico de 115° (θ3 = −25°)
    assert a_servo([0, 0, -25, 0, 0, 0], cal)[2] == 115
    assert a_servo([0, 0, -60, 0, 0, 0], cal)[2] == 115
    assert cal.limites[2] == (-25.0, 90.0)
    # gripper: 0..90° de servo
    assert a_servo([0, 0, 0, 0, 0, 90], cal)[5] == 90
    assert a_servo([0, 0, 0, 0, 0, 150], cal)[5] == 90
    assert cal.limites[5] == (0.0, 90.0)
    assert Calibracion.de_dict(cal.a_dict()).servo_lim == cal.servo_lim


def test_comando_mover_formato():
    assert comando_mover([90, 0, 180, 45.55, 90, 90], 1200) == "M 90.0 0.0 180.0 45.5 90.0 90.0 1200"
    with pytest.raises(ValueError):
        comando_mover([90] * 5, 100)


def test_conexion_envia_y_recibe():
    recibido, falso = [], SerialFalso()
    con = Conexion(fabrica=lambda p, b: falso, al_recibir=recibido.append)
    con.abrir("/dev/ttyUSB0")
    linea = con.mover([0, 10, 0, 0, 0, 0], Calibracion(), 500)
    con.ping()
    t = time.time()
    while len(recibido) < 2 and time.time() - t < 2:
        time.sleep(0.01)
    con.cerrar()
    assert linea == "M 90.0 80.0 90.0 90.0 90.0 0.0 500"
    assert falso.escrito == [linea + "\n", "P\n"]
    assert recibido == ["OK", "PONG robotim"] and falso.cerrado and not con.conectado


def test_sin_conexion_da_error_claro():
    con = Conexion(fabrica=lambda p, b: SerialFalso())
    with pytest.raises(ErrorPuerto, match="No hay conexión"):
        con.mover([0] * 6, Calibracion(), 100)
    with pytest.raises(ErrorPuerto, match="Elige un puerto"):
        con.abrir("")


def test_error_al_abrir_se_propaga():
    def mala(p, b):
        raise ErrorPuerto("No se pudo abrir")
    with pytest.raises(ErrorPuerto):
        Conexion(fabrica=mala).abrir("/dev/ttyX")
