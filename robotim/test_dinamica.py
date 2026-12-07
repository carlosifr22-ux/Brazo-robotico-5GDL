import math
import random

import pytest

import cinematica as cin
import dinamica as d

RNG = random.Random(7)


def q_azar():
    return [RNG.uniform(-80, 80) for _ in range(6)]


def test_G_coincide_con_el_gradiente_numerico_de_la_energia_potencial():
    for _ in range(10):
        q, h = q_azar(), 1e-5
        G = d.vector_G(q)
        for k in range(6):
            qp, qm = list(q), list(q)
            qp[k] += math.degrees(h)
            qm[k] -= math.degrees(h)
            num = (d.energia_potencial(qp) - d.energia_potencial(qm)) / (2 * h)
            assert G[k] == pytest.approx(num, abs=1e-6)


def test_jacobiano_coincide_con_derivada_numerica_de_la_posicion():
    q, h = q_azar(), 1e-6
    for i in range(1, 7):
        J = d.jacobiano_lineal(q, i)
        for k in range(i):
            qp, qm = list(q), list(q)
            qp[k] += math.degrees(h)
            qm[k] -= math.degrees(h)
            pp = d._centro(d._marcos(qp), i, 0.5)
            pm = d._centro(d._marcos(qm), i, 0.5)
            for c in range(3):
                assert J[c][k] == pytest.approx((pp[c] - pm[c]) / (2 * h), abs=1e-6)


def test_M_simetrica_y_definida_positiva():
    for _ in range(10):
        q = q_azar()
        M = d.matriz_M(q)
        assert all(abs(M[a][b] - M[b][a]) < 1e-12 for a in range(6) for b in range(6))
        for _ in range(20):
            x = [RNG.uniform(-1, 1) for _ in range(6)]
            assert sum(x[a] * M[a][b] * x[b] for a in range(6) for b in range(6)) > 0


def test_Mpunto_menos_2C_es_antisimetrica():
    q = q_azar()
    qd = [RNG.uniform(-1, 1) for _ in range(6)]
    dM = d._dM(q)
    Mp = [[sum(dM[k][a][b] * qd[k] for k in range(6)) for b in range(6)] for a in range(6)]
    # matriz C completa (Christoffel)
    C = [[sum(0.5 * (dM[i][k][j] + dM[j][k][i] - dM[k][i][j]) * qd[i] for i in range(6))
          for j in range(6)] for k in range(6)]
    N = [[Mp[a][b] - 2 * C[a][b] for b in range(6)] for a in range(6)]
    assert all(abs(N[a][b] + N[b][a]) < 1e-6 for a in range(6) for b in range(6))


def test_se_conserva_la_energia_en_caida_libre():
    q = [20.0, 30.0, -10.0, 15.0, 25.0, 10.0]
    qd = [0.3, -0.2, 0.1, 0.4, -0.3, 0.2]                 # rad/s
    E0 = d.energia_total(q, qd)
    dt = 0.002
    for _ in range(250):                                   # 0.5 s, Runge-Kutta 4
        def f(qg, v):
            return v, d.aceleracion_directa(qg, v)
        def suma(qg, v, dq, dv, s):
            return [a + math.degrees(b) * s for a, b in zip(qg, dq)], [a + b * s for a, b in zip(v, dv)]
        k1 = f(q, qd)
        k2 = f(*suma(q, qd, *k1, dt / 2))
        k3 = f(*suma(q, qd, *k2, dt / 2))
        k4 = f(*suma(q, qd, *k3, dt))
        q = [a + math.degrees(dt / 6 * (b1 + 2 * b2 + 2 * b3 + b4)) for a, b1, b2, b3, b4 in
             zip(q, k1[0], k2[0], k3[0], k4[0])]
        qd = [a + dt / 6 * (b1 + 2 * b2 + 2 * b3 + b4) for a, b1, b2, b3, b4 in
              zip(qd, k1[1], k2[1], k3[1], k4[1])]
    assert abs(d.energia_total(q, qd) - E0) / abs(E0) < 1e-4 or abs(d.energia_total(q, qd) - E0) < 1e-5


def test_par_estatico_en_posicion_inicial_es_peso_por_brazo():
    """Brazo estirado: τ2 = g·Σ m·x_c (alrededor del eje del hombro), τ3 igual desde el codo."""
    G = d.vector_G([0.0] * 6)
    marc = d._marcos([0.0] * 6)
    xs = [d._centro(marc, i, 0.5)[0] for i in range(1, 7)]
    assert G[0] == pytest.approx(0.0, abs=1e-9)                                   # eje vertical
    assert G[1] == pytest.approx(d.G_GRAV * sum(m * x for m, x in zip(d.MASAS, xs)), abs=1e-9)
    x_codo = cin.A3 * d.CM
    assert G[2] == pytest.approx(
        d.G_GRAV * sum(m * (x - x_codo) for m, x in zip(d.MASAS[3:], xs[3:])), abs=1e-9)
    assert G[3] == pytest.approx(0.0, abs=1e-9)
    assert G[5] == pytest.approx(0.0, abs=1e-9)


def test_carga_aumenta_el_par_del_hombro():
    assert d.vector_G([0.0] * 6, carga=0.2)[1] > d.vector_G([0.0] * 6)[1]


def test_texto():
    t = d.texto_dinamica([0, 30, 0, 0, 0, 0], [10] * 6, [20] * 6)
    assert "Euler–Lagrange" in t and "θ2" in t
