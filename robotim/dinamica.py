"""Robotim — dinámica del brazo (método de Euler–Lagrange), sin interfaz gráfica.

    τ = M(q)·q̈ + C(q, q̇)·q̇ + G(q)

Unidades: la cinemática usa cm; aquí todo se pasa a SI (m, kg, N·m, rad).
Los ángulos de entrada están en grados (como en el resto del programa).

SIMPLIFICACIONES (justificación para la memoria):
  1. Cada eslabón se trata como un cuerpo rígido con su masa concentrada en un punto del
     segmento entre el origen de su marco anterior y el de su marco (FRAC_COM, 0.5 = centro).
     En los eslabones 3 y 5 los dos orígenes coinciden: el servo está justo en la articulación.
  2. Inercia propia del eslabón: tensor ISOTRÓPICO I = m·L²/12 (L = largo del eslabón, mínimo
     4 cm). Un tensor isotrópico no cambia al girar el marco, lo que evita calcular
     R·I·Rᵀ; el error es pequeño porque a estas velocidades domina el término de gravedad.
  3. Sin fricción en los servos ni elasticidad en los eslabones. Los servos hobby tienen
     reductor, así que su fricción es grande: el par real será mayor que el calculado.
  4. Los servos se tratan como fuentes de par ideales.

LAS MASAS DE ABAJO SON ESTIMACIONES: reemplázalas pesando cada parte en una báscula.
"""
import math
from typing import List, Sequence

import cinematica as cin

G_GRAV = 9.81                       # m/s²
CM = 0.01                           # cm → m
NM_A_KGFCM = 100.0 / 9.80665        # 1 N·m = 10.197 kgf·cm

# ---- PARÁMETROS (ESTIMADOS: mídelos) ----
# eslabón i = cuerpo que se mueve con la articulación i (incluye sus servos y soportes)
MASAS = [0.250,   # 1: base giratoria + 2 servos del hombro
         0.180,   # 2: brazo + servo del codo
         0.060,   # 3: soporte del codo
         0.130,   # 4: antebrazo + servo de muñeca
         0.060,   # 5: servo y soporte de muñeca
         0.100]   # 6: gripper + su servo   [kg]
FRAC_COM = [0.5] * 6                # posición del centro de masa en el segmento o_{i-1} → o_i
CARGA = 0.0                         # kg sostenidos en la punta (objeto)
L_MIN_INERCIA = 0.04                # m
# Par de parada del servo [kgf·cm] por articulación. EJEMPLO (≈ MG996R a 5 V): pon el de tu modelo.
PAR_SERVO_KGFCM = [9.4] * 6
SERVOS_POR_ARTICULACION = [1, 2, 1, 1, 1, 1]      # θ2 usa dos servos


def _marcos(q_grados):
    """Marcos T0→0 … T0→6: lista de (origen[m], eje z)."""
    T, marcos = cin._identidad(), [((0.0, 0.0, 0.0), (0.0, 0.0, 1.0))]
    for i in range(1, 7):
        T = cin._mm(T, cin.matriz_A(i, q_grados[i - 1]))
        marcos.append(((T[0][3] * CM, T[1][3] * CM, T[2][3] * CM), (T[0][2], T[1][2], T[2][2])))
    return marcos


def _cruz(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _cuerpos(carga=None):
    """[(masa, eslabón, fracción, inercia isotrópica)]; la carga es un punto en el extremo."""
    q0 = [0.0] * 6
    marc = _marcos(q0)
    cuerpos = []
    for i in range(1, 7):
        L = math.dist(marc[i - 1][0], marc[i][0])
        cuerpos.append((MASAS[i - 1], i, FRAC_COM[i - 1], MASAS[i - 1] * max(L, L_MIN_INERCIA) ** 2 / 12))
    c = CARGA if carga is None else carga
    if c > 0:
        cuerpos.append((c, 6, 1.0, 0.0))
    return cuerpos


def _centro(marc, i, frac):
    a, b = marc[i - 1][0], marc[i][0]
    return tuple(a[k] + frac * (b[k] - a[k]) for k in range(3))


def jacobiano_lineal(q_grados, i, frac=0.5):
    """Jv del centro de masa del eslabón i: 3×6 (columna j = z_{j-1} × (p_c − o_{j-1}))."""
    marc = _marcos(q_grados)
    pc = _centro(marc, i, frac)
    J = [[0.0] * 6 for _ in range(3)]
    for j in range(1, i + 1):
        o, z = marc[j - 1]
        col = _cruz(z, tuple(pc[k] - o[k] for k in range(3)))
        for k in range(3):
            J[k][j - 1] = col[k]
    return J


def matriz_M(q_grados, carga=None):
    marc = _marcos(q_grados)
    M = [[0.0] * 6 for _ in range(6)]
    for m, i, frac, Ig in _cuerpos(carga):
        pc = _centro(marc, i, frac)
        Jv = [[0.0] * 6 for _ in range(3)]
        for j in range(1, i + 1):
            o, z = marc[j - 1]
            col = _cruz(z, tuple(pc[k] - o[k] for k in range(3)))
            for k in range(3):
                Jv[k][j - 1] = col[k]
        for a in range(6):
            for b in range(6):
                s = sum(Jv[k][a] * Jv[k][b] for k in range(3))
                if a < i and b < i:                      # Jw: columnas z_{j-1}
                    s_w = sum(marc[a][1][k] * marc[b][1][k] for k in range(3))
                    M[a][b] += m * s + Ig * s_w
                else:
                    M[a][b] += m * s
    return M


def vector_G(q_grados, carga=None):
    """G(q) = ∂P/∂q  [N·m]  con P = Σ m·g·z_c."""
    marc = _marcos(q_grados)
    G = [0.0] * 6
    for m, i, frac, _ in _cuerpos(carga):
        pc = _centro(marc, i, frac)
        for j in range(1, i + 1):
            o, z = marc[j - 1]
            G[j - 1] += m * G_GRAV * _cruz(z, tuple(pc[k] - o[k] for k in range(3)))[2]
    return G


def energia_potencial(q_grados, carga=None):
    marc = _marcos(q_grados)
    return sum(m * G_GRAV * _centro(marc, i, f)[2] for m, i, f, _ in _cuerpos(carga))


def _dM(q_grados, carga=None, h=1e-5):
    """∂M/∂q_k (derivada numérica central), k = 0..5."""
    out = []
    for k in range(6):
        qp, qm = list(q_grados), list(q_grados)
        qp[k] += math.degrees(h)
        qm[k] -= math.degrees(h)
        Mp, Mm = matriz_M(qp, carga), matriz_M(qm, carga)
        out.append([[(Mp[a][b] - Mm[a][b]) / (2 * h) for b in range(6)] for a in range(6)])
    return out


def vector_Cqd(q_grados, qd_rad, carga=None):
    """C(q,q̇)·q̇ con los símbolos de Christoffel."""
    dM = _dM(q_grados, carga)
    res = [0.0] * 6
    for k in range(6):
        for j in range(6):
            for i in range(6):
                c = 0.5 * (dM[i][k][j] + dM[j][k][i] - dM[k][i][j])
                res[k] += c * qd_rad[i] * qd_rad[j]
    return res


def pares(q_grados, qd_grados_s=None, qdd_grados_s2=None, carga=None):
    """τ = M·q̈ + C·q̇ + G   [N·m] (sin velocidad ni aceleración: solo gravedad)."""
    qd = [math.radians(v) for v in (qd_grados_s or [0.0] * 6)]
    qdd = [math.radians(v) for v in (qdd_grados_s2 or [0.0] * 6)]
    G = vector_G(q_grados, carga)
    if not any(qd) and not any(qdd):
        return G
    M = matriz_M(q_grados, carga)
    Cq = vector_Cqd(q_grados, qd, carga) if any(qd) else [0.0] * 6
    return [sum(M[a][b] * qdd[b] for b in range(6)) + Cq[a] + G[a] for a in range(6)]


def a_kgfcm(tau_nm):
    return [t * NM_A_KGFCM for t in tau_nm]


def margen_servo(tau_nm):
    """Por articulación: (par pedido a cada servo [kgf·cm], par disponible, % usado)."""
    filas = []
    for t, par, n in zip(a_kgfcm(tau_nm), PAR_SERVO_KGFCM, SERVOS_POR_ARTICULACION):
        pedido = abs(t) / n
        filas.append((pedido, par, 100.0 * pedido / par))
    return filas


def aceleracion_directa(q_grados, qd_rad, tau=None, carga=None):
    """q̈ = M⁻¹ (τ − C q̇ − G)  [rad/s²] (dinámica directa; τ = 0 si no se da)."""
    M = matriz_M(q_grados, carga)
    b = [(tau[i] if tau else 0.0) - c - g for i, (c, g) in
         enumerate(zip(vector_Cqd(q_grados, qd_rad, carga), vector_G(q_grados, carga)))]
    return _resolver(M, b)


def _resolver(A, b):
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            for k in range(c, n + 1):
                M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in reversed(range(n)):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x


def energia_total(q_grados, qd_rad, carga=None):
    M = matriz_M(q_grados, carga)
    cin_ = 0.5 * sum(qd_rad[a] * M[a][b] * qd_rad[b] for a in range(6) for b in range(6))
    return cin_ + energia_potencial(q_grados, carga)


def texto_dinamica(q_grados, qd=None, qdd=None, carga=None):
    tau = pares(q_grados, qd, qdd, carga)
    out = ["DINÁMICA (Euler–Lagrange):   τ = M(q)·q̈ + C(q,q̇)·q̇ + G(q)", "",
           f"Configuración  q = {[round(v, 2) for v in q_grados]}°",
           f"Velocidad      q̇ = {qd or [0] * 6} °/s      Aceleración  q̈ = {qdd or [0] * 6} °/s²",
           f"Carga en la punta: {CARGA if carga is None else carga:.3f} kg", "",
           "Masas por eslabón [kg]: " + ", ".join(f"m{i + 1}={m:.3f}" for i, m in enumerate(MASAS)), "",
           "Pares articulares:",
           "  art │   τ [N·m]   │ τ [kgf·cm] │ por servo │ servo [kgf·cm] │ % usado",
           " ─────┼─────────────┼────────────┼───────────┼────────────────┼────────"]
    for i, (t, (ped, par, pct)) in enumerate(zip(tau, margen_servo(tau)), start=1):
        out.append(f"  θ{i}  │ {t:>10.4f}  │ {t * NM_A_KGFCM:>9.2f}  │ {ped:>8.2f}  │ {par:>13.1f}  │ {pct:>5.0f}%")
    return "\n".join(out)


if __name__ == "__main__":
    for q in ([0] * 6, [0, 45, -20, 0, 30, 0], [30, 20, -20, 0, 10, 0]):
        print(texto_dinamica(q), "\n")
