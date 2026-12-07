"""Robotim — núcleo de cinemática del brazo de 6 GDL (sin interfaz gráfica).

Longitudes en cm, ángulos en grados. Convención del programa:
    q = 0° es la posición inicial (brazo estirado) y cada articulación se mueve
    de -90° a +90°.  (En el servo, q = 0° corresponde a 90°.)

Tabla Denavit-Hartenberg (DH estándar, A_i = Rz(θ)·Tz(d)·Tx(a)·Rx(α)):

    i    θ_i         d_i    α_i     a_i
    1    q1          a1     90°     a2
    2    q2          0      0°      a3
    3    q3 + 90°    0      90°     0
    4    q4          a4    -90°     0
    5    q5          0      90°     0
    6    q6          a5     0°      0

Los ejes de las articulaciones 4, 5 y 6 se cortan (muñeca esférica), por eso la
cinemática inversa se separa en brazo (q1, q2, q3) y muñeca (q4, q5, q6).
Solo usa la librería estándar (sympy es opcional, solo para mostrar matrices simbólicas).
"""
import math
from typing import List, Optional, Tuple

A1, A2, A3, A4, A5 = 5.38, 0.0, 11.217, 12.876, 4.405
PI = math.pi

# (desfase de θ [rad], d, α [rad], a)
DH = (
    (0.0,    A1,   PI / 2,  A2),
    (0.0,    0.0,  0.0,     A3),
    (PI / 2, 0.0,  PI / 2,  0.0),
    (0.0,    A4,   -PI / 2, 0.0),
    (0.0,    0.0,  PI / 2,  0.0),
    (0.0,    A5,   0.0,     0.0),
)
NOMBRES_Q = ("q1", "q2", "q3", "q4", "q5", "q6")
LIMITES = tuple((-90.0, 90.0) for _ in range(6))

# Orientación de la herramienta con todas las articulaciones en 0
R_INICIAL = ((0, 0, 1), (0, -1, 0), (1, 0, 0))


# ---------- Álgebra mínima ----------

def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))]
            for i in range(len(A))]


def _tr(A):
    return [list(f) for f in zip(*A)]


def _identidad():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def _dh(theta, d, alpha, a):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return [[ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]]


def _ang(x):
    """Ángulo en (-π, π]."""
    y = math.atan2(math.sin(x), math.cos(x))
    return PI if y <= -PI + 1e-12 else y


def matriz_A(i, q_grados):
    """A_i (i = 1..6) con el ángulo q_i dado (grados)."""
    off, d, al, a = DH[i - 1]
    return _dh(math.radians(q_grados) + off, d, al, a)


# ---------- Cinemática directa ----------

def cinematica_directa(q_grados, hasta=6):
    """T desde la base hasta la articulación `hasta` (4x4)."""
    T = _identidad()
    for i in range(1, hasta + 1):
        T = _mm(T, matriz_A(i, q_grados[i - 1]))
    return T


def posiciones(q_grados):
    """Orígenes (x, y, z) de los marcos 0..6, para dibujar el brazo."""
    T, puntos = _identidad(), [(0.0, 0.0, 0.0)]
    for i in range(1, 7):
        T = _mm(T, matriz_A(i, q_grados[i - 1]))
        puntos.append((T[0][3], T[1][3], T[2][3]))
    return puntos


def matriz_rpy(roll, pitch, yaw):
    """R = Ry(pitch)·Rz(roll)·Rx(yaw) (radianes)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return [[cp * cr, sp * sy - sr * cp * cy, sp * cy + sr * sy * cp],
            [sr, cr * cy, -sy * cr],
            [-sp * cr, sp * sr * cy + sy * cp, -sp * sr * sy + cp * cy]]


def rpy_de_matriz(R06) -> Tuple[float, float, float]:
    """Inversa de R06 = R_INICIAL · Ry(pitch)·Rz(roll)·Rx(yaw): (roll, pitch, yaw) en grados."""
    R = _mm(R_INICIAL, R06)            # R_INICIAL es su propia inversa
    sr = max(-1.0, min(1.0, R[1][0]))
    roll = math.asin(sr)
    if abs(math.cos(roll)) > 1e-9:
        yaw = math.atan2(-R[1][2], R[1][1])
        pitch = math.atan2(-R[2][0], R[0][0])
    else:                              # roll = ±90°: yaw y pitch se mezclan
        yaw = 0.0
        pitch = math.atan2(R[0][2], -sr * R[0][1])
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


def pose_de(T):
    """(x, y, z, roll, pitch, yaw): cm y grados."""
    return (T[0][3], T[1][3], T[2][3]) + rpy_de_matriz([f[:3] for f in T[:3]])


def matriz_de_pose(x, y, z, roll, pitch, yaw):
    R = _mm(R_INICIAL, matriz_rpy(*(math.radians(v) for v in (roll, pitch, yaw))))
    return [R[0] + [x], R[1] + [y], R[2] + [z], [0.0, 0.0, 0.0, 1.0]]


# ---------- Cinemática inversa ----------

def _error(T1, T2):
    ep = math.dist((T1[0][3], T1[1][3], T1[2][3]), (T2[0][3], T2[1][3], T2[2][3]))
    eo = math.sqrt(sum((T1[i][j] - T2[i][j]) ** 2 for i in range(3) for j in range(3)))
    return ep, eo


def cinematica_inversa(x, y, z, roll, pitch, yaw, limites=LIMITES, tol=1e-6):
    """Todas las soluciones (hasta 8) para la pose dada.

    Devuelve [(q grados [6], error_posición_cm, error_orientación, dentro_de_límites)].
    """
    return cinematica_inversa_matriz(matriz_de_pose(x, y, z, roll, pitch, yaw), limites, tol)


def cinematica_inversa_matriz(T, limites=LIMITES, tol=1e-6):
    R06 = [f[:3] for f in T[:3]]
    p = (T[0][3], T[1][3], T[2][3])
    pw = [p[i] - A5 * R06[i][2] for i in range(3)]       # centro de la muñeca
    rw = math.hypot(pw[0], pw[1])

    if rw < 1e-9:                                        # sobre el eje de la base: q1 libre
        opciones_q1 = [(0.0, 0.0)]
    else:
        q1 = math.atan2(pw[1], pw[0])
        opciones_q1 = [(q1, rw), (_ang(q1 + PI), -rw)]   # brazo hacia delante / atrás

    soluciones = []
    for q1, r_firmado in opciones_q1:
        rr, h = r_firmado - A2, pw[2] - A1
        D = (rr * rr + h * h - A3 * A3 - A4 * A4) / (2 * A3 * A4)
        if abs(D) > 1 + 1e-9:
            continue                                     # fuera de alcance
        D = max(-1.0, min(1.0, D))
        for signo in (1, -1):                            # codo
            q3 = signo * math.acos(D)
            q2 = math.atan2(h, rr) - math.atan2(A4 * math.sin(q3), A3 + A4 * math.cos(q3))
            R03 = [f[:3] for f in cinematica_directa(
                [math.degrees(q1), math.degrees(q2), math.degrees(q3)], 3)[:3]]
            R36 = _mm(_tr(R03), R06)                     # = Rz(q4)·Ry(q5)·Rz(q6)
            s5 = math.hypot(R36[0][2], R36[1][2])
            if s5 > 1e-9:
                for sg in (1, -1):                       # muñeca: q5 positivo / negativo
                    q5 = math.atan2(sg * s5, R36[2][2])
                    q4 = math.atan2(sg * R36[1][2], sg * R36[0][2])
                    q6 = math.atan2(sg * R36[2][1], -sg * R36[2][0])
                    soluciones.append((q1, q2, q3, q4, q5, q6))
            else:                                        # q5 = 0 ó π: solo q4 ± q6 queda fijo
                q5 = 0.0 if R36[2][2] > 0 else PI
                q6 = (math.atan2(R36[1][0], R36[0][0]) if q5 == 0.0
                      else math.atan2(R36[1][0], -R36[0][0]))
                soluciones.append((q1, q2, q3, 0.0, q5, q6))

    salida, vistas = [], set()
    for sol in soluciones:
        q = [math.degrees(_ang(v)) for v in sol]
        ep, eo = _error(cinematica_directa(q), T)
        if ep > tol * 10 or eo > tol * 10:
            continue
        clave = tuple(round(v, 4) for v in q)
        if clave in vistas:
            continue
        vistas.add(clave)
        dentro = all(lo - 1e-9 <= v <= hi + 1e-9 for v, (lo, hi) in zip(q, limites))
        salida.append((q, ep, eo, dentro))
    salida.sort(key=lambda s: s[0])
    return salida


def elegir_solucion(soluciones, q_actual) -> Optional[tuple]:
    """De las soluciones dentro de límites, la que menos mueve el robot (None si no hay)."""
    validas = [s for s in soluciones if s[3]]
    if not validas:
        return None
    return min(validas, key=lambda s: max(abs(a - b) for a, b in zip(s[0], q_actual)))


# ---------- Texto: cómo se resuelve (para mostrar en pantalla) ----------

def _num(v, dec=3):
    return 0.0 if abs(v) < 0.5 * 10 ** -dec else v


def matriz_txt(M, dec=3, sangria="    "):
    filas = [[f"{_num(v, dec):.{dec}f}" for v in fila] for fila in M]
    ancho = max(len(x) for f in filas for x in f)
    return "\n".join(f"{sangria}│ " + "  ".join(x.rjust(ancho) for x in f) + " │" for f in filas)


FORMULA_A = """    A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i) =
    │ cosθ   -senθ·cosα    senθ·senα   a·cosθ │
    │ senθ    cosθ·cosα   -cosθ·senα   a·senθ │
    │ 0       senα          cosα       d      │
    │ 0       0             0          1      │"""


def filas_dh(q_grados):
    """[(i, 'θ simbólico', θ actual°, d, α°, a)] con los q dados."""
    filas = []
    for i, (off, d, al, a) in enumerate(DH, start=1):
        simb = NOMBRES_Q[i - 1] + (f" + {math.degrees(off):.0f}°" if off else "")
        filas.append((i, simb, q_grados[i - 1] + math.degrees(off), d, math.degrees(al), a))
    return filas


def texto_tabla_dh(q_grados):
    out = ["  i │ θ_i            θ_i actual │    d_i        α_i       a_i",
           " ───┼───────────────────────────┼─────────────────────────────"]
    for i, simb, th, d, al, a in filas_dh(q_grados):
        out.append(f"  {i} │ {simb:<12} {th:>9.2f}° │ {d:>7.3f}  {al:>7.1f}°  {a:>7.3f}")
    return "\n".join(out)


def texto_directa(q_grados) -> str:
    out = ["CINEMÁTICA DIRECTA:  T = A1·A2·A3·A4·A5·A6", "", FORMULA_A, ""]
    T = _identidad()
    for i in range(1, 7):
        off, d, al, a = DH[i - 1]
        th = q_grados[i - 1] + math.degrees(off)
        A = matriz_A(i, q_grados[i - 1])
        out.append(f"── Articulación {i}:  θ = {th:.2f}°   d = {d:g}   α = {math.degrees(al):.0f}°   a = {a:g}")
        out.append(f"  A{i} =")
        out.append(matriz_txt(A))
        T = _mm(T, A)
        nombre = "A1" if i == 1 else f"T0→{i-1}·A{i}"
        out.append(f"  T0→{i} = {nombre} =")
        out.append(matriz_txt(T))
        out.append("")
    x, y, z, roll, pitch, yaw = pose_de(T)
    out += ["RESULTADO  T = T0→6  (la última columna es la posición):",
            f"  x = {x:.3f} cm    y = {y:.3f} cm    z = {z:.3f} cm",
            f"  roll = {roll:.2f}°   pitch = {pitch:.2f}°   yaw = {yaw:.2f}°",
            "  (orientación: R = R0_6_inicial · Ry(pitch)·Rz(roll)·Rx(yaw))"]
    return "\n".join(out)


def texto_inversa(T, q_grados=None) -> str:
    """Desarrollo de la cinemática inversa para la pose T; si se da q, sigue esa rama."""
    x, y, z, roll, pitch, yaw = pose_de(T)
    R06 = [f[:3] for f in T[:3]]
    out = ["CINEMÁTICA INVERSA (muñeca esférica: se separa brazo y muñeca)", "",
           f"Pose deseada:  x = {x:.3f}  y = {y:.3f}  z = {z:.3f} cm   "
           f"roll = {roll:.2f}°  pitch = {pitch:.2f}°  yaw = {yaw:.2f}°", "",
           "1) Orientación:  R06 = R0_6_inicial · Ry(pitch)·Rz(roll)·Rx(yaw)",
           matriz_txt(R06), ""]
    pw = [T[i][3] - A5 * R06[i][2] for i in range(3)]
    out += ["2) Centro de la muñeca (origen de los marcos 4 y 5):  pw = p − a5·(3ª columna de R06)",
            f"   pw = ({T[0][3]:.3f}, {T[1][3]:.3f}, {T[2][3]:.3f}) − {A5:g}·({R06[0][2]:.3f}, "
            f"{R06[1][2]:.3f}, {R06[2][2]:.3f}) = ({pw[0]:.3f}, {pw[1]:.3f}, {pw[2]:.3f})", ""]
    rw = math.hypot(pw[0], pw[1])
    q1a = math.degrees(math.atan2(pw[1], pw[0])) if rw > 1e-9 else 0.0
    atras = False
    if q_grados is not None and rw > 1e-9:
        atras = abs(math.degrees(_ang(math.radians(q_grados[0] - q1a)))) > 90
    q1 = q1a + (180.0 if atras else 0.0)
    r = -rw if atras else rw
    out += ["3) q1 (giro de la base):  q1 = atan2(pw_y, pw_x)   (o +180° con el brazo hacia atrás)",
            f"   q1 = atan2({pw[1]:.3f}, {pw[0]:.3f}) = {q1a:.2f}°"
            + (f"  → brazo hacia atrás: q1 = {_num(math.degrees(_ang(math.radians(q1)))):.2f}°" if atras else ""), ""]
    h = pw[2] - A1
    D = (r * r + h * h - A3 * A3 - A4 * A4) / (2 * A3 * A4)
    out += ["4) Brazo plano de dos eslabones (a3, a4):   r = ±√(pw_x²+pw_y²),   h = pw_z − a1",
            f"   r = {r:.3f},   h = {pw[2]:.3f} − {A1:g} = {h:.3f}",
            "   cos q3 = (r² + h² − a3² − a4²) / (2·a3·a4)",
            f"   cos q3 = ({r:.3f}² + {h:.3f}² − {A3:g}² − {A4:g}²) / (2·{A3:g}·{A4:g}) = {D:.5f}"]
    if abs(D) > 1 + 1e-9:
        out += ["   |cos q3| > 1  →  el punto está fuera del alcance del brazo."]
        return "\n".join(out)
    D = max(-1.0, min(1.0, D))
    signo = -1 if (q_grados is not None and q_grados[2] < 0) else 1
    q3 = signo * math.acos(D)
    q2 = math.atan2(h, r) - math.atan2(A4 * math.sin(q3), A3 + A4 * math.cos(q3))
    out += [f"   q3 = ±acos({D:.5f}) = {math.degrees(q3):.2f}°   (el otro signo es el otro codo)", "",
            "5) q2 = atan2(h, r) − atan2(a4·sen q3, a3 + a4·cos q3)",
            f"   q2 = atan2({h:.3f}, {r:.3f}) − atan2({A4 * math.sin(q3):.3f}, {A3 + A4 * math.cos(q3):.3f})"
            f" = {_num(math.degrees(_ang(q2))):.2f}°", ""]
    R03 = [f[:3] for f in cinematica_directa(
        [math.degrees(_ang(math.radians(q1))), math.degrees(q2), math.degrees(q3)], 3)[:3]]
    R36 = _mm(_tr(R03), R06)
    out += ["6) Orientación que le toca a la muñeca:  R36 = R03ᵀ · R06 = Rz(q4)·Ry(q5)·Rz(q6)",
            "   R03 ="] + [matriz_txt(R03, sangria="   ")] + ["   R36 ="] + [matriz_txt(R36, sangria="   ")] + [""]
    s5 = math.hypot(R36[0][2], R36[1][2])
    out += ["7) Muñeca (ángulos ZYZ):",
            "   q5 = atan2(±√(R36[0,2]² + R36[1,2]²), R36[2,2])",
            "   q4 = atan2(R36[1,2], R36[0,2])        q6 = atan2(R36[2,1], −R36[2,0])   (cambian de signo si q5 < 0)"]
    if s5 > 1e-9:
        sg = -1 if (q_grados is not None and q_grados[4] < 0) else 1
        q5 = math.atan2(sg * s5, R36[2][2])
        q4 = math.atan2(sg * R36[1][2], sg * R36[0][2])
        q6 = math.atan2(sg * R36[2][1], -sg * R36[2][0])
        out.append(f"   q5 = {math.degrees(q5):.2f}°    q4 = {math.degrees(q4):.2f}°    q6 = {math.degrees(q6):.2f}°")
    else:
        out.append("   (q5 ≈ 0°/180°: muñeca singular, solo se fija q4 ± q6; se toma q4 = 0°)")
    return "\n".join(out)


def texto_simbolico() -> str:
    """Matrices A1..A6 con los q como símbolos (necesita sympy; es opcional)."""
    try:
        from sympy import Matrix, Rational, Symbol, cos, pi, pretty, sin
    except ImportError:
        return "Para ver las matrices simbólicas instala sympy:  sudo pacman -S python-sympy"
    out = ["Matrices A_i con q simbólico (longitudes en cm):", ""]
    for i, (off, d, al, a) in enumerate(DH, start=1):
        q = Symbol(NOMBRES_Q[i - 1])
        th = q + (pi / 2 if off else 0)
        ca, sa = round(math.cos(al)), round(math.sin(al))
        d_, a_ = Rational(str(d)), Rational(str(a))
        A = Matrix([[cos(th), -sin(th) * ca, sin(th) * sa, a_ * cos(th)],
                    [sin(th), cos(th) * ca, -cos(th) * sa, a_ * sin(th)],
                    [0, sa, ca, d_], [0, 0, 0, 1]])
        out += [f"A{i} =  (θ = {NOMBRES_Q[i-1]}{' + 90°' if off else ''}, d = {d:g}, "
                f"α = {math.degrees(al):.0f}°, a = {a:g})", pretty(A), ""]
    out.append("T = A1·A2·A3·A4·A5·A6")
    return "\n".join(out)
