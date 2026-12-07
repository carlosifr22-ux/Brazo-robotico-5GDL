"""Genera Robotim_validacion.xlsx: plantilla de validación experimental y datos del prototipo."""
from openpyxl import Workbook
from openpyxl.comments import Comment
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.utils import get_column_letter as L

import cinematica as cin
from datos import Calibracion

POSES = [[0, 0, 0, 0, 0, 0], [30, 20, -20, 0, 10, 0], [-30, 40, -10, 0, 20, 0],
         [45, 10, -15, 10, 0, 0], [0, 45, -20, 0, 30, 0]]
REPS = 3
F, FB = Font(name="Arial", size=10), Font(name="Arial", size=10, bold=True)
AZUL = Font(name="Arial", size=10, color="0000FF")
ENC = PatternFill("solid", fgColor="D9E1F2")
ENTRADA = PatternFill("solid", fgColor="FFF2CC")
FINO = Side(style="thin", color="999999")
BORDE = Border(left=FINO, right=FINO, top=FINO, bottom=FINO)

wb = Workbook()


def hoja(nombre, anchos):
    ws = wb.create_sheet(nombre)
    for i, a in enumerate(anchos, start=1):
        ws.column_dimensions[L(i)].width = a
    return ws


def celda(ws, ref, v, fuente=F, relleno=None, fmt=None, borde=True, alinea=None):
    c = ws[ref]
    c.value, c.font = v, fuente
    if relleno: c.fill = relleno
    if fmt: c.number_format = fmt
    if borde: c.border = BORDE
    if alinea: c.alignment = Alignment(horizontal=alinea, vertical="center", wrap_text=True)
    return c


def encabezados(ws, fila, textos, col0=1):
    for i, t in enumerate(textos):
        celda(ws, f"{L(col0 + i)}{fila}", t, FB, ENC, alinea="center")


wb.remove(wb.active)

# ---------------- Instrucciones ----------------
ws = hoja("Instrucciones", [110])
lineas = [
    ("Robotim — plantilla de validación experimental", FB),
    ("", F),
    ("QUÉ HACER", FB),
    ("1. En Robotim pon el brazo en cada pose (hoja «Poses», columnas θ1…θ6) y envíala al robot. Fija una regla/escuadra o una hoja milimétrica", F),
    ("   con el origen en el centro de la base (eje del servo θ1, a nivel del piso).", F),
    ("2. Mide la posición de la punta (x, y, z en cm) y escríbela en las celdas AMARILLAS de «Poses». Repite cada pose 3 veces: ", F),
    ("   entre repeticiones manda el robot a otra pose y regresa, para medir repetibilidad de verdad.", F),
    ("3. La orientación (opcional) va en «Orientación» — mídela con un inclinómetro/app de nivel.", F),
    ("4. «Resumen» calcula solo: exactitud (error de posición), repetibilidad (ISO 9283) y si cumple la tolerancia que pongas.", F),
    ("", F),
    ("CELDAS: amarillas con letra azul = tú las llenas. Letra negra = fórmula o dato del programa. No toques las fórmulas.", F),
    ("Valores teóricos (x, y, z, roll, pitch, yaw) = salida de cinemática directa de cinematica.py (A1=5.38, A2=0, A3=11.217, A4=12.876, A5=4.405 cm).", F),
    ("Ejemplo de formato de una medición:   x = 27.4   y = 0.3   z = 5.5   (cm, un decimal)", F),
    ("", F),
    ("DEFINICIONES (para la memoria)", FB),
    ("Error de posición = √(Δx² + Δy² + Δz²) entre el punto teórico y el medido [cm].", F),
    ("Exactitud AP = distancia entre el baricentro de las repeticiones y el punto teórico.", F),
    ("Repetibilidad RP = l̄ + 3·S, con l_j = distancia de cada medición a su baricentro (ISO 9283).", F),
    ("Importante: el robot usa servos hobby sin realimentación; espera errores de 0.5–2 cm por holgura y flexión, y documéntalos.", F),
]
for i, (t, f) in enumerate(lineas, start=1):
    c = ws.cell(row=i, column=1, value=t)
    c.font = f
    c.alignment = Alignment(wrap_text=True)

# ---------------- Poses ----------------
ws = hoja("Poses", [7, 6] + [8] * 6 + [9] * 3 + [10] * 3 + [12, 14])
ws["A1"].value, ws["A1"].font = "Validación de posición (cm)", Font(name="Arial", size=12, bold=True)
encabezados(ws, 3, ["Pose", "Rep"] + [f"θ{i}°" for i in range(1, 7)] +
            ["x teór.", "y teór.", "z teór.", "x med.", "y med.", "z med.", "Error pos. [cm]", "Dist. al baricentro [cm]"])
for k, q in enumerate(POSES):
    T = cin.cinematica_directa(q)
    for r in range(REPS):
        fila = 4 + k * REPS + r
        celda(ws, f"A{fila}", k + 1, alinea="center")
        celda(ws, f"B{fila}", r + 1, alinea="center")
        for j, v in enumerate(q):
            celda(ws, f"{L(3 + j)}{fila}", v, AZUL, ENTRADA, "0.0")
        for j in range(3):
            celda(ws, f"{L(9 + j)}{fila}", round(T[j][3], 3), F, None, "0.00")
            celda(ws, f"{L(12 + j)}{fila}", None, AZUL, ENTRADA, "0.0")
        celda(ws, f"O{fila}", f'=IF(COUNT(L{fila}:N{fila})=3,SQRT((L{fila}-I{fila})^2+(M{fila}-J{fila})^2+(N{fila}-K{fila})^2),"")', fmt="0.00")
        # distancia al baricentro de su pose (calculado en Resumen)
        celda(ws, f"P{fila}", f'=IF(COUNT(L{fila}:N{fila})=3,IFERROR(SQRT((L{fila}-Resumen!$B${4 + k})^2+(M{fila}-Resumen!$C${4 + k})^2+(N{fila}-Resumen!$D${4 + k})^2),""),"")', fmt="0.00")
ws["I3"].comment = Comment("Salen de cinemática directa (cinematica.py) con los θ de la fila.", "Robotim")
ws.freeze_panes = "C4"

# ---------------- Orientación ----------------
wo = hoja("Orientación", [7, 10, 10, 10, 10, 10, 10, 12, 12, 12])
wo["A1"].value, wo["A1"].font = "Validación de orientación (°) — opcional", Font(name="Arial", size=12, bold=True)
encabezados(wo, 3, ["Pose", "roll teór.", "pitch teór.", "yaw teór.", "roll med.", "pitch med.", "yaw med.",
                    "Δ roll", "Δ pitch", "Δ yaw"])
for k, q in enumerate(POSES):
    fila = 4 + k
    pose = cin.pose_de(cin.cinematica_directa(q))
    celda(wo, f"A{fila}", k + 1, alinea="center")
    for j in range(3):
        celda(wo, f"{L(2 + j)}{fila}", round(pose[3 + j], 2), F, None, "0.0")
        celda(wo, f"{L(5 + j)}{fila}", None, AZUL, ENTRADA, "0.0")
        celda(wo, f"{L(8 + j)}{fila}", f'=IF(ISNUMBER({L(5 + j)}{fila}),ABS({L(5 + j)}{fila}-{L(2 + j)}{fila}),"")', fmt="0.0")

# ---------------- Resumen ----------------
wr = hoja("Resumen", [8, 11, 11, 11, 16, 16, 14, 14])
wr["A1"].value, wr["A1"].font = "Resumen: exactitud y repetibilidad", Font(name="Arial", size=12, bold=True)
celda(wr, "F1", "Tolerancia [cm]:", FB, borde=False)
celda(wr, "G1", 1.0, AZUL, ENTRADA, "0.0")
wr["G1"].comment = Comment("Supuesto: tolerancia aceptable de 1 cm. Cámbiala según lo que pida tu profe.", "Robotim")
encabezados(wr, 3, ["Pose", "x̄ med.", "ȳ med.", "z̄ med.", "Exactitud AP [cm]", "Repetibilidad RP [cm]",
                    "¿AP ≤ tol.?", "¿RP ≤ tol.?"])
for k in range(len(POSES)):
    fila, a, b = 4 + k, 4 + k * REPS, 3 + (k + 1) * REPS
    celda(wr, f"A{fila}", k + 1, alinea="center")
    for col, src in (("B", "L"), ("C", "M"), ("D", "N")):
        celda(wr, f"{col}{fila}", f'=IF(COUNT(Poses!{src}{a}:{src}{b})={REPS},AVERAGE(Poses!{src}{a}:{src}{b}),"")', fmt="0.00")
    celda(wr, f"E{fila}", f'=IF(B{fila}="","",SQRT((B{fila}-Poses!I{a})^2+(C{fila}-Poses!J{a})^2+(D{fila}-Poses!K{a})^2))', fmt="0.00")
    celda(wr, f"F{fila}", f'=IF(B{fila}="","",AVERAGE(Poses!P{a}:P{b})+3*STDEV(Poses!P{a}:P{b}))', fmt="0.00")
    celda(wr, f"G{fila}", f'=IF(E{fila}="","",IF(E{fila}<=$G$1,"Sí","No"))', alinea="center")
    celda(wr, f"H{fila}", f'=IF(F{fila}="","",IF(F{fila}<=$G$1,"Sí","No"))', alinea="center")
n = len(POSES)
celda(wr, f"A{5 + n}", "Prom.", FB, ENC, alinea="center")
celda(wr, f"E{5 + n}", f'=IFERROR(AVERAGE(E4:E{3 + n}),"")', FB, fmt="0.00")
celda(wr, f"F{5 + n}", f'=IFERROR(AVERAGE(F4:F{3 + n}),"")', FB, fmt="0.00")

# ---------------- Prototipo ----------------
wp = hoja("Prototipo", [24, 16, 16, 16, 16, 34])
wp["A1"].value, wp["A1"].font = "Prototipo: dimensiones, rangos y componentes", Font(name="Arial", size=12, bold=True)
encabezados(wp, 3, ["Dimensión (parámetro DH)", "Valor [cm]", "Qué es"])
for i, (n_, v, desc) in enumerate([("a1 (d1)", cin.A1, "altura del hombro sobre la base"),
                                   ("a2", cin.A2, "desplazamiento del hombro"),
                                   ("a3", cin.A3, "brazo (hombro → codo)"),
                                   ("a4 (d4)", cin.A4, "antebrazo (codo → muñeca)"),
                                   ("a5 (d6)", cin.A5, "muñeca → punta del gripper")]):
    celda(wp, f"A{4 + i}", n_)
    celda(wp, f"B{4 + i}", v, fmt="0.000")
    celda(wp, f"C{4 + i}", desc)
celda(wp, "A9", "Alcance máx. (cm)", FB)
celda(wp, "B9", "=B6+B7+B8", FB, fmt="0.00")
cal = Calibracion()
encabezados(wp, 11, ["Rango articular", "θ mín [°]", "θ máx [°]", "Servo mín [°]", "Servo máx [°]", "Observación"])
obs = ["90° físicos = θ 0°", "2 servos en espejo", "0° servo = antebrazo arriba", "normal", "normal", "gripper"]
for i in range(6):
    celda(wp, f"A{12 + i}", f"θ{i + 1}")
    celda(wp, f"B{12 + i}", cal.limites[i][0], fmt="0")
    celda(wp, f"C{12 + i}", cal.limites[i][1], fmt="0")
    celda(wp, f"D{12 + i}", cal.servo_lim[i][0], fmt="0")
    celda(wp, f"E{12 + i}", cal.servo_lim[i][1], fmt="0")
    celda(wp, f"F{12 + i}", obs[i])
encabezados(wp, 19, ["Componente", "Cantidad", "Modelo (llena)", "Masa [g] (pesa)", "", "Notas"])
comps = [("Servomotor θ1 (base)", 1), ("Servomotores θ2 (hombro)", 2), ("Servomotor θ3 (codo)", 1),
         ("Servomotor θ4 (muñeca)", 1), ("Servomotor θ5 (muñeca)", 1), ("Servomotor θ6 (gripper)", 1),
         ("ESP32 DevKit", 1), ("Fuente de servos 5–6 V (A)", 1), ("Cable USB", 1), ("Estructura / eslabones", 1)]
for i, (n_, c_) in enumerate(comps):
    celda(wp, f"A{20 + i}", n_)
    celda(wp, f"B{20 + i}", c_, alinea="center")
    for col in "CD":
        celda(wp, f"{col}{20 + i}", None, AZUL, ENTRADA)
celda(wp, f"A{20 + len(comps)}", "Masa total [g]", FB)
celda(wp, f"D{20 + len(comps)}", f"=SUM(D20:D{19 + len(comps)})", FB, fmt="0")
encabezados(wp, 33, ["Conexión (firmware)", "GPIO ESP32", "Servo"])
pines = [("Señal θ1", 13, "base"), ("Señal θ2 izquierdo", 14, "hombro izq."), ("Señal θ3", 27, "codo"),
         ("Señal θ4", 26, "muñeca"), ("Señal θ5", 25, "muñeca"), ("Señal θ6", 33, "gripper"),
         ("Señal θ2 derecho", 32, "hombro der. (espejo)"), ("GND común", "GND", "fuente + ESP32"),
         ("Alimentación servos", "V+ fuente", "NO del 5 V del ESP32")]
for i, (a_, b_, c_) in enumerate(pines):
    celda(wp, f"A{34 + i}", a_)
    celda(wp, f"B{34 + i}", b_, alinea="center")
    celda(wp, f"C{34 + i}", c_)

wb.save("/mnt/user-data/outputs/Robotim_validacion.xlsx")
