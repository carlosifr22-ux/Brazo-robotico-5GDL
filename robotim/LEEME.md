# Robotim

Brazo de 6 GDL con ESP32: cinemática directa e inversa, puntos, secuencias y conexión por USB.

## Instalar y abrir (CachyOS)

    sudo pacman -S python-pyside6 python-pyserial python-sympy python-pytest
    cd robotim
    python main.py

(`python-sympy` solo hace falta para la pestaña de matrices simbólicas.)

## Pruebas

    python -m pytest -q

## Convención de ángulos (brazo real)

    θ = 0° es la posición inicial (brazo estirado).  servo = offset ± θ, recortado al rango del servo.

    θ1  servo 0…180   90° físicos = θ 0°           θ de −90° a +90°
    θ2  dos servos: el izquierdo (0° = atrás) lo manda el programa y el
        derecho (0° = adelante) lo pone el ESP32 en espejo (180° − izquierdo)
        servo izq = 90° − θ2                       θ de −90° a +90°
    θ3  servo 0° = antebrazo arriba, 115° = tope abajo
        servo = 90° − θ3                           θ de −25° a +90°
    θ4, θ5  normales: servo = 90° + θ              θ de −90° a +90°
    θ6  gripper: servo = θ6, tope físico en 90°    θ de 0° a 90°

Si alguna articulación se mueve al revés, marca «invertir giro» en la pestaña
«Calibración y límites». Los puntos y secuencias se guardan solos en
`~/.robotim/proyecto.json` (un proyecto guardado antes conserva su calibración vieja:
pulsa «Restablecer valores de fábrica del brazo»).

## Dinámica y validación

    python dinamica.py                       # pares articulares de 3 poses (Euler–Lagrange)
    python crear_plantilla_validacion.py     # regenera Robotim_validacion.xlsx

Las masas de `dinamica.py` son ESTIMADAS: pesa cada parte y cámbialas en `MASAS`.
Pon también el par real de tus servos en `PAR_SERVO_KGFCM`.

## ESP32

Carga `firmware/robotim_esp32/robotim_esp32.ino` con Arduino IDE (biblioteca «ESP32Servo»).
Lee el encabezado del archivo antes de conectar nada: pines, alimentación de los servos y posición inicial.

---

# Cálculos y resultados

Todos los números de esta sección salen del propio código (`cinematica.py`, `dinamica.py`); longitudes en cm, ángulos en grados.

## 1. Parámetros y tabla Denavit–Hartenberg

Dimensiones: a1 = 5.38, a2 = 0.0, a3 = 11.217, a4 = 12.876, a5 = 4.405 cm.  Alcance horizontal máximo (brazo estirado) = a3 + a4 + a5 = 28.498 cm.

Convención DH estándar:  A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i)

    A_i = │ cosθ  −senθ·cosα   senθ·senα   a·cosθ │
          │ senθ   cosθ·cosα  −cosθ·senα   a·senθ │
          │ 0      senα        cosα        d      │
          │ 0      0           0           1      │

| i | θ_i | d_i [cm] | α_i | a_i [cm] |
|---|---|---|---|---|
| 1 | q1 | 5.38 | 90° | 0 |
| 2 | q2 | 0 | 0° | 11.217 |
| 3 | q3 + 90° | 0 | 90° | 0 |
| 4 | q4 | 12.876 | -90° | 0 |
| 5 | q5 | 0 | 90° | 0 |
| 6 | q6 | 4.405 | 0° | 0 |

Los ejes de las articulaciones 4, 5 y 6 se cortan en un punto (muñeca esférica), por eso la cinemática inversa se separa en brazo (q1, q2, q3) y muñeca (q4, q5, q6).

## 2. Calibración (relación θ ↔ servo)

| Articulación | servo = | θ mín | θ máx | Servo físico |
|---|---|---|---|---|
| θ1 | 90° + θ1 | -90° | 90° | 0°…180° |
| θ2 | 90° − θ2 (el ESP32 pone el derecho en espejo) | -90° | 90° | 0°…180° |
| θ3 | 90° − θ3 | -25° | 90° | 0°…115° |
| θ4 | 90° + θ4 | -90° | 90° | 0°…180° |
| θ5 | 90° + θ5 | -90° | 90° | 0°…180° |
| θ6 | θ6 | 0° | 90° | 0°…90° |

## 3. Cinemática directa

T = A1·A2·A3·A4·A5·A6.  La última columna es la posición; la submatriz 3×3, la orientación.

**Posición inicial** q = (0, 0, 0, 0, 0, 0):

    x = 28.498   y = -0.000   z = 5.380 cm
    roll = -0.00°  pitch = -0.00°  yaw = -0.00°

**Ejemplo numérico** q = (30, 20, -20, 0, 10, 0)°:

A1  (θ = 30°, d = 5.38, α = 90°, a = 0):

       0.8660     0.0000     0.5000     0.0000
       0.5000     0.0000    -0.8660     0.0000
       0.0000     1.0000     0.0000     5.3800
       0.0000     0.0000     0.0000     1.0000

A2  (θ = 20°, d = 0, α = 0°, a = 11.217):

       0.9397    -0.3420     0.0000    10.5405
       0.3420     0.9397     0.0000     3.8364
       0.0000     0.0000     1.0000     0.0000
       0.0000     0.0000     0.0000     1.0000

A3  (θ = 70°, d = 0, α = 90°, a = 0):

       0.3420     0.0000     0.9397     0.0000
       0.9397     0.0000    -0.3420     0.0000
       0.0000     1.0000     0.0000     0.0000
       0.0000     0.0000     0.0000     1.0000

A4  (θ = 0°, d = 12.876, α = -90°, a = 0):

       1.0000     0.0000     0.0000     0.0000
       0.0000     0.0000     1.0000     0.0000
       0.0000    -1.0000     0.0000    12.8760
       0.0000     0.0000     0.0000     1.0000

A5  (θ = 10°, d = 0, α = 90°, a = 0):

       0.9848     0.0000     0.1736     0.0000
       0.1736     0.0000    -0.9848     0.0000
       0.0000     1.0000     0.0000     0.0000
       0.0000     0.0000     0.0000     1.0000

A6  (θ = 0°, d = 4.405, α = 0°, a = 0):

       1.0000     0.0000     0.0000     0.0000
       0.0000     1.0000     0.0000     0.0000
       0.0000     0.0000     1.0000     4.4050
       0.0000     0.0000     0.0000     1.0000

T = T₀⁶ = A1·A2·A3·A4·A5·A6:

      -0.1504     0.5000     0.8529    24.0362
      -0.0868    -0.8660     0.4924    13.8773
       0.9848     0.0000     0.1736     9.9814
       0.0000     0.0000     0.0000     1.0000

Resultado:  x = 24.036 cm,  y = 13.877 cm,  z = 9.981 cm;  roll = 4.98°,  pitch = 8.68°,  yaw = 29.62°

Convención de orientación:  R = R_inicial · Ry(pitch) · Rz(roll) · Rx(yaw),  con R_inicial = ((0,0,1),(0,−1,0),(1,0,0)).

## 3.1 Ecuaciones cerradas de la cinemática directa (θ → x, y, z)

Notación: c₁ = cos q1, s₁ = sen q1, etc.  φ = q2 + q3.  Verificadas contra `cinematica_directa`
con 1000 configuraciones aleatorias (error máximo ≈ 10⁻¹⁴ cm).

    r = a2 + a3·cos q2 + a4·cos φ                       (alcance en el plano del brazo)

    x = c1·r + a5·( c1·cos q5·cos φ − c1·c4·s5·sen φ + s1·s4·s5 )
    y = s1·r + a5·( s1·cos q5·cos φ − s1·c4·s5·sen φ − c1·s4·s5 )
    z = a1 + a3·sen q2 + a4·sen φ + a5·( cos q5·sen φ + c4·s5·cos φ )

Con a1 = 5.38, a2 = 0, a3 = 11.217, a4 = 12.876, a5 = 4.405 cm.
Los términos con a3 y a4 son el centro de la muñeca; el término con a5 es la dirección de la herramienta.

Orientación:

    R03 = │ −sen φ·c1   s1   cos φ·c1 │
          │ −sen φ·s1  −c1   cos φ·s1 │         R36 = Rz(q4)·Ry(q5)·Rz(q6)
          │  cos φ      0    sen φ    │         R06 = R03·R36

    Con R = R_inicial·R06:
    roll = asin(R[1][0])      pitch = atan2(−R[2][0], R[0][0])      yaw = atan2(−R[1][2], R[1][1])

## 4. Cinemática inversa

Método geométrico-analítico (justificado por la muñeca esférica):

1. Centro de la muñeca:  pw = p − a5·(3ª columna de R06)
2. q1 = atan2(pw_y, pw_x)   (o +180° con el brazo hacia atrás)
3. r = ±√(pw_x² + pw_y²),  h = pw_z − a1,  cos q3 = (r² + h² − a3² − a4²) / (2·a3·a4)   (± = los dos codos)
4. q2 = atan2(h, r) − atan2(a4·sen q3, a3 + a4·cos q3)
5. R36 = R03ᵀ·R06 = Rz(q4)·Ry(q5)·Rz(q6) → q5 = atan2(±√(R36₀₂² + R36₁₂²), R36₂₂), q4 y q6 de las demás entradas
6. Verificación: cada solución se evalúa con la cinemática directa y se descarta si el error pasa de 10⁻⁵.

### Ecuaciones de la cinemática inversa (pose → θ)

    R06 = R_inicial · Ry(pitch) · Rz(roll) · Rx(yaw)

    p_w = p − a5·( R06[0][2], R06[1][2], R06[2][2] )          centro de la muñeca

    q1 = atan2( p_wy, p_wx )                                   (o q1 + 180° con el brazo hacia atrás)

    r = ±√(p_wx² + p_wy²) − a2        h = p_wz − a1
    cos q3 = ( r² + h² − a3² − a4² ) / ( 2·a3·a4 )             (|cos q3| > 1 → fuera de alcance)
    q3 = ± acos( cos q3 )                                      (los dos signos = los dos codos)
    q2 = atan2( h, r ) − atan2( a4·sen q3, a3 + a4·cos q3 )

    R36 = R03ᵀ · R06
    q5 = atan2( ±√( R36[0][2]² + R36[1][2]² ),  R36[2][2] )
    q4 = atan2( ±R36[1][2],  ±R36[0][2] )
    q6 = atan2( ±R36[2][1],  ∓R36[2][0] )                      (signo de arriba: q5 > 0; de abajo: q5 < 0)

    Singular (q5 ≈ 0° ó 180°): solo queda fijo q4 ± q6; se toma q4 = 0.

Combinando brazo adelante/atrás, los dos codos y los dos signos de muñeca salen hasta 8 soluciones.

**Ejemplo:** pose de la sección 3 → x = 24.036, y = 13.877, z = 9.981, roll = 4.98°, pitch = 8.68°, yaw = 29.62°

Centro de la muñeca:  pw = (20.279, 11.708, 9.216) cm;  q1 = atan2(11.708, 20.279) = 30.00°

Se obtienen **8 soluciones**, 2 dentro de los límites:

| # | q1 | q2 | q3 | q4 | q5 | q6 | error pos. [cm] | ¿dentro de límites? |
|---|---|---|---|---|---|---|---|---|
| 1 | -150.00° | -178.61° | -20.00° | 0.00° | 8.61° | 180.00° | 1.5e-14 | no |
| 2 | -150.00° | -178.61° | -20.00° | 180.00° | -8.61° | 0.00° | 1.7e-14 | no |
| 3 | -150.00° | 160.00° | 20.00° | 0.00° | -10.00° | 180.00° | 9.6e-15 | no |
| 4 | -150.00° | 160.00° | 20.00° | 180.00° | 10.00° | 0.00° | 9.6e-15 | no |
| 5 | 30.00° | -1.39° | 20.00° | 0.00° | -8.61° | 0.00° | 1.8e-15 | sí |
| 6 | 30.00° | -1.39° | 20.00° | 180.00° | 8.61° | 180.00° | 1.8e-15 | no |
| 7 | 30.00° | 20.00° | -20.00° | 0.00° | 10.00° | 0.00° | 4.0e-15 | sí |
| 8 | 30.00° | 20.00° | -20.00° | 180.00° | -10.00° | 180.00° | 1.8e-15 | no |

El programa elige, entre las que caben en los límites, la que menos mueve las articulaciones respecto a la posición actual. Si ninguna cabe, no mueve el robot y lo avisa; si el punto está fuera del alcance, también.

**Punto fuera de alcance:** (100, 0, 0) cm → 0 soluciones (|cos q3| > 1).

## 5. Dinámica (Euler–Lagrange)

τ = M(q)·q̈ + C(q, q̇)·q̇ + G(q),  implementado en `dinamica.py` con jacobianos de cada centro de masa, símbolos de Christoffel para C y G = ∂P/∂q.

Simplificaciones: masa de cada eslabón concentrada en el punto medio del segmento entre sus marcos; inercia propia isotrópica I = m·L²/12 (L mínimo 4 cm); sin fricción ni elasticidad (el par real será mayor); servos como fuentes de par ideales.

**Masas ESTIMADAS (pesa las partes y cámbialas en `MASAS`):**

| Eslabón | Masa [kg] | Contenido |
|---|---|---|
| 1 | 0.250 | base giratoria + 2 servos del hombro |
| 2 | 0.180 | brazo + servo del codo |
| 3 | 0.060 | soporte del codo |
| 4 | 0.130 | antebrazo + servo de muñeca |
| 5 | 0.060 | servo y soporte de muñeca |
| 6 | 0.100 | gripper + su servo |

Par estático (brazo en reposo) y porcentaje del par de un servo de ejemplo (9.4 kgf·cm; θ2 usa dos servos, el par se reparte):

| Pose | τ1 | τ2 | τ3 | τ4 | τ5 | τ6 | % servo θ2 | % servo θ3 |
|---|---|---|---|---|---|---|---|---|
| (0, 0, 0, 0, 0, 0) | 0.000 | 0.790 | 0.306 | -0.000 | 0.022 | -0.000 | 43% | 33% |
| (0, 45, -20, 0, 30, 0) | 0.000 | 0.612 | 0.270 | 0.000 | 0.012 | 0.000 | 33% | 29% |
| (30, 20, -20, 0, 10, 0) | 0.000 | 0.760 | 0.305 | 0.000 | 0.021 | -0.000 | 41% | 33% |

(τ en N·m.)

Con q̇ = 30°/s y q̈ = 60°/s² en todas las articulaciones, τ2 pasa de 0.760 a 0.787 N·m: a estas velocidades domina la gravedad.

**Verificación automática** (`test_dinamica.py`): G = gradiente numérico de la energía potencial; jacobiano = derivada numérica de la posición; M simétrica y definida positiva; Ṁ − 2C antisimétrica; energía total constante en caída libre; τ2 y τ3 en la pose estirada = «peso × brazo» a mano.

## 6. Validación experimental

Usa `Robotim_validacion.xlsx` (5 poses × 3 repeticiones): llena las celdas amarillas con lo que midas y calcula el error de posición, la exactitud AP y la repetibilidad RP = l̄ + 3·S (ISO 9283).

Poses de la plantilla (valores teóricos de la cinemática directa):

| Pose | θ1…θ6 [°] | x | y | z [cm] |
|---|---|---|---|---|
| 1 | (0, 0, 0, 0, 0, 0) | 28.50 | -0.00 | 5.38 |
| 2 | (30, 20, -20, 0, 10, 0) | 24.04 | 13.88 | 9.98 |
| 3 | (-30, 40, -10, 0, 20, 0) | 19.55 | -11.29 | 22.40 |
| 4 | (45, 10, -15, 10, 0, 0) | 19.98 | 19.98 | 5.82 |
| 5 | (0, 45, -20, 0, 30, 0) | 22.13 | -0.00 | 22.36 |

Los valores medidos NO están aquí: se llenan con el robot real.
