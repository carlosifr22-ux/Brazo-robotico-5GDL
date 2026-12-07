# Adicionales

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
