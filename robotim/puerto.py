"""Robotim — conexión por puerto serie con el ESP32.

Protocolo (texto, una orden por línea, 115200 baudios):

    PC → ESP32    M a1 a2 a3 a4 a5 a6 ms     mover las 6 articulaciones (grados de SERVO; a2 = servo izquierdo,
                                             el derecho lo calcula el ESP32 en espejo)
                                             a esos ángulos en `ms` milisegundos
                  S                          parar donde esté (paro)
                  P                          ping
    ESP32 → PC    OK                         terminó de mover
                  PONG robotim               respuesta al ping
                  ERR <mensaje>              algo salió mal
"""
import threading

BAUDIOS = 115200


class ErrorPuerto(Exception):
    pass


def listar_puertos():
    """Puertos serie disponibles (vacío si no está pyserial)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return sorted(p.device for p in list_ports.comports())


def a_servo(q, calibracion):
    """Ángulos del programa (θ) → ángulos de servo, recortados al rango de cada servo.

    θ2 manda UN solo valor (el servo izquierdo); el ESP32 pone el derecho en espejo."""
    servos = []
    for v, off, inv, (smin, smax) in zip(q, calibracion.offset, calibracion.invertido,
                                         calibracion.servo_lim):
        s = off + (-v if inv else v)
        servos.append(min(smax, max(smin, s)))
    return servos


def comando_mover(servos, ms):
    if len(servos) != 6:
        raise ValueError("Se necesitan 6 ángulos de servo")
    return "M " + " ".join(f"{a:.1f}" for a in servos) + f" {int(max(0, ms))}"


def _abrir_serial_real(puerto, baudios):
    try:
        import serial
    except ImportError:
        raise ErrorPuerto("Falta pyserial.  Instálalo con:  sudo pacman -S python-pyserial") from None
    try:
        return serial.Serial(puerto, baudios, timeout=0.2, write_timeout=1.0)
    except (OSError, serial.SerialException) as e:
        raise ErrorPuerto(f"No se pudo abrir {puerto}: {e}") from None


class Conexion:
    """Escribe órdenes y lee respuestas en un hilo aparte.

    `fabrica(puerto, baudios)` devuelve un objeto tipo serial.Serial; se puede
    cambiar por uno falso para probar sin hardware.
    """

    def __init__(self, fabrica=None, al_recibir=None):
        self._fabrica = fabrica or _abrir_serial_real
        self.al_recibir = al_recibir          # función(linea) llamada desde el hilo lector
        self._serial = None
        self._hilo = None
        self._activo = False
        self._candado = threading.Lock()

    @property
    def conectado(self):
        return self._serial is not None

    def abrir(self, puerto, baudios=BAUDIOS):
        if self.conectado:
            self.cerrar()
        if not puerto:
            raise ErrorPuerto("Elige un puerto")
        self._serial = self._fabrica(puerto, baudios)
        self._activo = True
        self._hilo = threading.Thread(target=self._leer, daemon=True)
        self._hilo.start()

    def cerrar(self):
        self._activo = False
        s, self._serial = self._serial, None
        if s is not None:
            try:
                s.close()
            except Exception:
                pass
        if self._hilo is not None and self._hilo is not threading.current_thread():
            self._hilo.join(timeout=1.0)
        self._hilo = None

    def enviar(self, linea):
        if not self.conectado:
            raise ErrorPuerto("No hay conexión con el robot")
        try:
            with self._candado:
                self._serial.write((linea + "\n").encode("ascii"))
        except Exception as e:
            raise ErrorPuerto(f"Error al enviar: {e}") from None

    def mover(self, q, calibracion, ms):
        """Envía el movimiento y devuelve la línea enviada."""
        linea = comando_mover(a_servo(q, calibracion), ms)
        self.enviar(linea)
        return linea

    def ping(self):
        self.enviar("P")

    def parar(self):
        self.enviar("S")

    def _leer(self):
        while self._activo:
            s = self._serial
            if s is None:
                break
            try:
                datos = s.readline()
            except Exception:
                break
            if datos:
                texto = datos.decode("ascii", errors="replace").strip()
                if texto and self.al_recibir:
                    self.al_recibir(texto)
