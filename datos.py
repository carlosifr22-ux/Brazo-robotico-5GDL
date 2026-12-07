"""Robotim — puntos, secuencias y calibración, guardados en un archivo JSON."""
import json
import math
import os
import tempfile
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

VERSION = 1
NUM_ARTICULACIONES = 6


def _validar_q(q, donde="q"):
    if not isinstance(q, (list, tuple)) or len(q) != NUM_ARTICULACIONES:
        raise ValueError(f"{donde}: se esperaban {NUM_ARTICULACIONES} ángulos")
    try:
        valores = [float(v) for v in q]
    except (TypeError, ValueError):
        raise ValueError(f"{donde}: hay un ángulo que no es número") from None
    if not all(math.isfinite(v) for v in valores):
        raise ValueError(f"{donde}: hay un ángulo infinito o no válido")
    return valores


# Valores de FÁBRICA del brazo real (servo = offset + (−1 si invertido, +1 si no)·θ):
#   θ1  servo 0..180,  90° físicos = θ 0°
#   θ2  servo izquierdo (el ESP32 pone el derecho en espejo: 180° − izquierdo), 0..180
#   θ3  servo 0° = antebrazo arriba del todo, 115° = tope hacia abajo
#   θ4, θ5  normales (90° = 0°)
#   θ6  gripper: servo 0..90°, θ = servo
OFFSET_FABRICA = [90.0, 90.0, 90.0, 90.0, 90.0, 0.0]
INVERTIDO_FABRICA = [False, True, True, False, False, False]
SERVO_FABRICA = [(0.0, 180.0), (0.0, 180.0), (0.0, 115.0),
                 (0.0, 180.0), (0.0, 180.0), (0.0, 90.0)]


def _limites_fabrica():
    """θ permitido = lo que cada servo puede recorrer, convertido a θ (máximo ±90°, salvo el gripper)."""
    lims = []
    for i, (off, inv, (smin, smax)) in enumerate(zip(OFFSET_FABRICA, INVERTIDO_FABRICA, SERVO_FABRICA)):
        a, b = sorted(((smin - off) * (-1 if inv else 1), (smax - off) * (-1 if inv else 1)))
        lims.append((a, b) if i == 5 else (max(a, -90.0), min(b, 90.0)))
    return lims


@dataclass
class Calibracion:
    """servo = offset + (−1 si invertido, +1 si no)·q   y luego se recorta a servo_lim."""
    offset: List[float] = field(default_factory=lambda: list(OFFSET_FABRICA))
    invertido: List[bool] = field(default_factory=lambda: list(INVERTIDO_FABRICA))
    limites: List[Tuple[float, float]] = field(default_factory=_limites_fabrica)
    servo_lim: List[Tuple[float, float]] = field(default_factory=lambda: list(SERVO_FABRICA))
    puerto: str = ""
    baudios: int = 115200

    def validar(self):
        _validar_q(self.offset, "offset")
        if len(self.invertido) != NUM_ARTICULACIONES:
            raise ValueError("invertido: se esperaban 6 valores")
        if len(self.limites) != NUM_ARTICULACIONES:
            raise ValueError("límites: se esperaban 6 pares")
        for i, (lo, hi) in enumerate(self.limites, start=1):
            if lo > hi:
                raise ValueError(f"q{i}: el mínimo ({lo}) es mayor que el máximo ({hi})")
        if len(self.servo_lim) != NUM_ARTICULACIONES:
            raise ValueError("servo_lim: se esperaban 6 pares")
        for i, (lo, hi) in enumerate(self.servo_lim, start=1):
            if not 0 <= lo <= hi <= 180:
                raise ValueError(f"servo {i}: el rango debe cumplir 0 ≤ mín ≤ máx ≤ 180")
        if self.baudios <= 0:
            raise ValueError("baudios debe ser positivo")

    def a_dict(self):
        return {"offset": list(self.offset), "invertido": list(self.invertido),
                "limites": [list(p) for p in self.limites],
                "servo_lim": [list(p) for p in self.servo_lim],
                "puerto": self.puerto, "baudios": self.baudios}

    @staticmethod
    def de_dict(d):
        c = Calibracion()
        if "offset" in d:
            c.offset = _validar_q(d["offset"], "offset")
        if "invertido" in d:
            c.invertido = [bool(v) for v in d["invertido"]]
        if "limites" in d:
            c.limites = [(float(a), float(b)) for a, b in d["limites"]]
        if "servo_lim" in d:
            c.servo_lim = [(float(a), float(b)) for a, b in d["servo_lim"]]
        c.puerto = str(d.get("puerto", ""))
        c.baudios = int(d.get("baudios", 115200))
        c.validar()
        return c

    def dentro_de_limites(self, q):
        return all(lo - 1e-9 <= v <= hi + 1e-9 for v, (lo, hi) in zip(q, self.limites))


@dataclass
class Punto:
    nombre: str
    q: List[float]


@dataclass
class Paso:
    q: List[float]
    ms: int = 1000        # tiempo que tarda en llegar a este paso
    pausa: int = 0        # espera en este paso antes de seguir
    etiqueta: str = ""


@dataclass
class Proyecto:
    calibracion: Calibracion = field(default_factory=Calibracion)
    puntos: Dict[str, Punto] = field(default_factory=dict)
    secuencias: Dict[str, List[Paso]] = field(default_factory=dict)

    # ---- puntos ----
    def guardar_punto(self, nombre, q):
        nombre = nombre.strip()
        if not nombre:
            raise ValueError("El punto necesita un nombre")
        self.puntos[nombre] = Punto(nombre, _validar_q(q, f"punto '{nombre}'"))

    def renombrar_punto(self, viejo, nuevo):
        nuevo = nuevo.strip()
        if not nuevo:
            raise ValueError("El nombre no puede estar vacío")
        if viejo not in self.puntos:
            raise KeyError(viejo)
        if nuevo != viejo and nuevo in self.puntos:
            raise ValueError(f"Ya existe un punto llamado '{nuevo}'")
        p = self.puntos.pop(viejo)
        p.nombre = nuevo
        self.puntos[nuevo] = p      # el orden cambia: va al final

    # ---- secuencias ----
    def nueva_secuencia(self, nombre):
        nombre = nombre.strip()
        if not nombre:
            raise ValueError("La secuencia necesita un nombre")
        if nombre in self.secuencias:
            raise ValueError(f"Ya existe una secuencia llamada '{nombre}'")
        self.secuencias[nombre] = []

    def agregar_paso(self, secuencia, q, ms=1000, pausa=0, etiqueta=""):
        if secuencia not in self.secuencias:
            raise KeyError(secuencia)
        if ms < 0 or pausa < 0:
            raise ValueError("Los tiempos no pueden ser negativos")
        self.secuencias[secuencia].append(
            Paso(_validar_q(q, "paso"), int(ms), int(pausa), etiqueta))

    # ---- archivo ----
    def a_dict(self):
        return {"version": VERSION, "calibracion": self.calibracion.a_dict(),
                "puntos": [{"nombre": p.nombre, "q": p.q} for p in self.puntos.values()],
                "secuencias": {n: [{"q": s.q, "ms": s.ms, "pausa": s.pausa, "etiqueta": s.etiqueta}
                                   for s in pasos] for n, pasos in self.secuencias.items()}}

    @staticmethod
    def de_dict(d):
        if not isinstance(d, dict):
            raise ValueError("El archivo no tiene el formato de Robotim")
        if d.get("version", VERSION) > VERSION:
            raise ValueError("El archivo es de una versión más nueva de Robotim")
        p = Proyecto(calibracion=Calibracion.de_dict(d.get("calibracion", {})))
        for item in d.get("puntos", []):
            p.guardar_punto(item["nombre"], item["q"])
        for nombre, pasos in d.get("secuencias", {}).items():
            p.nueva_secuencia(nombre)
            for s in pasos:
                p.agregar_paso(nombre, s["q"], s.get("ms", 1000), s.get("pausa", 0),
                               s.get("etiqueta", ""))
        return p

    def guardar(self, ruta):
        """Escritura atómica: si algo falla a la mitad, el archivo anterior queda intacto."""
        carpeta = os.path.dirname(os.path.abspath(ruta))
        os.makedirs(carpeta, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=carpeta, suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(self.a_dict(), f, indent=2, ensure_ascii=False)
            os.replace(tmp, ruta)
        except BaseException:
            if os.path.exists(tmp):
                os.remove(tmp)
            raise

    @staticmethod
    def cargar(ruta):
        try:
            with open(ruta, encoding="utf-8") as f:
                return Proyecto.de_dict(json.load(f))
        except json.JSONDecodeError as e:
            raise ValueError(f"El archivo no es un JSON válido: {e}") from None
        except KeyError as e:
            raise ValueError(f"Falta un dato en el archivo: {e}") from None
