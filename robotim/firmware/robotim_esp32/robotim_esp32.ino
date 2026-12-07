// Robotim — firmware del ESP32 para el brazo de 6 GDL (7 servos: θ2 usa dos).
//
// Librería necesaria (Gestor de bibliotecas de Arduino IDE):  "ESP32Servo"
// Placa: "ESP32 Dev Module".   Monitor serie: 115200 baudios.
//
// Protocolo (una orden por línea, terminada en \n):
//   M a1 a2 a3 a4 a5 a6 ms   mover a esos ángulos DE SERVO en `ms` milisegundos
//                            a2 = servo IZQUIERDO del hombro; el DERECHO lo calcula este
//                            firmware en espejo (180 - a2), porque está montado al revés.
//   S                        parar donde esté (paro)
//   P                        ping  → responde  PONG robotim
// Respuestas:  OK (terminó el movimiento) | ERR <mensaje>
//
// Mapa físico (coincide con la calibración de fábrica del programa de Python):
//   Servo 1  base        0..180°   90° = θ1 0°
//   Servo 2L hombro izq. 0..180°   0° = brazo hacia atrás          (θ2 = 90° − servo)
//   Servo 2R hombro der. 0..180°   0° = brazo hacia adelante  (= 180° − servo 2L)
//   Servo 3  codo        0..115°   0° = antebrazo arriba, 115° = tope hacia abajo (θ3 = 90° − servo)
//   Servo 4  muñeca      0..180°   90° = θ4 0°
//   Servo 5  muñeca      0..180°   90° = θ5 0°
//   Servo 6  gripper     0..90°    0° = θ6 0°  (tope físico en 90°)
//
// ¡ANTES DE USAR!
//  1) Cambia PINES por los pines donde conectaste cada servo (no uses GPIO 0, 2, 12, 15:
//     son de arranque del ESP32 y pueden impedir que encienda).
//  2) Alimenta los servos con una fuente aparte de 5–6 V con corriente suficiente (los de
//     hombro y codo cargados pueden pedir 2–3 A cada uno). NO uses el 5 V del ESP32.
//     Une el GND de la fuente con el GND del ESP32.
//  3) Al encender, los servos saltan a INICIO (90,90,90,90,90,0). Enciende con el brazo ya
//     cerca de esa posición o con la mano cerca de la fuente para cortarla.
//  4) Prueba primero con UN servo, sin carga, y con rangos reducidos (SERVO_MIN/MAX).
//  5) Si el servo derecho del hombro no queda alineado con el izquierdo, ajusta TRIM_2R
//     en pasos de 1–2° hasta que ninguno "luche" contra el otro (se oye un zumbido y se calientan).

#include <ESP32Servo.h>

// Orden: 0=base, 1=hombro izq., 2=codo, 3=muñeca A, 4=muñeca B, 5=gripper, 6=hombro der.
const int PINES[7] = {13, 14, 27, 26, 25, 33, 32};   // <-- CAMBIA ESTOS PINES
const int US_MIN = 500;                              // pulso para 0°   (ajusta según tu servo)
const int US_MAX = 2400;                             // pulso para 180° (ajusta según tu servo)

const float SERVO_MIN[6] = {0, 0,   0,   0,   0,   0};
const float SERVO_MAX[6] = {180, 180, 115, 180, 180, 90};   // límites físicos de cada articulación
const float INICIO[6]    = {90, 90, 90, 90, 90, 0};
const float TRIM_2R = 0.0f;                          // corrección del servo derecho del hombro (°)

Servo servos[7];
float actual[6], inicio[6], destino[6];
unsigned long t0 = 0, duracion = 0;
bool moviendo = false;
String linea = "";

int aMicros(float grados) {
  grados = constrain(grados, 0.0f, 180.0f);
  return US_MIN + (int)((US_MAX - US_MIN) * grados / 180.0f);
}

void escribirServos(const float a[6]) {
  for (int i = 0; i < 6; i++) servos[i].writeMicroseconds(aMicros(a[i]));
  // Hombro derecho: espejo del izquierdo (0° derecho = adelante, 0° izquierdo = atrás)
  servos[6].writeMicroseconds(aMicros(180.0f - a[1] + TRIM_2R));
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 6; i++) actual[i] = INICIO[i];
  for (int i = 0; i < 7; i++) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(PINES[i], US_MIN, US_MAX);
  }
  escribirServos(actual);
}

void procesar(String l) {
  l.trim();
  if (l.length() == 0) return;

  if (l == "P") {
    Serial.println("PONG robotim");
  } else if (l == "S") {
    moviendo = false;                 // se queda donde esté ahora mismo
    Serial.println("OK");
  } else if (l.charAt(0) == 'M') {
    float a[6];
    unsigned long ms = 0;
    int n = sscanf(l.c_str() + 1, "%f %f %f %f %f %f %lu",
                   &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &ms);
    if (n < 6) {
      Serial.println("ERR formato (M a1 a2 a3 a4 a5 a6 ms)");
      return;
    }
    for (int i = 0; i < 6; i++) {
      inicio[i] = actual[i];          // parte de donde esté ahora (también si ya se movía)
      destino[i] = constrain(a[i], SERVO_MIN[i], SERVO_MAX[i]);
    }
    t0 = millis();
    duracion = ms;
    moviendo = true;
  } else {
    Serial.println("ERR comando desconocido");
  }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      procesar(linea);
      linea = "";
    } else if (c != '\r') {
      if (linea.length() < 120) linea += c;
    }
  }

  if (moviendo) {
    float f = (duracion == 0) ? 1.0f : (float)(millis() - t0) / (float)duracion;
    if (f > 1.0f) f = 1.0f;
    float s = f * f * (3.0f - 2.0f * f);           // arranque y llegada suaves
    for (int i = 0; i < 6; i++) actual[i] = inicio[i] + (destino[i] - inicio[i]) * s;
    escribirServos(actual);
    if (f >= 1.0f) {
      moviendo = false;
      Serial.println("OK");
    }
  }
  delay(5);
}
