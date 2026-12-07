"""
TEST_VISTA_APARCAMIENTO.PY - Que ve el robot del aparcamiento antes de entrar.

Con el robot QUIETO, mirando de frente a la pared exterior en el
aparcamiento (perpendicular a ella), imprimimos cada segundo:
  - el TFmini frontal (distancia a la pared negra; va en el servo de la
    camara, que dejamos al centro),
  - los dos TFmini laterales,
  - el rumbo de la brujula,
  - las paredes magenta que ve la Huskylens 2 (id 3): x, y, w, h, la base
    (y_center + h/2) y sus bordes izquierdo y derecho en la imagen
    (x - w/2 y x + w/2). La imagen mide 640 px de ancho; el centro es 320.

Con eso decidimos como guiarnos por las paredes magenta en la aproximacion.
Necesitamos el huskylens2.py nuevo (get_blocks con ids=...).
No movemos el robot: traccion parada, direccion recta, foco apagado.
Paramos con Ctrl+C.
"""
import time
import hardware

hardware.servoTraccion.duty_u16(hardware.Para)
hardware.servoDireccion.duty_u16(hardware.Recto)
hardware.SERVOcam.duty_u16(hardware.Cam_Centro)


def frontal_medio():
    """Media de las lecturas validas del TFmini frontal durante 100 ms, en
    cm, o None si no hay ninguna."""
    lecturas = []
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 100:
        d = hardware.tfmini_frontal.leer(350)
        if d is not None:
            lecturas.append(d)
        time.sleep_ms(10)
    return sum(lecturas) / len(lecturas) if lecturas else None


def texto_cm(d):
    return "{:.1f} cm".format(d) if d is not None else "sin lectura"


time.sleep_ms(500)  # la camara llega al centro
try:
    while True:
        frente = frontal_medio()
        izq = hardware.tfmini_izquierdo.leer(350)
        der = hardware.tfmini_derecho.leer(350)
        rumbo = "{:.1f}".format(hardware.mag.heading()) if hardware.mag is not None else "sin brujula"
        print("FRONTAL = {}   LAT IZQ = {}   LAT DER = {}   BRUJULA = {}".format(
            texto_cm(frente), texto_cm(izq), texto_cm(der), rumbo))
        magentas = hardware.husky.get_blocks(ids=(3,))
        if not magentas:
            print("  MAGENTA: ninguna")
        for b in sorted(magentas, key=lambda b: b.x_center):
            print("  MAGENTA x={:3d} y={:3d} w={:3d} h={:3d} base={:3d}  bordes {:3d}..{:3d}".format(
                b.x_center, b.y_center, b.width, b.height, b.y_center + b.height // 2,
                b.x_center - b.width // 2, b.x_center + b.width // 2))
        print("-")
        time.sleep_ms(900)  # con los 100 ms del frontal, una lectura por segundo
except KeyboardInterrupt:
    pass

hardware.servoTraccion.duty_u16(hardware.Para)
print("Fin de la prueba")
