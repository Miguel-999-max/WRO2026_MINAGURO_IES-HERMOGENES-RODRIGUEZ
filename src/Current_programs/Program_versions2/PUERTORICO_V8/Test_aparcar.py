"""
TEST_APARCAR.PY - Probamos el aparcamiento de la Mision 3 sin dar las 3
vueltas.

Colocamos el robot en la calle 0 como queda al terminar la fase final de M3:
paralelo a la calle, mirando hacia la pared de la calle 1 (sentido de la
marcha en M3), a unos 165 cm de ella y a la distancia de la pared exterior a
la que suele parar. Al pulsar el boton amarillo:
  - tomamos el rumbo de ese instante como el de la calle 0 (como hace main.py
    al arrancar) y calculamos el de las otras calles (M3, CW),
  - llamamos a aparcar(rumbo de la calle 3), igual que mision3_cw.py.
Necesitamos el huskylens2.py nuevo y el funciones_comunes2.py de V8.
Paramos con Ctrl+C.
"""
import time
import hardware
from funciones_comunes import medir_rumbos_calles
from funciones_comunes2 import aparcar

hardware.servoTraccion.duty_u16(hardware.Para)
hardware.servoDireccion.duty_u16(hardware.Recto)
hardware.SERVOcam.duty_u16(hardware.Cam_Centro)

print("Colocamos el robot en la calle 0 (a unos 165 cm de la pared de la calle 1) y pulsamos el boton")
while hardware.pinBoton.value() == 0:
    hardware.ledR.value(1)
    hardware.ledV.value(0)
    time.sleep_ms(100)
    hardware.ledR.value(0)
    hardware.ledV.value(1)
    time.sleep_ms(100)
hardware.ledR.value(0)
hardware.ledV.value(0)
time.sleep_ms(500)  # soltamos el boton y retiramos la mano

hardware.t_arranque_ms = time.ticks_ms()  # para la salvaguarda de tiempo: aqui empieza en 0
medir_rumbos_calles(hardware.GIRO_POR_ESQUINA_DEG)  # M3 (CW): rumbo de la calle 0 = el de ahora
try:
    aparcar(hardware.rumbo_calle[3])
except KeyboardInterrupt:
    print("Interrumpido")
finally:
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
print("Fin de la prueba")