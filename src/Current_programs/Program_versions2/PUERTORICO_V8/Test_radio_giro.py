"""
TEST_GIRO_TOPE.PY - Medida del radio de giro con la direccion a tope.

Ponemos el robot en el tapete, ejecutamos el programa desde VSCode y
esperamos (LEDs parpadeando). Cada pulsacion del boton amarillo pasa a la
fase siguiente:
  1. pulsacion: direccion a tope a la IZQUIERDA y avanzamos a velocidad media
  2. pulsacion: paramos (direccion recta)
  3. pulsacion: direccion a tope a la DERECHA y avanzamos a velocidad media
  4. pulsacion: paramos y terminamos
Mientras gira, marcamos la huella de la rueda trasera interior (o de la
exterior) para medir el diametro del circulo.

Velocidad media = Avanza_crucero (3892), la misma de los esquives.
No usamos hardware.py: solo los servos y el boton, con los mismos valores.
Paramos tambien con Ctrl+C.
"""
from machine import Pin, PWM
import time

# Mismos valores que hardware.py
traccion = PWM(Pin(13))
direccion = PWM(Pin(20))
camara = PWM(Pin(21))
for servo in (traccion, direccion, camara):
    servo.freq(50)
traccion.duty_u16(4900)    # Para
direccion.duty_u16(5300)   # Recto
camara.duty_u16(4675)      # Cam_Centro

boton = Pin(2, Pin.IN, Pin.PULL_DOWN)
ledV = Pin(10, Pin.OUT)
ledR = Pin(22, Pin.OUT)


def esperar_pulsacion(parpadeo):
    """Esperamos a que se pulse el boton y a que se suelte. Con parpadeo,
    los LEDs alternan mientras esperamos (como en main.py)."""
    encendido = False
    while boton.value() == 0:
        if parpadeo:
            encendido = not encendido
            ledR.value(1 if encendido else 0)
            ledV.value(0 if encendido else 1)
        time.sleep_ms(100)
    time.sleep_ms(50)          # rebote al pulsar
    while boton.value() == 1:
        time.sleep_ms(20)
    time.sleep_ms(50)          # rebote al soltar
    ledR.value(0)
    ledV.value(0)


def girar(pulso_direccion, nombre):
    """Ponemos la direccion a tope, avanzamos a velocidad media hasta la
    siguiente pulsacion y paramos. Devolvemos los segundos que ha girado."""
    print("Girando a tope a la {}. Pulsa el boton para parar.".format(nombre))
    direccion.duty_u16(pulso_direccion)
    time.sleep_ms(300)                 # dejamos que la direccion llegue al tope antes de arrancar
    traccion.duty_u16(3892)            # Avanza_crucero
    ledV.value(1)
    t0 = time.ticks_ms()
    esperar_pulsacion(False)
    segundos = time.ticks_diff(time.ticks_ms(), t0) / 1000
    traccion.duty_u16(4900)            # Para
    time.sleep_ms(300)
    direccion.duty_u16(5300)           # Recto
    ledV.value(0)
    print("Parado. Ha girado {:.1f} s a la {}.".format(segundos, nombre))


try:
    time.sleep_ms(1000)                # el variador arranca viendo Para
    print("Listo. Pulsa el boton amarillo para girar a la IZQUIERDA.")
    esperar_pulsacion(True)
    girar(6490, "IZQUIERDA")           # Izda

    print("Pulsa el boton para girar a la DERECHA.")
    esperar_pulsacion(True)
    girar(4200, "DERECHA")             # Dcha

    print("Fin de la prueba.")
except KeyboardInterrupt:
    print("Interrumpido")
finally:
    traccion.duty_u16(4900)            # Para
    direccion.duty_u16(5300)           # Recto
    ledR.value(0)
    ledV.value(0)
    #Resultados del test:Redio de giro a izquierda: 85mm. Radio de giro a derecha:145mm.
    