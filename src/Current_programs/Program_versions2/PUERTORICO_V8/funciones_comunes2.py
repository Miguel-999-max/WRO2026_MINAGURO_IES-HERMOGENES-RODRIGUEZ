"""
FUNCIONES_COMUNES2.PY - Maniobra de esquive: esquivar_pilar(), y la
recolocacion marcha atras que usamos cuando llegamos demasiado cerca de un
pilar (o de lado). Tambien la salida, el final y el aparcamiento de las
Misiones 3 y 4.
Tercera parte del troceo de funciones_comunes.py (ver ese archivo para el
resto de piezas). Usa "import hardware" y accede a pines/constantes con
hardware.X
"""
import time
import math
import hardware
from funciones_comunes import pulso_barrido, leer_tfmini, diferencia_angular, _comprobar_lineas, _obtener_bloques, _bloque_seguido, leer_lateral_izquierdo_cm, leer_lateral_derecho_cm

def _recolocar_ante_pilar(color_id):
    """Nos recolocamos cuando hemos llegado demasiado cerca de un pilar (o de
    lado), antes de esquivarlo, sin volver a escanear:
      a. Camara al centro y fija: asi el error en pixeles del pilar mide
         directamente lo desalineado que esta el chasis.
      b. Marcha atras lenta con las ruedas giradas hacia el lado CONTRARIO al
         pilar, en proporcion al error (a tope con el pilar en el borde de la
         imagen), hasta que el pilar queda a menos de 40 px del centro. Marcha
         atras, con el pilar a la derecha y las ruedas a la izquierda, el morro
         gira a la derecha: hacia el pilar. Como la camara no se mueve, el giro
         se para solo en cuanto el pilar esta centrado.
      c. Marcha atras recta hasta que el TFmini (que ya apunta al pilar) mide
         17 cm o mas. Si ya estamos a esa distancia, nos lo saltamos.
    Topes de seguridad (no tenemos sensor trasero): 800 ms para el paso b y
    600 ms para el paso c; en el paso b cortamos tambien si perdemos el pilar
    5 veces seguidas. Pase lo que pase, despues esquivamos.
    Todo el retroceso va con hardware.marcha_atras = True: las lineas que
    crucemos se cuentan en negativo."""
    hardware.SERVOcam.duty_u16(pulso_barrido(0))
    hardware.servoTraccion.duty_u16(hardware.Para)
    time.sleep_ms(200)  # la camara llega al centro y la imagen se estabiliza

    hardware.marcha_atras = True

    # --- b. Centrar el pilar girando marcha atras ---
    hardware.servoTraccion.duty_u16(hardware.Retrocede_lento)
    x_previo = None
    fallos_seguidos = 0
    error_px = None
    motivo = 'tiempo agotado'
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 800:  # AJUSTAR EN PISTA: tope del paso b
        bloques = _obtener_bloques()
        objetivo = _bloque_seguido(bloques, x_previo, color_id) if len(bloques) > 0 else None  # solo nuestro pilar
        if objetivo is not None:
            fallos_seguidos = 0
            x_previo = objetivo.x_center
            error_px = objetivo.x_center - hardware.FRAME_CENTRO_X
            if abs(error_px) <= 40:  # AJUSTAR EN PISTA: tolerancia de centrado en px
                motivo = 'pilar centrado'
                break
            # Pilar a la derecha (error > 0) -> ruedas a la izquierda (pulso mayor que Recto)
            pulso_dir = hardware.Recto + error_px * 6  # AJUSTAR EN PISTA: a tope con ~200 px de error
            pulso_dir = int(max(hardware.Dcha, min(pulso_dir, hardware.Izda)))
            hardware.servoDireccion.duty_u16(pulso_dir)
        else:
            fallos_seguidos += 1
            if fallos_seguidos >= 5:
                motivo = 'pilar perdido'
                break
        _comprobar_lineas()
        time.sleep_ms(10)
    t_b = time.ticks_diff(time.ticks_ms(), t0)

    # --- c. Retroceso recto hasta 17 cm ---
    hardware.servoDireccion.duty_u16(hardware.Recto)
    distancia = leer_tfmini()
    t0 = time.ticks_ms()
    while (distancia is None or distancia < 17) and time.ticks_diff(time.ticks_ms(), t0) < 600:  # AJUSTAR EN PISTA: 17 cm y tope del paso c
        _comprobar_lineas()
        time.sleep_ms(10)
        distancia = leer_tfmini()
    t_c = time.ticks_diff(time.ticks_ms(), t0)

    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.marcha_atras = False
    print(f"RECOLOCAR: paso b fin por {motivo} en {t_b} ms (err={error_px}px), "
          f"paso c {t_c} ms, distancia={distancia}")


def _terminar_maniobra():
    """Dejamos el robot parado y recto, los LED apagados y el foco a tope
    (volvemos a escanear)."""
    hardware.servoDireccion.duty_u16(hardware.Recto)
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.ledR.value(0)
    hardware.ledV.value(0)
    hardware.foco_brillo(1.0)


def esquivar_pilar(color_id, alineado=True, fase2=True, rumbo_fase2=None):
    """Maniobra de evasion segun el color del pilar (regla oficial WRO 2026):
    ROJO (id=1)  -> mantener el lado DERECHO del carril -> esquivar por la derecha.
    VERDE (id=2) -> mantener el lado IZQUIERDO del carril -> esquivar por la izquierda.

    DEMASIADO CERCA O SIN ENCARAR: si al empezar el TFmini mide
    DISTANCIA_RETROCESO_TRIGGER_CM o menos (o no da lectura), o si
    aproximarse_a_pilar nos dice que hemos llegado sin el chasis encarado al
    pilar (alineado=False), antes de esquivar nos recolocamos marcha atras
    (_recolocar_ante_pilar): centramos el pilar en la imagen girando hacia
    atras y retrocedemos recto hasta 17 cm. Despues esquivamos directamente,
    sin volver a escanear. Una vez empezado el giro (Fases 1 y 2) ya no
    vigilamos la distancia: el giro se completa siempre.

    Las dos fases del esquive se deciden con la BRUJULA, no con el pilar:
    FASE 1: giramos hacia el lado de evasion (a tope) hasta que el rumbo ha
    cambiado ANGULO_GIRO_ESQUIVE grados en el sentido esperado (rojo: rumbo
    aumenta / derecha; verde: rumbo disminuye / izquierda).
    FASE 2: giramos hacia el lado contrario (a tope) hasta recuperar el rumbo
    inicial, quedando otra vez paralelos a la calle pero ya al otro lado del
    pilar. Con fase2=False nos la saltamos (y su tramo recto final): tras el
    tramo recto entre fases terminamos y navegar_calle_por_rumbo() recupera el
    rumbo de la calle mientras busca el siguiente pilar. Lo usamos con el
    color que se esquiva por el lado hacia el que gira el circuito (rojo en
    Mision 3, verde en Mision 4): asi quedamos ya orientados hacia la esquina.

    rumbo_fase2: si lo damos, la Fase 2 no vuelve al rumbo inicial sino que
    gira hasta este rumbo (por ejemplo el de la calle 0, para quedar
    paralelos a ella al salir en M4 o al terminar en la fase final).

    Devolvemos siempre (None, None): el llamador hace una busqueda normal
    para el siguiente pilar."""

    lado_evasion = hardware.Dcha if color_id == 1 else hardware.Izda
    lado_contrario = hardware.Izda if color_id == 1 else hardware.Dcha
    signo_giro = 1 if color_id == 1 else -1  # rojo: rumbo aumenta (CW). verde: rumbo disminuye (CCW)

    if color_id == 1:  # ROJO
        hardware.ledR.value(1)
        hardware.ledV.value(0)
    else:  # VERDE (o cualquier otro id, por seguridad)
        hardware.ledV.value(1)
        hardware.ledR.value(0)

    # Mientras esquivamos, el foco va apagado (vuelve a tope al terminar).
    hardware.foco_apagar()

    # No vaciamos el bufer de la UART0: el TFmini frontal emite en continuo y
    # el driver ya se queda con la ultima trama recibida.
    time.sleep_ms(10)
    distancia_actual = leer_tfmini()
    print(f"ESQUIVAR_PILAR: id={color_id} distancia_inicial={distancia_actual} alineado={alineado}")

    # === DEMASIADO CERCA: nos recolocamos marcha atras y esquivamos ===
    # None (o 0) cuenta como demasiado cerca: por debajo de unos 10 cm el
    # TFmini-S no da una lectura fiable.
    if distancia_actual is None or distancia_actual <= hardware.DISTANCIA_RETROCESO_TRIGGER_CM or not alineado:
        print(f"ESQUIVAR_PILAR: demasiado cerca ({distancia_actual}cm) o sin encarar "
              f"(alineado={alineado}) -> nos recolocamos marcha atras")
        _recolocar_ante_pilar(color_id)

    # Camara al frente: las dos fases se deciden solo con la brujula.
    hardware.SERVOcam.duty_u16(pulso_barrido(0))

    # === FASE 1: giramos hacia lado_evasion hasta sumar/restar ANGULO_GIRO_ESQUIVE ===
    rumbo_inicial = hardware.mag.heading()
    hardware.servoDireccion.duty_u16(lado_evasion)
    hardware.servoTraccion.duty_u16(hardware.Avanza_crucero)

    while True:
        rumbo_actual = hardware.mag.heading()
        cambio = diferencia_angular(rumbo_actual, rumbo_inicial)

        if cambio * signo_giro >= hardware.ANGULO_GIRO_ESQUIVE:
            print(f"ESQUIVAR_PILAR Fase1: giro completado ({cambio:.1f} grados)")
            break

        _comprobar_lineas()
        time.sleep_ms(20)

    # === TRAMO RECTO entre Fase 1 y Fase 2 ===
    hardware.servoDireccion.duty_u16(hardware.Recto)
    hardware.servoTraccion.duty_u16(hardware.Avanza_crucero)

    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < hardware.TIEMPO_RECTO_ENTRE_FASES_MS:
        _comprobar_lineas()
        time.sleep_ms(20)

    if not fase2:
        _terminar_maniobra()
        print("ESQUIVAR_PILAR: maniobra completada sin Fase 2")
        return None, None

    # === FASE 2: giramos hacia lado_contrario hasta recuperar el rumbo inicial
    # (o hasta rumbo_fase2, si nos lo han dado) ===
    rumbo_objetivo_fase2 = rumbo_inicial if rumbo_fase2 is None else rumbo_fase2
    hardware.servoDireccion.duty_u16(lado_contrario)
    hardware.servoTraccion.duty_u16(hardware.Avanza_crucero)

    while True:
        rumbo_actual = hardware.mag.heading()
        cambio = diferencia_angular(rumbo_actual, rumbo_objetivo_fase2)

        if cambio * signo_giro <= 0:
            print(f"ESQUIVAR_PILAR Fase2: rumbo recuperado ({cambio:.1f} grados)")
            break

        _comprobar_lineas()
        time.sleep_ms(20)

    # === TRAMO RECTO tras Fase 2 ===
    hardware.servoDireccion.duty_u16(hardware.Recto)
    hardware.servoTraccion.duty_u16(hardware.Avanza_crucero)

    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < hardware.TIEMPO_RECTO_TRAS_FASE2_MS:
        _comprobar_lineas()
        time.sleep_ms(20)

    _terminar_maniobra()
    print("ESQUIVAR_PILAR: maniobra completada")
    return None, None


# ==========================================
# SALIDA Y FINAL DE LAS MISIONES 3 Y 4
# ==========================================
def bloques_tras_mover():
    """Bloques de la Huskylens despues de mover la camara (con el robot
    parado). La primera lectura puede traer todavia una imagen de ANTES del
    movimiento (la Huskylens va con retraso) y nos haria creer que un pilar
    esta en otra direccion: la tiramos y nos quedamos con la siguiente."""
    _obtener_bloques()
    time.sleep_ms(50)
    return _obtener_bloques()


def mover_camara(destino, actual):
    """Movemos la camara (robot parado) y esperamos segun lo que tiene que
    girar el servo, para que la imagen siguiente sea ya la de la posicion
    nueva. Devolvemos el angulo al que la hemos dejado."""
    hardware.SERVOcam.duty_u16(pulso_barrido(destino))
    time.sleep_ms(200 + 3 * int(abs(destino - actual)))  # AJUSTAR EN PISTA
    return destino


def centrar_pilar(cam, bloque, intentos=4):
    """Con el robot parado, movemos la camara poco a poco hasta tener el
    bloque en el centro de la imagen. Devolvemos (angulo de la camara,
    bloque, error en px) al terminar; si el bloque desaparece, el ultimo que
    vimos."""
    for _ in range(intentos):
        error_px = bloque.x_center - hardware.FRAME_CENTRO_X
        if abs(error_px) <= 20:
            break
        nuevo_cam = max(hardware.ANGULO_SERVO_MIN, min(cam + error_px * hardware.PX_A_GRADOS_CAMARA, hardware.ANGULO_SERVO_MAX))
        if abs(nuevo_cam - cam) < 0.5:
            # En el tope del servo: no podemos girar mas. Releemos una vez por
            # si la imagen era de antes de que la camara llegase al tope.
            time.sleep_ms(150)
            mismos = [b for b in bloques_tras_mover() if b.id == bloque.id]
            if mismos:
                bloque = min(mismos, key=lambda b: abs(b.x_center - hardware.FRAME_CENTRO_X))
            break
        cam = nuevo_cam
        hardware.SERVOcam.duty_u16(pulso_barrido(cam))
        time.sleep_ms(200)
        mismos = [b for b in bloques_tras_mover() if b.id == bloque.id]
        if not mismos:
            break
        bloque = min(mismos, key=lambda b: abs(b.x_center - hardware.FRAME_CENTRO_X))
    return cam, bloque, bloque.x_center - hardware.FRAME_CENTRO_X


def escanear_calle_0(miradas):
    """Justo despues de desaparcar: que pilares hay en la calle 0. El robot se
    para siempre en el mismo sitio, mirando al muro interior, y en la calle
    de salida todos los pilares van en la fila interior: asientos a, b, c
    (a = el primero en el sentido de la marcha). Cada asiento se ve siempre
    en la misma direccion y a la misma distancia, distinta en M3 y en M4:
    las miradas las pasa cada mision (ver MIRADAS_CALLE_0 en mision3_cw.py y
    mision4_ccw.py), con el formato
        (asiento, camara, direccion min, max, distancia TFmini min, max, base min, max)
    Hacemos TRES miradas con el foco apagado. Si en
    una aparece un pilar cercano (base de 100 o mas), lo centramos moviendo
    un poco la camara y medimos su distancia con el TFmini: asi la direccion
    y la distancia son precisas aunque el robot haya quedado un poco
    distinto al desaparcar (por ejemplo, con las baterias mas bajas). Si no
    podemos centrarlo (el asiento a queda mas alla del tope del servo) o el
    TFmini no da lectura, usamos la BASE del bloque como medida de la
    distancia. Lo que sale mas lejos (pilares de otras calles, o vistos por
    encima del muro interior) lo ignoramos.
    Guardamos el resultado en hardware.pilares_calle0, por ejemplo
    {'a': 'R', 'b': None, 'c': 'V'}, para el aparcamiento."""
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    hardware.foco_apagar()  # de cerca y de frente, el reflejo del foco nos haria perder algun pilar
    time.sleep_ms(300)      # robot parado
    theta0 = diferencia_angular(hardware.mag.heading(), hardware.rumbo_calle[0])
    t0 = time.ticks_ms()
    print("========== ESCANEO CALLE 0 ==========")
    print(f"Rumbo del robot respecto a la calle 0 = {theta0:.1f} grados (positivo a la derecha)")

    resultado = {'a': None, 'b': None, 'c': None}
    direcciones = {}  # direccion (respecto al frente del robot) de cada pilar clasificado
    vistos = []     # direcciones de los pilares ya centrados (para no repetirlos)
    cam_actual = 0  # la camara viene del centro
    for asiento, cam_mirada, dir_min, dir_max, d_min, d_max, base_min, base_max in miradas:
        # Hasta 3 pilares por mirada. Antes de cada uno volvemos a la mirada y
        # pedimos una imagen NUEVA: si usaramos la lista de bloques de antes
        # de centrar el anterior, sus posiciones ya no corresponderian a donde
        # esta la camara y saldrian pilares fantasma.
        for _ in range(3):
            if resultado[asiento] is not None:
                break  # este asiento ya lo tenemos (quiza visto desde otra mirada)
            cam_actual = mover_camara(cam_mirada, cam_actual)
            candidato = None
            # Primero los mas cercanos (base mas abajo en la imagen). Ignoramos
            # los que asoman por el borde de la imagen (a mas de 260 px del
            # centro): su caja sale cortada, su direccion aproximada no es
            # fiable y casi siempre son pilares que ya hemos medido desde otra
            # mirada. Y un pilar a menos de 10 grados de uno ya medido es el
            # mismo.
            for b in sorted(bloques_tras_mover(), key=lambda b: -(b.y_center + b.height // 2)):
                base = b.y_center + b.height // 2
                direccion_aprox = cam_mirada + (b.x_center - hardware.FRAME_CENTRO_X) * hardware.PX_A_GRADOS_CAMARA
                if b.id in (1, 2) and base >= 100 and abs(b.x_center - hardware.FRAME_CENTRO_X) <= 260 \
                        and all(abs(direccion_aprox - v) > 10 for v in vistos):
                    candidato = b
                    break
            if candidato is None:
                break
            color = 'R' if candidato.id == 1 else 'V'
            cam, b, error_px = centrar_pilar(cam_mirada, candidato)
            cam_actual = cam
            base = b.y_center + b.height // 2
            direccion = cam + error_px * hardware.PX_A_GRADOS_CAMARA
            if any(abs(direccion - v) <= 10 for v in vistos):
                vistos.append(direccion)
                continue  # ya centrado, resulta ser uno que ya teniamos
            vistos.append(direccion)
            d = None
            if abs(error_px) <= 40:
                lecturas = [x for x in (leer_tfmini() for _ in range(5)) if x is not None]
                d = sum(lecturas) / len(lecturas) if lecturas else None
            # Lo comparamos con los TRES asientos, no solo con el de esta
            # mirada: si el robot ha quedado algo mas girado al desaparcar, un
            # pilar puede aparecer en la mirada de otro asiento
            if d is not None:
                medida = f"TFmini {d:.0f} cm"
            else:
                medida = f"base {base} (sin centrar o sin TFmini)"
            encontrado = None
            for (asiento_m, _c, dmin, dmax, dist_min, dist_max, bmin, bmax) in miradas:
                if resultado[asiento_m] is not None or not (dmin <= direccion <= dmax):
                    continue
                if (d is not None and dist_min <= d <= dist_max) or (d is None and bmin <= base <= bmax):
                    encontrado = asiento_m
                    break
            print(f"  mirada {asiento} (cam {cam_mirada}): {color} centrado en cam {cam:.1f} err={error_px}px "
                  f"direccion={direccion:.1f} {medida} -> {'ASIENTO ' + encontrado if encontrado else 'no es de la calle 0'}")
            if encontrado:
                resultado[encontrado] = color
                direcciones[encontrado] = direccion
    # Camara al centro y esperamos a que llegue (viene de 90 grados) antes de
    # seguir: si no, el primer vistazo de la mision recibe una imagen de
    # cuando la camara miraba al asiento a y cree tener un pilar delante
    hardware.SERVOcam.duty_u16(hardware.Cam_Centro)
    time.sleep_ms(200 + 3 * int(abs(cam_actual)))
    bloques_tras_mover()  # tiramos la imagen vieja
    hardware.pilares_calle0 = resultado
    hardware.direcciones_calle0 = direcciones
    hardware.foco_brillo(1.0)  # volvemos a buscar con el foco a tope
    print(f"PILARES CALLE 0: a={resultado['a']} b={resultado['b']} c={resultado['c']} "
          f"({time.ticks_diff(time.ticks_ms(), t0)} ms)")
    print("========== FIN DEL ESCANEO CALLE 0 ==========")


def escanear_calle_0_datos(desde=-90, hasta=60, paso=20):
    """TOMA DE DATOS del escaneo de la calle 0 (para una mision cuyos
    angulos aun no conocemos, como M4). Con el robot parado tras desaparcar
    y el foco apagado, barremos la camara de 'desde' a 'hasta' y, para cada
    pilar cercano (base de 100 o mas), lo centramos, medimos su distancia con
    el TFmini e imprimimos su direccion respecto al frente del robot, su
    distancia y su base. Dos pilares a menos de 6 grados los tomamos por el
    mismo. No clasificamos nada: hardware.pilares_calle0 queda en None (en la
    fase final aceptaremos entonces el primer pilar que veamos)."""
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    hardware.foco_apagar()
    time.sleep_ms(300)
    theta0 = diferencia_angular(hardware.mag.heading(), hardware.rumbo_calle[0])
    t0 = time.ticks_ms()
    print("========== ESCANEO CALLE 0: TOMA DE DATOS ==========")
    print(f"Rumbo del robot respecto a la calle 0 = {theta0:.1f} grados (positivo a la derecha)")
    medidos = []
    cam_actual = 0
    cam_mirada = desde
    while cam_mirada <= hasta:
        # Hasta 3 pilares por mirada; antes de cada uno, volvemos a la mirada
        # y pedimos una imagen nueva (ver escanear_calle_0)
        for _ in range(3):
            cam_actual = mover_camara(cam_mirada, cam_actual)
            candidato = None
            for b in sorted(bloques_tras_mover(), key=lambda b: -(b.y_center + b.height // 2)):
                base = b.y_center + b.height // 2
                direccion_aprox = cam_mirada + (b.x_center - hardware.FRAME_CENTRO_X) * hardware.PX_A_GRADOS_CAMARA
                if b.id in (1, 2) and base >= 100 and all(abs(direccion_aprox - m) > 6 for m in medidos):
                    candidato = b
                    break
            if candidato is None:
                break
            cam, b, error_px = centrar_pilar(cam_mirada, candidato)
            cam_actual = cam
            base = b.y_center + b.height // 2
            direccion = cam + error_px * hardware.PX_A_GRADOS_CAMARA
            medidos.append(direccion)
            if sum(1 for m in medidos if abs(direccion - m) <= 6) > 1:
                continue  # ya lo teniamos
            d = None
            if abs(error_px) <= 40:
                lecturas = [x for x in (leer_tfmini() for _ in range(5)) if x is not None]
                d = sum(lecturas) / len(lecturas) if lecturas else None
            color = 'ROJO' if b.id == 1 else 'VERDE'
            dist_txt = 'sin medida' if d is None else '{:.0f} cm'.format(d)
            print(f"  PILAR {color}: cam {cam:.1f} err={error_px}px direccion={direccion:.1f} "
                  f"dist={dist_txt} base={base}")
        cam_mirada += paso
    hardware.SERVOcam.duty_u16(hardware.Cam_Centro)
    time.sleep_ms(200 + 3 * int(abs(cam_actual)))
    bloques_tras_mover()  # tiramos la imagen vieja
    hardware.pilares_calle0 = None
    hardware.foco_brillo(1.0)
    print(f"========== FIN DEL ESCANEO CALLE 0 ({len(medidos)} pilares, "
          f"{time.ticks_diff(time.ticks_ms(), t0)} ms) ==========")


def fase_final_si_toca():
    """(Mision 3 y Mision 4) Al contar la ultima linea no nos paramos: pasamos a la FASE FINAL y
    seguimos con el bucle de siempre (terminamos de girar la esquina, nos
    alineamos con la calle 0 y, si hay pilar en el asiento a, lo esquivamos
    como en cualquier vuelta; solo esos: hardware.final_pendientes). NAVEGAR_CALLE se para a hardware.distancia_parada_final de la pared
    del fondo (hardware.parados_en_salida). Para que las funciones de siempre
    no se detengan por la meta, la subimos. Seguridad: si aun asi contamos
    una linea mas (la de la esquina siguiente), nos paramos.
    Devolvemos True si hay que terminar ya."""
    if getattr(hardware, 'parados_en_salida', False):
        return True
    if not getattr(hardware, 'fase_final', False):
        if hardware.contadorLineas >= hardware.TOTAL_LINEAS_META:
            hardware.fase_final = True
            hardware.final_alineado = False  # aun no nos hemos alineado con la calle 0 (ver navegar_calle_por_rumbo)
            if getattr(hardware, 'franja_final', None) is not None:
                print(f"--- FASE FINAL sin pilar en 0a: pared exterior en la franja {hardware.franja_final} ---")
            hardware.meta_original = hardware.TOTAL_LINEAS_META
            hardware.TOTAL_LINEAS_META = 99
            # Lo unico que nos queda por esquivar es el pilar del asiento a (el
            # escaneo de la salida nos dice si esta y de que color); cualquier
            # otro pilar (b, c, de otras calles) lo ignoramos
            # Los asientos que pasamos antes de pararnos los fija cada mision
            # en hardware.asientos_finales: en M3 solo el a; en M4 el a y el b
            pilares = getattr(hardware, 'pilares_calle0', None)
            asientos = getattr(hardware, 'asientos_finales', ('a',))
            if pilares is None:
                # Escaneo solo de toma de datos: no sabemos que hay en esos
                # asientos, asi que aceptamos el primer pilar que veamos
                texto = 'desconocido'
                hardware.final_pendientes = [0]
            else:
                texto = ', '.join(f"{x}={pilares.get(x)}" for x in asientos)
                hardware.final_pendientes = [1 if pilares.get(x) == 'R' else 2
                                             for x in asientos if pilares.get(x) in ('R', 'V')]
            hardware.final_color_pendiente = hardware.final_pendientes[0] if hardware.final_pendientes else None
            parada = getattr(hardware, 'distancia_parada_final', 160)
            print(f"--- ULTIMA LINEA: FASE FINAL (asientos por esquivar: {texto}), "
                  f"seguimos hasta {parada} cm de la pared del fondo de la calle 0 ---")
        return False
    if hardware.contadorLineas > hardware.meta_original:
        print("--- FASE FINAL: hemos contado otra linea sin pararnos -> paramos aqui ---")
        hardware.parados_en_salida = True
        return True
    return False


def alejarse_de_isla(lado_isla):
    """Tras un esquive SIN fase 2 (rojo en M3, verde en M4) el robot queda
    girado hacia la esquina... y, si el pilar estaba en mitad de la calle,
    pegado a la isla y apuntando hacia ella (M4, 2Vb: 34 grados hacia la isla
    y el lateral a 0-5 cm; una vez llegamos a chocar). Comprobamos una vez el
    lateral del lado de la isla (lado_isla: 'derecha' en M3, 'izquierda' en
    M4): si marca menos de 30 cm, giramos con la direccion A TOPE alejandonos
    de la isla, a velocidad tope, cortando 15 grados antes del rumbo de la
    calle (el retraso de la brujula hace el resto del giro), y seguimos sin
    pararnos. Si no, no hacemos nada.
    Devolvemos True si hemos girado (el pilar que se hubiera localizado durante
    el esquive ya no esta en esa direccion)."""
    lecturas = []
    for _ in range(3):
        d = leer_lateral_derecho_cm() if lado_isla == 'derecha' else leer_lateral_izquierdo_cm()
        if d is not None:
            lecturas.append(d)
    if not lecturas:
        return False
    lecturas.sort()
    distancia = lecturas[len(lecturas) // 2]
    if distancia >= 30:  # AJUSTAR EN PISTA (con 20 hubo una ronda en que no actuo y chocamos con la isla)
        return False
    rumbo_calle = hardware.rumbo_calle[hardware.calle_actual]
    error = diferencia_angular(rumbo_calle, hardware.mag.heading())
    # Solo si apuntamos hacia la isla: con la isla a la izquierda (M4) la calle
    # nos queda a la derecha (error positivo); con la isla a la derecha (M3),
    # a la izquierda (error negativo)
    hacia_isla = (error > 10) if lado_isla == 'izquierda' else (error < -10)
    texto = " -> giramos a tope hasta la calle" if hacia_isla else ": no apuntamos hacia ella, seguimos"
    print(f"ALEJARSE_DE_ISLA: isla a {distancia} cm ({lado_isla}), error de rumbo {error:.1f}{texto}")
    if not hacia_isla:
        return False
    hardware.servoDireccion.duty_u16(hardware.Dcha if lado_isla == 'izquierda' else hardware.Izda)
    time.sleep_ms(50)  # la direccion empieza a girar antes de arrancar
    hardware.servoTraccion.duty_u16(hardware.Avanza_tope)  # el variador frena al instante: sin inercia
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 2500:  # tope de seguridad
        _comprobar_lineas()
        # La calle puede cambiar si cruzamos una linea de esquina
        error = diferencia_angular(hardware.rumbo_calle[hardware.calle_actual], hardware.mag.heading())
        # Cortamos al LLEGAR o PASAR el objetivo (una sola condicion por lado),
        # no con una ventana de +-3 grados: a velocidad tope el rumbo avanza
        # varios grados entre lectura y lectura de la brujula, se salto la
        # ventana y el robot dio una vuelta entera al pilar (M3, 2Rb).
        # Isla a la izquierda (M4): giramos a la derecha, el error baja hacia 0.
        # Isla a la derecha (M3): giramos a la izquierda, el error sube hacia 0.
        # Cortamos 15 grados antes: a velocidad tope, con el retraso de la
        # brujula, cortando a 3 nos pasabamos de giro
        if lado_isla == 'izquierda' and error <= 15:  # AJUSTAR EN PISTA
            break
        if lado_isla == 'derecha' and error >= -15:  # AJUSTAR EN PISTA
            break
        time.sleep_ms(10)
    # Sin pararnos: enderezamos y seguimos a velocidad de crucero; la
    # navegacion toma el relevo enseguida (antes parabamos y perdiamos
    # alrededor de 1 s en cada maniobra)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    hardware.servoTraccion.duty_u16(hardware.Avanza_crucero)
    print(f"ALEJARSE_DE_ISLA: alineados (error {error:.1f}), seguimos sin parar")
    return True


def ajustar_distancia_parada():
    """Al parar en la zona de salida: si estamos claramente mas cerca de la
    pared del fondo de lo buscado (mas de 5 cm por debajo de
    hardware.distancia_parada_final), retrocedemos recto, con el rumbo de la
    calle 0, hasta esa distancia. En M4, tras esquivar 0Rb ya estabamos a
    126 cm en vez de a 150 y el giro hacia el aparcamiento nos dejaba fuera
    de sitio.
    Medimos como en la fase final: la camara alternando a +8 y -8 grados
    respecto al eje de la calle, y nos quedamos con la mayor de las dos (la
    otra puede dar en un pilar de la calle 1)."""
    parada = getattr(hardware, 'distancia_parada_final', 150)

    def medir_fondo():
        medidas = []
        for angulo in (8, -8):
            error = diferencia_angular(hardware.rumbo_calle[0], hardware.mag.heading())
            hardware.SERVOcam.duty_u16(pulso_barrido(angulo + max(-25, min(error, 25))))
            time.sleep_ms(120)  # el servo llega
            d = leer_tfmini()
            if d is not None:
                medidas.append(d * 0.990)  # cos(8 grados)
        return max(medidas) if medidas else None

    hardware.servoTraccion.duty_u16(hardware.Para)
    fondo = medir_fondo()
    if fondo is None or fondo >= parada - 5:  # AJUSTAR EN PISTA
        hardware.SERVOcam.duty_u16(hardware.Cam_Centro)
        return
    print(f"AJUSTE PARADA: pared del fondo a {fondo:.0f} cm (buscamos {parada}): retrocedemos")
    hardware.marcha_atras = True
    hardware.servoTraccion.duty_u16(hardware.Retrocede_lento)
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 5000:  # tope de seguridad
        error = diferencia_angular(hardware.rumbo_calle[0], hardware.mag.heading())
        # Marcha atras: para aumentar el rumbo giramos las ruedas a la izquierda
        pulso_dir = hardware.Recto + error * hardware.GANANCIA_RUMBO
        hardware.servoDireccion.duty_u16(int(max(hardware.Dcha, min(pulso_dir, hardware.Izda))))
        fondo = medir_fondo()
        if fondo is not None and fondo >= parada:
            break
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    hardware.SERVOcam.duty_u16(hardware.Cam_Centro)
    hardware.marcha_atras = False
    time.sleep_ms(300)
    print(f"AJUSTE PARADA: ahora a {fondo} cm de la pared del fondo")


def final_pilar_esquivado():
    """Fase final: acabamos de esquivar uno de los pilares que teniamos
    pendientes en la calle 0. Pasamos al siguiente (o a ninguno)."""
    pendientes = getattr(hardware, 'final_pendientes', [])
    if pendientes:
        pendientes.pop(0)
    # El esquive de la fase final acaba con la fase 2 al rumbo de la calle 0:
    # al terminarlo ya contamos como alineados y podemos medir la pared del
    # fondo aunque luego vayamos algo torcidos
    hardware.final_alineado = True
    hardware.final_color_pendiente = pendientes[0] if pendientes else None
    print(f"--- FASE FINAL: pilar esquivado; pendientes ahora: {pendientes} ---")

# ==========================================
# APARCAMIENTO ENTRE LAS PAREDES MAGENTA (MISIONES 3 Y 4)
# ==========================================
# Medidas del hueco y del robot (STL y test_vista_aparcamiento.py, 30/11/2026):
#   hueco entre las caras interiores de las paredes magenta: 40,5 cm
#   ancho del robot: 9,5 cm (los TFmini laterales van enrasados con el
#   costado, a 3,5 cm del morro; el frontal, a 1,5 cm del morro)
# Maniobra (simulada con el radio de giro medido, 127 mm a la izquierda en el
# eje trasero): entramos de frente con el costado derecho a 1,5-5,5 cm de la
# pared magenta derecha, paramos con el frontal a 11,5-13 cm de la pared negra
# (en pista, 30/11/2026: mejor mas pegados a la derecha, unos 2 cm, y mas
# cerca de la pared negra, 11 cm: con 12 quedabamos hacia fuera y con 9
# chocabamos con la pared negra al girar)
# y giramos adelante a tope a la izquierda 90 grados: quedamos dentro y
# paralelos.

def _media_brujula(n=5):
    """Media de n lecturas de la brujula (rumbos cercanos entre si: los
    promediamos como diferencias respecto a la primera)."""
    primera = hardware.mag.heading()
    suma = 0.0
    for _ in range(n - 1):
        time.sleep_ms(20)
        suma += diferencia_angular(hardware.mag.heading(), primera)
    return (primera + suma / n) % 360


def _borde_pared_derecha(bloques):
    """De los bloques magenta (id 3), el borde izquierdo en la imagen (la cara
    interior, x - w/2) de la pared magenta DERECHA, o None si no la vemos.
    Con las dos paredes a la vista, la derecha es la de mayor x. Si solo vemos
    una, la tomamos por la derecha solo si esta a la derecha del centro (en
    el test la derecha siempre estaba en x > 430 y la izquierda en x < 150)."""
    if len(bloques) == 0:
        return None
    b = max(bloques, key=lambda b: b.x_center)
    if b.x_center < 320:
        return None
    return b.x_center - b.width // 2


def _aproximar_aparcamiento(holgura_objetivo):
    """Nos acercamos de frente al aparcamiento, despacio, hasta tener la pared
    negra a 11 cm del frontal.
    Mientras vemos la pared magenta derecha (frontal > 22 cm), llevamos su
    borde interior en la imagen a donde deberia estar si el costado derecho
    del robot fuera a holgura_objetivo cm de ella:
        x = 300 + atan((holgura + 4,75) / frontal) / 0,075 grados por pixel
    (4,75 cm = medio ancho del robot; 300 en vez de 320 por el pequeno desvio
    de la camara: modelo ajustado con las tres pasadas del test). Si el borde
    sale mas a la derecha de lo debido, estamos demasiado separados de la
    pared: giramos a la derecha (y al reves). Asi corregimos a la vez el
    desplazamiento y el angulo.
    Sin pared a la vista (de cerca ya no la ve la camara) seguimos rectos por
    brujula, con el ultimo rumbo con el que ibamos bien (al principio, el
    rumbo con el que empezamos: cerca de la pared la brujula se desvia, asi
    que no usamos el rumbo de las calles).
    Seguridad (en una ronda paramos 15 cm tarde, quedamos frente a la pared
    magenta derecha y la empujamos hasta el tope de tiempo): abandonamos si
      - con el frontal por encima de 30 cm pasamos mas de 500 ms sin ver la
        pared magenta derecha (al empezar, tambien: si no la vemos en el
        primer medio segundo, no tenemos el aparcamiento delante), o
      - el frontal no baja al menos 1 cm en 1 s (estamos empujando algo).
    Devolvemos el frontal final (cm), o None si hemos abandonado."""
    rumbo_seguir = hardware.mag.heading()  # el rumbo con el que ibamos bien la ultima vez
    hardware.SERVOcam.duty_u16(hardware.Cam_Centro)
    time.sleep_ms(300)  # la camara llega al centro
    hardware.servoTraccion.duty_u16(hardware.Avanza_lento)
    t0 = time.ticks_ms()
    t_registro = t0
    t_ultimo_borde = t0           # ultima vez que vimos la pared magenta derecha
    frente_minimo = None          # el frontal mas pequeno hasta ahora...
    t_frente_minimo = t0          # ...y cuando bajo por ultima vez al menos 1 cm
    frente = None
    abandonamos = None
    while time.ticks_diff(time.ticks_ms(), t0) < 10000:  # tope de seguridad
        lectura = leer_tfmini()
        if lectura is not None:
            frente = lectura
            if frente_minimo is None or frente <= frente_minimo - 1:
                frente_minimo = frente
                t_frente_minimo = time.ticks_ms()
        if time.ticks_diff(time.ticks_ms(), t_frente_minimo) > 1000:  # AJUSTAR EN PISTA
            abandonamos = f"el frontal no baja de {frente_minimo} cm en 1 s (empujamos algo)"
            break
        if frente is not None and frente <= 11:  # AJUSTAR EN PISTA: con 12 cm quedabamos hacia fuera; con 9 chocamos con la pared negra al girar
            break
        rumbo = hardware.mag.heading()
        borde = None
        objetivo = None
        if frente is not None and frente > 22:
            borde = _borde_pared_derecha(hardware.husky.get_blocks(ids=(3,)))
        if borde is not None:
            t_ultimo_borde = time.ticks_ms()
        elif frente is not None and frente > 30 and time.ticks_diff(time.ticks_ms(), t_ultimo_borde) > 500:  # AJUSTAR EN PISTA
            abandonamos = f"no vemos la pared magenta derecha (frontal {frente} cm)"
            break
        if borde is not None:
            objetivo = 300 + math.degrees(math.atan((holgura_objetivo + 4.75) / frente)) / 0.075
            error_px = borde - objetivo
            # borde a la derecha de lo debido -> giramos a la derecha (pulso menor)
            pulso_dir = hardware.Recto - error_px * 3  # AJUSTAR EN PISTA: ganancia (85 px ~ 8 cm de desplazamiento)
            pulso_dir = max(hardware.Recto - 500, min(pulso_dir, hardware.Recto + 500))
            if abs(error_px) <= 15:
                rumbo_seguir = rumbo
        else:
            error = diferencia_angular(rumbo_seguir, rumbo)
            pulso_dir = hardware.Recto - error * hardware.GANANCIA_RUMBO
        hardware.servoDireccion.duty_u16(int(max(hardware.Dcha, min(pulso_dir, hardware.Izda))))
        if time.ticks_diff(time.ticks_ms(), t_registro) >= 150:
            t_registro = time.ticks_ms()
            texto_obj = f"{objetivo:.0f}" if objetivo is not None else "-"
            print(f"APARCAR aprox: frontal={frente} borde={borde} objetivo={texto_obj} "
                  f"rumbo={rumbo:.1f} rumbo_seguir={rumbo_seguir:.1f}")
        time.sleep_ms(20)
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    time.sleep_ms(300)
    if abandonamos is not None:
        print(f"APARCAR: abandonamos la aproximacion: {abandonamos}")
        return None
    return frente


def _retroceder_aparcamiento(distancia=50):
    """Marcha atras recta hasta tener la pared negra a distancia cm del
    frontal: para repetir la entrada (50 cm) o para alejarnos antes de la
    primera si al encararnos estamos demasiado cerca (45 cm). Mantenemos el rumbo con el que empezamos a retroceder
    (no el de las calles: cerca de la pared la brujula se desvia)."""
    rumbo_pared = hardware.mag.heading()
    hardware.servoTraccion.duty_u16(hardware.Retrocede_lento)
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 4000:  # tope de seguridad
        error = diferencia_angular(rumbo_pared, hardware.mag.heading())
        # Marcha atras: para aumentar el rumbo giramos las ruedas a la izquierda
        pulso_dir = hardware.Recto + error * hardware.GANANCIA_RUMBO
        hardware.servoDireccion.duty_u16(int(max(hardware.Dcha, min(pulso_dir, hardware.Izda))))
        frente = leer_tfmini()
        if frente is not None and frente >= distancia:
            break
        time.sleep_ms(20)
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    time.sleep_ms(300)


def _medir_laterales_aparcamiento():
    """Cinco lecturas de cada lateral; devolvemos la mediana de cada uno (cm o
    None). (En una prueba el derecho dio 164 cm estando dentro del hueco: con
    cinco lecturas una mala no cambia la mediana.)"""
    izq = []
    der = []
    for _ in range(5):
        d = leer_lateral_izquierdo_cm()
        if d is not None:
            izq.append(d)
        d = leer_lateral_derecho_cm()
        if d is not None:
            der.append(d)
        time.sleep_ms(30)
    izq.sort()
    der.sort()
    return (izq[len(izq) // 2] if izq else None), (der[len(der) // 2] if der else None)


def aparcar(rumbo_pared, giro='izquierda'):
    """Aparcamos entre las dos paredes magenta. Partimos parados en la calle 0
    tras la fase final (M3: a 165-168 cm de la pared del fondo; M4: a 150).
    giro: hacia donde giramos para encararnos al aparcamiento: 'izquierda' en
    M3 (la pared exterior nos queda a la izquierda) y 'derecha' en M4. Desde
    ahi todo es IGUAL en las dos misiones (no simetrico): el robot queda en la
    misma posicion, mirando a la pared exterior.
      1. Salvaguarda: si ya han pasado 2:45 desde el boton, o no estamos en la
         calle 0, no aparcamos (conservamos la parada en la zona de salida).
      2. Giramos adelante a tope (a la izquierda en M3, a la derecha en M4)
         hasta rumbo_pared: quedamos mirando de frente a la pared exterior,
         delante del aparcamiento.
      3. Si al encararnos el frontal marca menos de 45 cm, retrocedemos recto
         hasta 45 cm. Si aun asi no da 40-90 cm, no tenemos el hueco delante:
         no aparcamos. Aproximacion guiada por la pared magenta
         derecha (abandonamos si la perdemos o si el frontal no baja) y
         parada con el
         frontal a 11 cm (_aproximar_aparcamiento).
      4. Comprobamos con los laterales: el derecho entre 1 y 5 cm y el
         izquierdo entre 15 y 32 cm (dentro del hueco).
         Si no, retrocedemos a 50 cm y repetimos UNA vez, corrigiendo la
         holgura objetivo con lo que nos hemos desviado. Si vuelve a fallar,
         nos quedamos ahi parados, sin girar (tocar una pared magenta nos
         quitaria el aparcamiento).
      5. Leemos la brujula aqui mismo (rumbo perpendicular a la pared: cerca de
         la pared la brujula se desvia unos 8-10 grados, asi que no usamos el
         rumbo de las calles) y giramos adelante a tope a la izquierda hasta
         ese rumbo - 90 grados.
      6. Medidas finales en el log.
    Devolvemos True si hemos completado la maniobra."""
    transcurrido = time.ticks_diff(time.ticks_ms(), getattr(hardware, 't_arranque_ms', time.ticks_ms()))
    if transcurrido > 168000:  # AJUSTAR: 2:48
        print(f"APARCAR: no aparcamos, ya llevamos {transcurrido / 1000:.1f} s")
        return False
    if hardware.calle_actual != 0 or hardware.mag is None:
        print(f"APARCAR: no aparcamos (calle {hardware.calle_actual}, brujula {hardware.mag is not None})")
        return False
    print(f"========== APARCAR (llevamos {transcurrido / 1000:.1f} s) ==========")
    hardware.foco_apagar()  # como en el test: el magenta lo vemos sin foco

    # 2. Giro a tope hasta mirar a la pared exterior: a la izquierda (M3) el
    # rumbo disminuye; a la derecha (M4) aumenta
    hardware.servoDireccion.duty_u16(hardware.Izda if giro == 'izquierda' else hardware.Dcha)
    time.sleep_ms(200)  # la direccion llega al tope antes de arrancar
    hardware.servoTraccion.duty_u16(hardware.Avanza_lento)
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 4000:  # tope de seguridad
        falta = diferencia_angular(rumbo_pared, hardware.mag.heading())
        if giro == 'izquierda' and falta >= -3:  # AJUSTAR EN PISTA: adelanto por la inercia
            break
        if giro == 'derecha' and falta <= 3:  # AJUSTAR EN PISTA: adelanto por la inercia
            break
        time.sleep_ms(10)
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    time.sleep_ms(300)
    frente = leer_tfmini()
    print(f"APARCAR: encarados a la pared, rumbo {hardware.mag.heading():.1f} (objetivo {rumbo_pared:.1f}), "
          f"frontal {frente}")
    # Delante del hueco el frontal suele ver la pared negra a 40-90 cm. Si
    # estamos mas cerca (con 0Va el esquive nos deja pegados a la pared
    # exterior y la Husky ve la pared magenta derecha tan a la derecha que no
    # la reconoce), retrocedemos recto hasta 45 cm antes de empezar
    if frente is not None and frente < 45:  # AJUSTAR EN PISTA
        print(f"APARCAR: frontal {frente} cm: retrocedemos hasta 45 cm antes de la aproximacion")
        _retroceder_aparcamiento(45)
        frente = leer_tfmini()
        print(f"APARCAR: tras retroceder, frontal {frente}")
    if frente is None or not 40 <= frente <= 90:  # AJUSTAR EN PISTA (90: sin pilar en 0a podemos ir por el centro de la calle)
        print("APARCAR: no tenemos el aparcamiento delante: no aparcamos, nos quedamos aqui")
        return False

    # 3 y 4. Aproximacion y comprobacion con los laterales (con un reintento)
    holgura_objetivo = 2.0  # AJUSTAR EN PISTA: cm entre el costado derecho y la pared magenta derecha (con 3,5 el lateral marcaba 4-5)
    colocados = False
    for intento in range(2):
        frente = _aproximar_aparcamiento(holgura_objetivo)
        if frente is None:
            print("APARCAR: no aparcamos, nos quedamos aqui")
            return False
        izq, der = _medir_laterales_aparcamiento()
        if der is not None and der > 15:
            # Lectura rara (dentro del hueco el derecho marca 4-5): repetimos
            time.sleep_ms(200)
            izq, der = _medir_laterales_aparcamiento()
        print(f"APARCAR: intento {intento + 1}: frontal={frente} lateral izq={izq} der={der} "
              f"holgura objetivo={holgura_objetivo}")
        # Dentro del hueco y pegados a la pared derecha: el derecho 1-5 cm y el
        # izquierdo 15-32 cm (en pista la suma de los dos daba 35-38 cm, no los
        # 40,5 - 9,5 = 31 previstos, asi que no exigimos la suma)
        if der is not None and 1 <= der <= 5 and izq is not None and 15 <= izq <= 32:  # AJUSTAR EN PISTA
            colocados = True
            break
        if intento == 0:
            if der is not None and der <= 15:
                # Si hemos quedado a der cm en vez de a la holgura buscada,
                # apuntamos en el siguiente intento a la diferencia contraria
                holgura_objetivo = max(1.0, min(holgura_objetivo - (der - holgura_objetivo), 8.0))
            print(f"APARCAR: mal colocados, retrocedemos y repetimos (holgura objetivo {holgura_objetivo})")
            _retroceder_aparcamiento()
    if not colocados:
        print("APARCAR: no hemos quedado bien colocados: no giramos, nos quedamos aqui")
        return False

    # 5. Giro adelante a tope a la izquierda hasta 90 grados menos que el rumbo
    # medido aqui
    rumbo_perpendicular = _media_brujula()
    rumbo_paralelo = (rumbo_perpendicular - 90) % 360
    print(f"APARCAR: rumbo perpendicular {rumbo_perpendicular:.1f} -> giramos hasta {rumbo_paralelo:.1f}")
    hardware.servoDireccion.duty_u16(hardware.Izda)
    time.sleep_ms(200)
    hardware.servoTraccion.duty_u16(hardware.Avanza_lento)
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 4000:  # tope de seguridad
        # Cortando 3 grados antes (>= -3) quedabamos girados unos 4 grados de
        # menos (la cola 2 cm fuera del aparcamiento); cortando 1 grado despues
        # (>= 1), unos 4-5 de mas (rueda delantera a 65 mm de la pared y trasera
        # a 55). Cortamos en el punto medio: 1 grado antes del objetivo
        if diferencia_angular(rumbo_paralelo, hardware.mag.heading()) >= -1:  # AJUSTAR EN PISTA
            break
        time.sleep_ms(10)
    hardware.servoTraccion.duty_u16(hardware.Para)
    hardware.servoDireccion.duty_u16(hardware.Recto)
    time.sleep_ms(500)

    # 6. Medidas finales
    izq, der = _medir_laterales_aparcamiento()
    rumbo_final = _media_brujula()
    print(f"APARCAR: TERMINADO en {time.ticks_diff(time.ticks_ms(), hardware.t_arranque_ms) / 1000:.1f} s: "
          f"rumbo {rumbo_final:.1f} (buscado {rumbo_paralelo:.1f}, diferencia "
          f"{diferencia_angular(rumbo_final, rumbo_paralelo):.1f}), frontal {leer_tfmini()}, "
          f"lateral izq {izq}, lateral der {der} (pared exterior)")
    print("========== FIN DE APARCAR ==========")
    return True