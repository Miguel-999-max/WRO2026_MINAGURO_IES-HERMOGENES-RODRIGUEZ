"""
FUNCIONES_COMUNES1.PY - Busqueda y aproximacion a pilares: deteccion rapida
sin barrer, barrido completo, ultimo recurso hacia la zona mas despejada y
aproximacion con seguimiento visual.

Segunda parte del troceo de funciones_comunes.py (ver ese archivo para el
resto de piezas). Todas usan "import hardware" y acceden a pines/constantes
con hardware.X
"""
import time
import hardware
from funciones_comunes import pulso_barrido, _mejor_bloque, _bloque_seguido, _bloques_cercanos, _obtener_bloques, leer_tfmini, _comprobar_lineas, esperar_vigilando_lineas, leer_lateral_izquierdo_cm, leer_lateral_derecho_cm, diferencia_angular


def pilar_visible_ahora():
    """Comprueba si ya hay un pilar visible con la camara centrada, sin
    necesidad de barrer (optimizacion: si ya lo vemos, no hace falta escanear).
    Si ve mas de uno a la vez, se queda con el de mayor area (Caso 3).
    Devuelve (angulo=0, color_id), o (None, None) si no ve nada."""
    hardware.SERVOcam.duty_u16(pulso_barrido(0))
    esperar_vigilando_lineas(80)  # el robot puede ir en marcha: no dejamos de leer las lineas

    bloques = _bloques_cercanos(_obtener_bloques())  # solo pilares cercanos
    # Sin los que asoman por el borde de la imagen (a mas de 290 px del
    # centro): suelen ser el pilar que acabamos de esquivar o uno lejano de un
    # lado; si hay uno de verdad, el barrido de NAVEGAR_CALLE lo vera centrado
    bloques = [b for b in bloques if abs(b.x_center - 320) <= 290]
    if len(bloques) == 0:
        print("PILAR_VISIBLE_AHORA: nada cercano a la vista")
        return None, None

    candidato = _mejor_bloque(bloques)
    print(f"PILAR_VISIBLE_AHORA: SI -> id={candidato.id} x={candidato.x_center} y={candidato.y_center} area={candidato.width * candidato.height}")
    return 0, candidato.id


def buscar_pilar(angulo_inicio=None, angulo_fin=None, paso=None):
    """Barre el rango indicado (por defecto ANGULO_BUSQUEDA_INICIO..FIN, 90
    grados centrados, en pasos de PASO_BUSQUEDA) buscando pilares con la
    Huskylens. Si en una misma lectura ve varios bloques a la vez (su propio
    campo de vision es ancho), se queda con el de mayor Y (Caso 3, mas abajo
    en pantalla = mas cerca) - sin necesitar centrar ni medir con el TFmini
    para elegir. El mismo bloque visto en varios pasos del barrido se
    resuelve solo, porque siempre gana la Y mayor vista hasta el momento,
    sin necesidad de agrupar detecciones.
    Devuelve (angulo, color_id) del pilar mas cercano, o (None, None)."""
    if angulo_inicio is None:
        angulo_inicio = hardware.ANGULO_BUSQUEDA_INICIO
    if angulo_fin is None:
        angulo_fin = hardware.ANGULO_BUSQUEDA_FIN
    if paso is None:
        paso = hardware.PASO_BUSQUEDA

    hardware.ledR.value(0)
    hardware.ledV.value(0)

    mejor_angulo = None
    mejor_y = -1
    mejor_id = None

    angulo = angulo_inicio
    while angulo >= angulo_fin:
        hardware.SERVOcam.duty_u16(pulso_barrido(angulo))
        time.sleep_ms(80)  # paso grande: el servo necesita mas asentamiento que en la aproximacion

        bloques = _bloques_cercanos(_obtener_bloques())  # solo pilares cercanos

        if len(bloques) > 0:
            candidato = _mejor_bloque(bloques)
            print(f"BUSCAR_PILAR [{angulo}]: DETECTADO id={candidato.id} y={candidato.y_center} (mejor hasta ahora={mejor_y})")

            if candidato.id == 1:
                hardware.ledR.value(1)
                hardware.ledV.value(0)
            else:
                hardware.ledV.value(1)
                hardware.ledR.value(0)

            if candidato.y_center > mejor_y:
                mejor_y = candidato.y_center
                mejor_angulo = angulo
                mejor_id = candidato.id
                print(f"BUSCAR_PILAR [{angulo}]: nuevo MEJOR -> angulo={mejor_angulo} id={mejor_id} y={mejor_y}")
        else:
            hardware.ledR.value(0)
            hardware.ledV.value(0)

        angulo -= paso

    # El barrido recorre todo el rango aunque encuentre el pilar pronto, asi
    # que la camara puede quedar fisicamente muy lejos del angulo ganador
    # (hasta 140-180 grados de salto). La reorientamos aqui, antes de
    # devolver el resultado, para que aproximarse_a_pilar() ya la encuentre
    # apuntando (casi) donde toca.
    if mejor_angulo is not None:
        hardware.SERVOcam.duty_u16(pulso_barrido(mejor_angulo))
        time.sleep_ms(250)  # igual que aproximarse_a_pilar: el salto puede ser grande

        # Confirmacion: una sola lectura puede ser un espejismo puntual
        # (fusion de bordes, ruido) en vez del pilar real. Volvemos a
        # preguntar justo aqui - si no confirma nada, descartamos el
        # candidato en vez de devolver un angulo fantasma que luego
        # aproximarse_a_pilar() no podra encontrar por mucho que se reposicione.
        # Varios intentos: un solo fallo aqui es demasiado caro (obliga a
        # descartar un candidato que puede ser perfectamente real).
        confirmado = False
        for _ in range(3):
            confirmacion = _bloques_cercanos(_obtener_bloques())
            if len(confirmacion) > 0:
                confirmado = True
                break
            time.sleep_ms(30)

        if not confirmado:
            print(f"BUSCAR_PILAR: candidato en angulo={mejor_angulo} NO confirmado, se descarta")
            mejor_angulo = None
            mejor_id = None
            hardware.ledR.value(0)
            hardware.ledV.value(0)

    print(f"BUSCAR_PILAR: resultado final -> angulo={mejor_angulo} id={mejor_id} y={mejor_y}")
    return mejor_angulo, mejor_id


def buscar_direccion_mas_despejada():
    """Ultimo recurso del Caso 1: barre SOLO con el TFmini (sin Huskylens,
    mas rapido) buscando la direccion con mayor distancia libre. Tipico en
    esquinas, justo tras esquivar un pilar, donde no queda ninguno a la vista.
    Devuelve el angulo con mayor distancia encontrada (0 si no se leyo nada)."""
    mejor_angulo = 0
    mejor_distancia = -1

    angulo = hardware.ANGULO_BUSQUEDA_180_INICIO
    while angulo >= hardware.ANGULO_BUSQUEDA_180_FIN:
        hardware.SERVOcam.duty_u16(pulso_barrido(angulo))
        time.sleep_ms(80)

        # No vaciamos el bufer de la UART0: el TFmini frontal emite en continuo y
        # el driver ya se queda con la ultima trama recibida.
        time.sleep_ms(10)

        distancia = None
        t0 = time.ticks_ms()
        while distancia is None and time.ticks_diff(time.ticks_ms(), t0) < 50:
            distancia = leer_tfmini()

        if distancia is not None and distancia > mejor_distancia:
            mejor_distancia = distancia
            mejor_angulo = angulo

        angulo -= hardware.PASO_BUSQUEDA

    return mejor_angulo


def dirigirse_a_zona_despejada(angulo_objetivo):
    """Gira el chasis hacia la direccion mas despejada y avanza, vigilando con
    un pequeno barrido oscilante alrededor de ese rumbo: la Huskylens por si
    aparece un pilar (en cuyo caso se aborta la maniobra) y el TFmini para no
    chocar con una pared. Devuelve True si aparecio un pilar durante la
    maniobra, False si se completo el tiempo o se freno por seguridad."""
    pulso_dir = hardware.Recto - (angulo_objetivo * hardware.GANANCIA_KP_VISUAL)
    pulso_dir = int(max(hardware.Dcha, min(pulso_dir, hardware.Izda)))
    hardware.servoDireccion.duty_u16(pulso_dir)

    angulo_oscilacion = -hardware.ANGULO_MAX_BARRIDO
    sentido = 1
    t0 = time.ticks_ms()

    while time.ticks_diff(time.ticks_ms(), t0) < hardware.TIEMPO_MANIOBRA_DESPEJADA_MS:
        hardware.servoTraccion.duty_u16(hardware.Avanza_tope)

        angulo_cam = angulo_objetivo + angulo_oscilacion
        angulo_cam = max(hardware.ANGULO_SERVO_MIN, min(angulo_cam, hardware.ANGULO_SERVO_MAX))
        hardware.SERVOcam.duty_u16(pulso_barrido(angulo_cam))

        bloques = _bloques_cercanos(hardware.husky.get_blocks())
        if len(bloques) > 0:
            hardware.servoTraccion.duty_u16(hardware.Para)
            return True

        distancia = leer_tfmini()
        if distancia is not None and distancia < hardware.DISTANCIA_SEGURIDAD_CM:
            hardware.servoTraccion.duty_u16(hardware.Para)
            return False

        angulo_oscilacion += sentido * hardware.PASO_BARRIDO
        if angulo_oscilacion >= hardware.ANGULO_MAX_BARRIDO or angulo_oscilacion <= -hardware.ANGULO_MAX_BARRIDO:
            sentido *= -1

        time.sleep_ms(20)

    hardware.servoTraccion.duty_u16(hardware.Para)
    return False


def aproximarse_a_pilar(angulo_inicial, color_inicial=None):
    """Avanzamos hacia el pilar detectado hasta quedar a DISTANCIA_EVASION_CM
    segun el TFmini, siguiendolo con la camara y dirigiendo el chasis hacia el.
    Devolvemos (color_id, alineado), o (None, None) si lo perdemos de vista.

    SIN CAMBIAR DE PILAR: seguimos solo el color con el que empezamos
    (color_inicial, o el del primer bloque si no nos lo dan) y, entre los de
    ese color, el mas cercano en X a donde estaba y sin que su base baje mas
    de 50 px (si baja, es otro pilar mas lejano: _bloque_seguido). Si no
    esta en la imagen, contamos un fallo; si pasan 500 ms sin verlo lo damos
    por perdido y volvemos a escanear.

    RUMBO DEL PILAR CON LA BRUJULA: la Huskylens 2 nos da la X de una imagen
    tomada unos 150 ms antes. En ese tiempo se ha movido la camara y tambien
    ha girado el chasis. Por eso guardamos, de los ultimos ciclos, el angulo
    de la camara y el rumbo del robot (magnetometro), y calculamos el rumbo
    ABSOLUTO del pilar (respecto al norte magnetico), que no depende de como
    gire el robot:
        rumbo_absoluto = rumbo del robot hace 150 ms + angulo de la camara
                         hace 150 ms + error_px * 0.075
    Lo filtramos (40 % del valor nuevo, 60 % del anterior) para quitar el
    temblor. En cada ciclo lo pasamos a angulo respecto al chasis con el rumbo
    de AHORA de la brujula, que responde al instante:
        rumbo_pilar = rumbo_absoluto - rumbo del robot ahora
    La camara va directa a ese angulo (cambios de menos de 2,5 grados no la
    mueven; como mucho 15 grados por ciclo) y el chasis se dirige hacia el
    (con tope de +-25 grados de volante). Asi el giro del chasis ya no se
    acumula como error (antes, en una aproximacion larga y con mucho angulo,
    el pilar se quedaba fijo unos 8 grados a un lado y el TFmini no llegaba
    a apuntarle). Si en una imagen no esta nuestro pilar, seguimos apuntando
    la camara a su ultimo rumbo absoluto, corregido con la brujula. Al
    empezar, ese rumbo absoluto lo sacamos de la deteccion (brujula de ese
    momento + angulo de la camara): asi, si el pilar se nos escapa de la
    imagen nada mas empezar (por ejemplo girando en una esquina), la camara
    sigue apuntando hacia donde estaba.

    DOS FASES, para que no se muevan a la vez los dos microservos:
      - FASE DE GIRO: la camara sigue al pilar mientras el chasis gira hacia
        el con la brujula.
      - FASE DE APROXIMACION: en cuanto el chasis queda encarado (pilar a
        menos de 10 grados del frente), fijamos la camara a 0 grados y ya no
        la movemos: solo se mueve la direccion. Cada imagen sigue
        actualizando el rumbo absoluto del pilar y la direccion lleva el
        chasis hacia el con la brujula. Con la camara recta, el TFmini (que
        va en ella) apunta al pilar.
      - Si en la fase de aproximacion el pilar se va hacia el borde de la
        imagen (mas de 200 px del centro), volvemos a la fase de giro.

    LLEGADA: a DISTANCIA_EVASION_CM o menos con el pilar a menos de 130 px del
    centro de la imagen (a esa distancia el haz del TFmini ya lo toca), o a
    DISTANCIA_EMERGENCIA_APROX_CM o menos en cualquier caso. alineado nos dice
    si el chasis esta encarado al pilar (rumbo_pilar dentro de
    UMBRAL_ALINEACION_APROX): si no lo esta, esquivar_pilar se recoloca antes.

    VIGILANCIA LATERAL: cada 3 vueltas del bucle leemos un TFmini lateral,
    alternando izquierdo y derecho. Si uno marca menos de 15 cm, estamos
    cortando una esquina o pegandonos a un muro (los pilares estan a 40 cm de
    la pared): mientras siga asi, no dejamos que la direccion gire hacia esa
    pared (como mucho, recta); si la aproximacion ya nos aparta de ella, la
    dejamos hacer. Antes nos apartabamos con medio volante, pero con un pilar
    junto al muro el chasis giraba hacia el otro lado y el pilar se salia de
    la imagen.
    Mientras dura la alarma, cada 3 vueltas releemos ese mismo lado; cuando
    pasa de 15 cm, volvemos a dirigirnos al pilar. Una lectura vacia con la
    alarma puesta la tomamos como "seguimos pegados" (por debajo de unos 10 cm
    el TFmini-S no da lectura).
    De paso vigilamos las lineas, igual que en el resto del programa. Si
    contamos la ultima linea, paramos y devolvemos (None, None)."""
    angulo_camara = angulo_inicial
    rumbo_deteccion = hardware.mag.heading()  # para el rumbo absoluto inicial del pilar
    # Foco apagado durante TODA la aproximacion: si llegamos de frente a una
    # cara del pilar, su reflejo entra en la camara y la Huskylens lo pierde
    # (el verde, a tope, ya a unos 90 cm). El foco solo sirve para BUSCAR; una
    # vez elegido el pilar lo seguimos por color y posicion, y sin foco no lo
    # perdemos. Vuelve a tope si lo perdemos o al terminar la maniobra.
    hardware.foco_apagar()
    hardware.SERVOcam.duty_u16(pulso_barrido(angulo_camara))
    esperar_vigilando_lineas(250)  # el salto puede ser grande; vamos en marcha: seguimos leyendo las lineas
    print(f"APROXIMARSE_A_PILAR: iniciando desde angulo={angulo_inicial} id={color_inicial}")

    fallos_seguidos = 0
    t_ultimo_visto = time.ticks_ms()  # para dar el pilar por perdido por tiempo
    t_inicio_ms = time.ticks_ms()  # solo para el registro de cada ciclo
    x_previo = None   # X del pilar que seguimos
    base_previa = None  # y su base en la ultima imagen en que lo vimos
    id_seguido = color_inicial
    # Ultimos ciclos: (instante_ms, angulo de la camara, rumbo del robot).
    # La camara ya lleva 250 ms quieta en angulo_inicial.
    historial = [(time.ticks_add(time.ticks_ms(), -250), angulo_camara, hardware.mag.heading())]
    rumbo_abs_filtrado = (rumbo_deteccion + angulo_inicial) % 360  # rumbo absoluto del pilar, de momento el de la deteccion
    camara_fija = False         # False = fase de giro; True = fase de aproximacion (camara a 0)
    ultima_distancia = None     # ultima distancia del TFmini con el pilar a la vista
    ultimo_alineado = True      # y si estabamos encarados en ese momento
    vueltas = 0
    lado_siguiente = 'izquierda'  # lateral que toca leer en la proxima revision
    pared_cerca = None            # 'izquierda' / 'derecha' mientras dura la alarma

    while True:
        # Ultima linea contada (en este bucle o en la espera inicial): paramos ya
        if hardware.contadorLineas >= hardware.TOTAL_LINEAS_META:
            hardware.servoTraccion.duty_u16(hardware.Para)
            print("APROXIMARSE_A_PILAR: ultima linea contada -> paramos")
            return None, None

        bloques = _obtener_bloques()
        objetivo = _bloque_seguido(bloques, x_previo, id_seguido, base_previa) if len(bloques) > 0 else None

        rumbo_ahora = hardware.mag.heading()

        if objetivo is None:
            fallos_seguidos += 1
            sin_ver_ms = time.ticks_diff(time.ticks_ms(), t_ultimo_visto)
            print(f"APROXIMARSE_A_PILAR: sin nuestro pilar ({fallos_seguidos} seguidos, {sin_ver_ms} ms, bloques={len(bloques)})")
            # Perdido DE CERCA (a 20 cm o menos): tan cerca, el pilar llena la
            # imagen y la Huskylens deja de reconocerlo, pero sabemos cual es y
            # que lo tenemos delante. Lo damos por LLEGADO (no esperamos los
            # 500 ms: seguiriamos avanzando hacia el y acabariamos pegados).
            if ultima_distancia is not None and ultima_distancia <= 20 and sin_ver_ms >= 150:  # AJUSTAR EN PISTA
                hardware.servoTraccion.duty_u16(hardware.Para)
                print(f"APROXIMARSE_A_PILAR: pilar perdido a {ultima_distancia}cm -> lo damos por LLEGADA, "
                      f"id={id_seguido}, alineado={ultimo_alineado}")
                return id_seguido, ultimo_alineado
            if sin_ver_ms >= 500:  # AJUSTAR EN PISTA: ms sin ver el pilar para darlo por perdido
                hardware.servoTraccion.duty_u16(hardware.Para)
                print("APROXIMARSE_A_PILAR: PERDIDO, se devuelve None")
                hardware.foco_brillo(1.0)
                return None, None
            # Fase de giro: seguimos apuntando la camara a donde estaba el
            # pilar, corregido con la brujula (en la de aproximacion, quieta)
            if rumbo_abs_filtrado is not None and not camara_fija:
                objetivo_cam = diferencia_angular(rumbo_abs_filtrado, rumbo_ahora)
                objetivo_cam = max(hardware.ANGULO_SERVO_MIN, min(objetivo_cam, hardware.ANGULO_SERVO_MAX))
                cambio = max(-15, min(objetivo_cam - angulo_camara, 15))
                if abs(cambio) > 2.5:
                    angulo_camara += cambio
                    hardware.SERVOcam.duty_u16(pulso_barrido(angulo_camara))
            historial.append((time.ticks_ms(), angulo_camara, rumbo_ahora))
            if len(historial) > 12:
                historial.pop(0)
            _comprobar_lineas()  # sin pilar tambien seguimos vigilando las lineas
            time.sleep_ms(20)
            continue

        fallos_seguidos = 0
        t_ultimo_visto = time.ticks_ms()
        x_previo = objetivo.x_center
        base_previa = objetivo.y_center + objetivo.height // 2
        color_id = objetivo.id
        id_seguido = color_id  # a partir de aqui, solo este color
        error_px = objetivo.x_center - hardware.FRAME_CENTRO_X

        # Camara y rumbo del robot cuando se tomo esta imagen (hace ~150 ms)
        ahora_ms = time.ticks_ms()
        t_imagen = time.ticks_add(ahora_ms, -150)  # AJUSTAR EN PISTA: retraso de la Huskylens 2
        angulo_imagen = historial[0][1]
        rumbo_imagen = historial[0][2]
        for t_h, a_h, r_h in historial:
            if time.ticks_diff(t_h, t_imagen) <= 0:
                angulo_imagen = a_h
                rumbo_imagen = r_h
        rumbo_abs = (rumbo_imagen + angulo_imagen + error_px * hardware.PX_A_GRADOS_CAMARA) % 360

        # Filtro contra el temblor (con angulos: por el camino corto)
        if rumbo_abs_filtrado is None:
            rumbo_abs_filtrado = rumbo_abs
        else:
            rumbo_abs_filtrado = (rumbo_abs_filtrado + 0.4 * diferencia_angular(rumbo_abs, rumbo_abs_filtrado)) % 360  # AJUSTAR EN PISTA: 0.4 = peso del valor nuevo

        # Donde esta el pilar respecto al chasis AHORA (brujula al instante)
        rumbo_pilar = diferencia_angular(rumbo_abs_filtrado, rumbo_ahora)
        rumbo_pilar = max(hardware.ANGULO_SERVO_MIN, min(rumbo_pilar, hardware.ANGULO_SERVO_MAX))

        # Cambio de fase
        if not camara_fija and abs(rumbo_pilar) < 10:  # AJUSTAR EN PISTA: grados para fijar la camara
            camara_fija = True
            angulo_camara = 0
            hardware.SERVOcam.duty_u16(pulso_barrido(0))
            print("APROX: chasis encarado -> camara fija al frente, solo movemos la direccion")
        elif camara_fija and abs(error_px) > 200:  # AJUSTAR EN PISTA: px para volver a mover la camara
            camara_fija = False
            print(f"APROX: pilar hacia el borde de la imagen ({error_px}px) -> la camara vuelve a seguirlo")

        # Fase de giro: camara directa al pilar, ignorando cambios de menos de
        # 2,5 grados (ruido) y con un tope de 15 grados por ciclo (por si una
        # lectura sale mal). En la fase de aproximacion la camara no se mueve.
        if not camara_fija:
            cambio = rumbo_pilar - angulo_camara
            if abs(cambio) > 2.5:  # AJUSTAR EN PISTA: zona muerta de la camara en grados
                cambio = max(-15, min(cambio, 15))
                angulo_camara += cambio
                hardware.SERVOcam.duty_u16(pulso_barrido(angulo_camara))
        historial.append((ahora_ms, angulo_camara, rumbo_ahora))
        if len(historial) > 12:
            historial.pop(0)

        # Vigilancia lateral (una lectura cada 3 vueltas)
        vueltas += 1
        if vueltas % 3 == 0:
            lado = pared_cerca if pared_cerca is not None else lado_siguiente
            lateral = leer_lateral_izquierdo_cm() if lado == 'izquierda' else leer_lateral_derecho_cm()
            if pared_cerca is None:
                lado_siguiente = 'derecha' if lado == 'izquierda' else 'izquierda'
                if lateral is not None and lateral < 15:  # AJUSTAR EN PISTA: cm
                    pared_cerca = lado
                    print(f"APROX: pared {lado.upper()} a {lateral} cm -> no giramos hacia ella")
            elif lateral is not None and lateral >= 15:
                print(f"APROX: pared {lado.upper()} ya a {lateral} cm -> volvemos a seguir el pilar")
                pared_cerca = None

        # Chasis hacia el rumbo real del pilar (no hacia la camara). Pegados a
        # una pared, no dejamos girar hacia ella: como mucho, recto
        angulo_direccion = max(-25, min(rumbo_pilar, 25))
        if pared_cerca == 'izquierda':
            angulo_direccion = max(angulo_direccion, 0)   # nada a la izquierda
        elif pared_cerca == 'derecha':
            angulo_direccion = min(angulo_direccion, 0)   # nada a la derecha
        pulso_dir = hardware.Recto - (angulo_direccion * hardware.GANANCIA_KP_VISUAL_APROX)
        pulso_dir = int(max(hardware.Dcha, min(pulso_dir, hardware.Izda)))
        hardware.servoDireccion.duty_u16(pulso_dir)

        # Distancia con el TFmini (mismo eje que la camara)
        distancia = leer_tfmini()
        if distancia == 0:
            distancia = None  # una lectura de 0 cm no es una medida real: la tratamos como sin dato

        alineado = abs(rumbo_pilar) <= hardware.UMBRAL_ALINEACION_APROX
        if distancia is not None:
            ultima_distancia = distancia
            ultimo_alineado = alineado

        # w, h y base: datos para los pilares de 150 mm
        print(f"APROX t={time.ticks_diff(ahora_ms, t_inicio_ms)}ms id={color_id} x={objetivo.x_center} "
              f"w={objetivo.width} h={objetivo.height} base={objetivo.y_center + objetivo.height // 2} "
              f"err={error_px}px abs={rumbo_abs_filtrado:.1f} brujula={rumbo_ahora:.1f} rumbo={rumbo_pilar:.1f} "
              f"cam={angulo_camara:.1f}{' FIJA' if camara_fija else ''} dist={distancia} bloques={len(bloques)}")

        # Llegada
        if distancia is not None and (
                (distancia <= hardware.DISTANCIA_EVASION_CM and abs(error_px) <= 130)  # AJUSTAR EN PISTA: px
                or distancia <= hardware.DISTANCIA_EMERGENCIA_APROX_CM):
            hardware.servoTraccion.duty_u16(hardware.Para)
            print(f"APROXIMARSE_A_PILAR: LLEGADA a {distancia}cm, id={color_id}, "
                  f"rumbo={rumbo_pilar:.1f}, err={error_px}px, alineado={alineado}")
            return color_id, alineado

        # Velocidad: a tope solo con el chasis encarado; despacio si no, y
        # frenando por distancia en el tramo final (a 20 cm o menos, muy
        # despacio: entre dos lecturas el robot avanza sin saber cuanto le falta)
        cerca_de_parar = distancia is not None and distancia <= (hardware.DISTANCIA_EVASION_CM + hardware.MARGEN_FRENADO_APROX_CM)
        if distancia is not None and distancia <= 20:  # AJUSTAR EN PISTA: inicio del tramo muy lento
            hardware.servoTraccion.duty_u16(4550)  # AJUSTAR EN PISTA: muy lento (Para = 4900); que no se quede parado
        elif cerca_de_parar:
            hardware.servoTraccion.duty_u16(hardware.Avanza_lento)
        elif alineado:
            hardware.servoTraccion.duty_u16(hardware.Avanza_tope)
        else:
            hardware.servoTraccion.duty_u16(hardware.Avanza_lento)

        _comprobar_lineas()

        # Testigo LED: color del pilar que seguimos
        if color_id == 1:
            hardware.ledR.value(1)
            hardware.ledV.value(0)
        else:
            hardware.ledV.value(1)
            hardware.ledR.value(0)

        time.sleep_ms(20)