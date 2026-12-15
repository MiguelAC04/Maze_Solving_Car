"""Genera la presentación del proyecto en dos formatos a partir del mismo contenido:

    presentacion.html   para ver o presentar en el navegador (P = modo presentación)
    presentacion.pptx   editable en PowerPoint (cuadros de texto, tablas y formas nativas)

Uso:       python generar_presentacion.py
Requiere:  pip install python-pptx

El contenido de cada diapositiva está en la lista SLIDES. La ruta del laberinto de prueba
se calcula con el mismo planificador del proyecto (remote_conn_controller/maze_planner.py).
"""
import base64
import html
import json
import math
import re
import struct
import sys
from pathlib import Path

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.dml import MSO_LINE
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Emu, Inches, Pt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CAR_IMAGE = ROOT / "maze_car_top_view.png"
MAZE_FILE = ROOT / "remote_conn_controller" / "presets" / "spiral_user_maze.json"

sys.path.insert(0, str(ROOT / "remote_conn_controller"))
import maze_planner as mp  # noqa: E402

# ---------------- ESTILO ----------------
NAVY = "1F3A5F"
ACCENT = "3B6E8F"
TEXT = "2B2B2B"
MUTED = "6B7280"
LIGHT = "EEF2F6"
ROW_ALT = "F5F7FA"
GRID = "D5DCE4"
GOAL_FILL = "F4ECE1"
FONT = "Calibri"
MONO = "Consolas"

# Página de 13,333 x 7,5 pulgadas (16:9). En HTML, 1 pulgada = 96 px.
W, H = 13.333, 7.5
MX = 0.65                    # margen lateral
BODY_TOP, BODY_BOTTOM = 1.62, 6.85
COL_GAP, ROW_GAP, BLOCK_GAP = 0.4, 0.28, 0.2
FOOTER = "Carro solucionador de laberintos  |  Introducción a la Inteligencia Artificial"

# ---------------- LABERINTO DE PRUEBA ----------------
_maze_data = json.loads(MAZE_FILE.read_text(encoding="utf-8"))
MAZE = mp.MazeGrid.from_dict(_maze_data["maze"])
START = tuple(_maze_data["start"])
GOAL = tuple(_maze_data["goal"])
HEADING = mp.HEADING_NAMES.index(_maze_data["heading"])
ROUTE = mp.solve_astar(MAZE, START, GOAL)
ORDERS = mp.build_orders(MAZE, ROUTE, HEADING)
SAME_ROUTE = mp.solve_bfs(MAZE, START, GOAL) == ROUTE == mp.solve_dfs(MAZE, START, GOAL)


# ---------------- BLOQUES DE CONTENIDO ----------------
def bullets(items, size=15):
    return {"type": "bullets", "items": items, "size": size}


def text(value, size=15, color=TEXT, italic=False):
    return {"type": "text", "text": value, "size": size, "color": color, "italic": italic}


def table(header, rows, widths, size=12):
    return {"type": "table", "header": header, "rows": rows, "widths": widths, "size": size}


def code(lines, size=13):
    return {"type": "code", "lines": lines, "size": size}


def box(title=None, items=None, body=None, size=14):
    return {"type": "box", "title": title, "items": items, "text": body, "size": size}


def hsteps(steps, size=13):
    return {"type": "hsteps", "steps": steps, "size": size}


def vsteps(steps, size=14):
    return {"type": "vsteps", "steps": steps, "size": size}


def stats(items):
    return {"type": "stats", "items": items}


def image(path, caption=None, max_h=4.2):
    return {"type": "image", "path": path, "caption": caption, "max_h": max_h}


def maze(size, route=False, caption=None):
    return {"type": "maze", "size": size, "route": route, "caption": caption}


def placeholder(value, height):
    return {"type": "placeholder", "text": value, "height": height}


def empty(height):
    return {"type": "empty", "height": height}


# ---------------- CONTENIDO ----------------
ORDER_SUMMARY = mp.orders_summary(ORDERS)

SLIDES = [
    # 1. Portada
    {
        "kind": "cover",
        "title": "Carro autónomo para la solución de laberintos",
        "subtitle": "Planificación de rutas en el computador y corrección de errores en el vehículo",
        "lines": ["Introducción a la Inteligencia Artificial", "Universidad Nacional de Colombia"],
        "authors": "[Nombres de los integrantes]",
        "date": "[Fecha]",
        "notes": "Presentar el proyecto, el curso y los integrantes. Objetivo general: un carro de dos "
                 "ruedas que recorre un laberinto de 4 × 4 celdas siguiendo una ruta calculada por el "
                 "computador, y que corrige por su cuenta los errores al ejecutar cada orden.",
    },
    # 2. Introducción y contexto
    {
        "section": "2. Introducción y contexto del problema",
        "title": "El problema: recorrer un laberinto conocido",
        "rows": [[
            (0.57, [bullets([
                "Laberinto de **4 × 4 celdas** de 40 cm (160 × 160 cm), con paredes rectas que se unen en ángulo recto.",
                "El carro parte de una celda de inicio y debe llegar a la celda meta **sin tocar paredes** y por la ruta con menos celdas.",
                "El mapa se dibuja en el computador antes del recorrido, por lo que el carro no necesita explorar.",
                "El carro solo mide la distancia a la pared más cercana a la izquierda, al frente y a la derecha. Con esas tres lecturas no puede saber en qué celda está.",
                "La misma orden no produce siempre el mismo movimiento: las ruedas deslizan sobre el piso liso, la velocidad cambia con la batería y un giro puede terminar desviado algunos grados.",
            ])]),
            (0.43, [maze(3.9, route=False, caption="Laberinto de prueba usado en el proyecto.")]),
        ]],
        "notes": "Describir el laberinto y el objetivo. Resaltar las dos dificultades: el carro no sabe en "
                 "qué celda está, solo ve tres distancias, y sus movimientos no son exactos. Por eso el "
                 "computador decide la ruta y el carro corrige la ejecución de cada orden.",
    },
    {
        "section": "2. Introducción y contexto del problema",
        "title": "Dos niveles de decisión",
        "rows": [
            [
                (0.5, [box("El computador decide", items=[
                    "Guarda el mapa y la posición que cree que tiene el carro: celda y orientación.",
                    "Busca la ruta con BFS, DFS o A* y la convierte en órdenes: avanzar n celdas, girar a la izquierda, a la derecha o dar media vuelta.",
                    "Cada orden incluye las lecturas que el carro debería observar al terminarla.",
                    "Compara las lecturas finales con el mapa. Si no coinciden, corrige la posición y calcula una ruta nueva.",
                ])]),
                (0.5, [box("El carro ejecuta y corrige", items=[
                    "Recibe una orden a la vez por Bluetooth y confirma que llegó completa.",
                    "Durante la orden lee sus sensores muchas veces por segundo.",
                    "Corrige por su cuenta: se mantiene centrado en el pasillo, se detiene a la distancia indicada y se endereza después de cada giro.",
                    "Al terminar, responde con sus lecturas finales.",
                ])]),
            ],
            [(1.0, [hsteps([
                ("1. Percibir", "Leer las tres distancias al terminar cada orden"),
                ("2. Actualizar el modelo", "Comparar las lecturas con las paredes que predice el mapa"),
                ("3. Decidir", "Mantener el plan o replanificar desde la posición corregida"),
                ("4. Actuar", "Enviar la siguiente orden al carro"),
            ])])],
        ],
        "notes": "El computador es el nivel deliberativo: tiene el mapa, planifica y estima la posición. "
                 "El carro es el nivel reactivo: dentro de cada orden reacciona a sus sensores. El ciclo "
                 "de abajo se repite con cada orden hasta llegar a la meta.",
    },
    {
        "section": "2. Introducción y contexto del problema",
        "title": "El carro como agente inteligente",
        "rows": [
            [
                (0.5, [table(["PEAS", "En este proyecto"], [
                    ["Desempeño", "Llegar del inicio a la meta sin tocar paredes, por la ruta con menos celdas"],
                    ["Entorno", "Laberinto conocido de 4 × 4, pasillos de 40 cm, paredes en ángulo recto, piso liso"],
                    ["Actuadores", "Dos motores DC, uno por rueda, controlados por un puente H L298N"],
                    ["Sensores", "Tres sensores ultrasónicos HC-SR04: izquierda, frente y derecha"],
                ], [0.3, 0.7], size=13)]),
                (0.5, [table(["Propiedad del entorno", "Valor"], [
                    ["Observabilidad", "Parcial: solo tres distancias, no la celda"],
                    ["Determinismo", "Estocástico: la misma orden da resultados distintos"],
                    ["Episodios", "Secuencial: cada movimiento afecta a los siguientes"],
                    ["Dinámica", "Estático: el laberinto no cambia"],
                    ["Estados y acciones", "Discretos al planificar, continuos al conducir"],
                    ["Agentes", "Uno solo"],
                    ["Conocimiento", "Conocido: el mapa se da antes del recorrido"],
                ], [0.4, 0.6], size=13)]),
            ],
            [(1.0, [box(body="**Agente basado en modelos y orientado a metas.** Como el entorno es parcialmente "
                             "observable, el agente necesita un modelo interno: tres distancias no identifican la "
                             "celda, pero el mapa, la posición anterior y la última acción sí lo permiten.")])],
        ],
        "notes": "Presentar la descripción PEAS y las propiedades del entorno. Las dos propiedades que más "
                 "influyen en el diseño son la observabilidad parcial, que obliga a mantener un modelo, y el "
                 "comportamiento estocástico, que obliga a corregir durante la ejecución.",
    },
    {
        "section": "2. Introducción y contexto del problema",
        "title": "El vehículo",
        "rows": [[
            (0.47, [
                table(["Componente", "Cant.", "Función"], [
                    ["Arduino Nano V3", "1", "Computador a bordo del carro"],
                    ["HC-06", "1", "Enlace Bluetooth con el PC"],
                    ["L298N", "1", "Sentido, potencia y frenado de los motores"],
                    ["Motores DC con reductora", "2", "Uno por rueda"],
                    ["HC-SR04", "3", "Distancia a las paredes"],
                    ["Baterías 18650", "2", "Alimentación"],
                ], [0.42, 0.12, 0.46], size=12),
                bullets([
                    "Mide 23 × 16 cm. Las ruedas motrices están en el tercio trasero y una rueda loca lo apoya adelante.",
                    "Gira alrededor del eje trasero: sus esquinas delanteras describen un radio de unos 18,8 cm. En un pasillo de 40 cm queda cerca de **1 cm** de margen.",
                    "Por eso se detiene con el sensor frontal a unos **8 cm** de la pared antes de girar.",
                ], size=13),
            ]),
            (0.53, [image(CAR_IMAGE, caption="Vista superior de la distribución de componentes.", max_h=3.6)]),
        ]],
        "notes": "Presentar los componentes. Explicar por qué girar es delicado: como el carro gira sobre el "
                 "eje trasero, las esquinas delanteras barren un círculo casi del ancho del pasillo. Esa "
                 "restricción explica la distancia de parada de 8 cm frente a las paredes.",
    },
    {
        "section": "2. Introducción y contexto del problema",
        "title": "La decisión del computador: un problema de búsqueda",
        "rows": [[
            (0.45, [table(["Componente", "Definición"], [
                ["Estados", "Las 16 celdas (x, y), con x, y entre 0 y 3"],
                ["Estado inicial", "Celda de inicio, o la posición corregida al replanificar"],
                ["Acciones", "Moverse a la celda vecina al norte, este, sur u oeste si no hay pared"],
                ["Transición", "Norte: (x, y+1). Este: (x+1, y). Sur: (x, y−1). Oeste: (x−1, y)"],
                ["Prueba de meta", "La celda actual es la celda meta"],
                ["Costo", "1 por celda recorrida"],
            ], [0.33, 0.67], size=12)]),
            (0.55, [
                table(["Algoritmo", "Estrategia", "¿Óptimo?"], [
                    ["BFS", "No informada. Cola FIFO: explora por niveles de distancia", "Sí, con costos iguales"],
                    ["DFS", "No informada. Pila LIFO: sigue un pasillo hasta el fondo y retrocede", "No"],
                    ["A*", "Informada. Cola de prioridad ordenada por f(n) = g(n) + h(n)", "Sí"],
                ], [0.17, 0.58, 0.25], size=12),
                bullets([
                    "Heurística de A*: distancia Manhattan |x − x_meta| + |y − y_meta|. Las paredes solo alargan la ruta, así que nunca sobreestima el costo (es admisible y consistente).",
                    "Los tres algoritmos son completos y no expanden una celda dos veces.",
                    "La ruta se traduce después en órdenes para el carro. Los giros no suman costo.",
                ], size=13),
            ]),
        ]],
        "notes": "Formular la planificación como problema de búsqueda sobre un grafo de 16 nodos. El "
                 "planificador supone que cada movimiento termina exactamente en la celda siguiente; como "
                 "eso no siempre ocurre, el carro corrige y el computador verifica.",
    },
    # 3. Metodología
    {
        "section": "3. Metodología",
        "title": "Etapas de construcción",
        "rows": [[(1.0, [vsteps([
            ("Estructura básica",
             "Control manual por Bluetooth, lectura de los tres sensores y un primer modo autónomo de "
             "seguimiento de paredes (regla de la mano derecha), con movimiento continuo y tiempos fijos."),
            ("Movimiento secuencial por pulsos",
             "El avance continuo se reemplazó por pulsos cortos con frenado eléctrico, para ralentizar el "
             "carro y leer los sensores con el carro detenido."),
            ("Arquitectura computador–carro con parámetros fijos",
             "El computador planifica la ruta y envía órdenes simples (N, L, R, U). El carro las ejecuta "
             "siempre de la misma manera y reporta sus lecturas para verificar la posición."),
            ("Corrección de errores",
             "Cada orden incluye las lecturas esperadas. El carro corrige su trayectoria antes de cada "
             "pulso y se alinea con las paredes después de cada giro."),
        ], size=15)])]],
        "notes": "Dar una vista general del proceso antes de detallar cada etapa. Cada etapa respondió a un "
                 "problema observado en la anterior.",
    },
    {
        "section": "3. Metodología",
        "title": "Versión inicial: ejecución con parámetros fijos",
        "rows": [[
            (0.58, [bullets([
                "El computador enviaba una letra por acción: **N** avanzar una celda, **L** / **R** girar 90°, **U** media vuelta.",
                "Avanzar una celda era siempre **8 pulsos**: 5 rápidos y 3 lentos, calibrados para sumar unos 40 cm.",
                "Un giro de 90° era siempre igual: ruedas en sentidos opuestos durante **300 ms** a PWM 210 (600 ms para media vuelta).",
                "El centrado aplicaba un sesgo fijo de ±25 PWM cuando la diferencia entre izquierda y derecha superaba 3 cm, o cuando una pared estaba a menos de 5 cm.",
                "Los sensores servían para **verificar**: el avance se detenía si la pared frontal estaba a 8 cm o menos, y el computador comparaba las lecturas finales con el mapa para detectar si el carro se había pasado o quedado corto.",
            ], size=15)]),
            (0.42, [
                code([
                    "// Firmware inicial: parámetros fijos",
                    "CELL_FAST_PULSES = 5    // pulsos rápidos",
                    "CELL_SLOW_PULSES = 3    // pulsos lentos",
                    "TURN_PWM         = 210",
                    "TURN_90_MS       = 300  // giro de 90°",
                    "STEER_BIAS       = 25   // centrado",
                    "FRONT_STOP_CM    = 8    // parada",
                ], size=13),
                box(body="**Supuesto de esta versión:** si los parámetros están bien calibrados, cada orden "
                         "produce siempre el mismo movimiento."),
            ]),
        ]],
        "notes": "Explicar que en esta versión el carro actuaba en lazo abierto: los movimientos dependían "
                 "solo de constantes en el código. Los sensores se usaban como verificación y como freno de "
                 "seguridad, pero no para ajustar el movimiento.",
    },
    {
        "section": "3. Metodología",
        "title": "Movimiento secuencial por pulsos",
        "rows": [
            [(1.0, [hsteps([
                ("Impulso", "25 ms a PWM 240 para vencer la fricción estática"),
                ("Avance", "80 ms a PWM 100"),
                ("Freno eléctrico", "50 ms con los terminales del motor unidos"),
                ("Reposo", "40 ms para que el carro quede quieto"),
                ("Lectura", "Mediana de tres mediciones por sensor"),
            ])])],
            [
                (0.5, [bullets([
                    "Cada desplazamiento hacia adelante o hacia atrás se compone de pulsos cortos. El carro avanza más despacio y cada paso es pequeño y medible.",
                    "Pulso rápido: unos 6 cm. Pulso lento (impulso 180, avance 70): unos 3 cm, para los últimos 12 cm y para retroceder.",
                    "El freno eléctrico detiene las ruedas casi de inmediato y evita que el carro se deslice sobre el piso liso.",
                ], size=14)]),
                (0.5, [bullets([
                    "Las distancias se leen con el carro detenido. La mediana de tres mediciones descarta ecos erróneos aislados.",
                    "Los tres sensores se leen uno tras otro para que sus ecos no se mezclen.",
                    "Cada espera revisa si llegó una orden de parada, de modo que cualquier movimiento se puede interrumpir.",
                ], size=14)]),
            ],
        ],
        "notes": "Recorrer el ciclo de un pulso de izquierda a derecha. La idea central es ralentizar el carro "
                 "y convertir el movimiento en pasos discretos, con una lectura de sensores al final de cada "
                 "uno. Esto es lo que más adelante permite corregir en cada paso.",
    },
    {
        "section": "3. Metodología",
        "title": "Por qué fue necesaria la corrección de errores",
        "rows": [[
            (0.57, [bullets([
                "La respuesta de los motores varía: la misma potencia durante el mismo tiempo no produce siempre el mismo desplazamiento.",
                "La distancia recorrida depende del nivel de la batería y del agarre de las ruedas sobre el piso.",
                "Los giros por tiempo terminan algunos grados desviados, y el error se acumula de un giro al siguiente.",
                "Un carro inclinado se acerca a una pared mientras avanza. Con cerca de 1 cm de margen al girar, un desvío pequeño basta para tocarla.",
                "Los sensores laterales pueden detectar el extremo de una pared o una esquina donde el mapa indica una abertura (lecturas de 15 a 25 cm).",
            ], size=15)]),
            (0.43, [
                box("Consecuencia", body="El entorno es estocástico. Verificar la posición al final de cada "
                                         "orden detecta el error, pero no lo evita."),
                box("Decisión", body="Usar los sensores durante la ejecución: cada orden indica qué lecturas "
                                     "se esperan y el carro se corrige con cada paso."),
            ]),
        ]],
        "notes": "Describir los problemas observados con la versión de parámetros fijos. Cerrar con la "
                 "decisión de diseño: pasar de verificar al final a corregir durante la ejecución.",
    },
    {
        "section": "3. Metodología",
        "title": "Corrección de errores: órdenes con lecturas esperadas",
        "rows": [
            [
                (0.44, [code([
                    "@N3,L16,C8,R16",
                    "  Avanzar 3 celdas, mantener 16 cm a",
                    "  cada pared lateral y detenerse cuando",
                    "  el frente lea 8 cm.",
                    "",
                    "@R,L16,C48,R-",
                    "  Girar a la derecha. Al terminar, esperar",
                    "  la pared izquierda a 16 cm, el frente",
                    "  a 48 cm y nada a la derecha.",
                ], size=13)]),
                (0.56, [
                    table(["Campo", "Tramo recto (N<celdas>)", "Giro (L, R, U)"], [
                        ["L / R", "Distancia a mantener a esa pared lateral", "Lectura lateral esperada después del giro"],
                        ["C", "Lectura frontal a la que debe detenerse", "Lectura frontal esperada después del giro"],
                    ], [0.14, 0.43, 0.43], size=12),
                    text("Un guion (-) indica que no se espera pared o que está a más de 100 cm.", size=13, color=MUTED),
                ]),
            ],
            [
                (0.5, [box("Cálculo en el computador", items=[
                    "Lateral: (40 − 8) / 2 = **16 cm**, porque los sensores laterales están separados unos 8 cm.",
                    "Frontal: **8 cm** más 40 cm por cada celda abierta adelante.",
                    "Los avances consecutivos se unen en una sola orden de hasta 8 celdas.",
                ], size=13)]),
                (0.5, [box("Prueba de coincidencia en el carro", items=[
                    "Frente dentro de ±12 cm del valor esperado.",
                    "Cada pared lateral esperada a no más de 8 cm por encima de su valor.",
                    "Con dos paredes, izquierda + derecha dentro de ±4 cm del ancho esperado. Esa suma solo depende de la inclinación del carro.",
                ], size=13)]),
            ],
        ],
        "notes": "Explicar el formato de las órdenes. La diferencia con la versión inicial es que el carro "
                 "ya no recibe solo qué hacer, sino también qué debería ver. Con esa información puede "
                 "corregirse sin consultar al computador.",
    },
    {
        "section": "3. Metodología",
        "title": "Corrección de errores en los tramos rectos",
        "rows": [[
            (0.57, [vsteps([
                ("Alinear antes de avanzar",
                 "Si izquierda + derecha supera el ancho esperado, el carro está en diagonal y rota hasta quedar "
                 "recto entre las paredes. Si no tiene paredes laterales, se alinea con la pared frontal."),
                ("Mantener el carril en cada pulso",
                 "Antes de cada pulso calcula el error lateral e (cm) con las paredes que ve y ajusta la "
                 "potencia de cada rueda."),
                ("Detenerse en el objetivo",
                 "Con la pared frontal a 60 cm o menos, la distancia restante es la lectura frontal menos el "
                 "objetivo. Si no, cuenta pulsos. Usa pulsos lentos en los últimos 12 cm y nunca se acerca a "
                 "menos de 6 cm."),
            ], size=14)]),
            (0.43, [
                code(["corrección = 6·e + 8·Δe   [PWM]", "límite      = ±40 PWM"], size=14),
                bullets([
                    "El término proporcional (6 PWM por cm) lleva el carro al centro. El término de cambio (8 PWM por cm de variación) amortigua la corrección y evita el zigzag.",
                    "Los sensores laterales están unos 11 cm delante del eje trasero, así que una inclinación también aparece como error. Al corregir el error se corrige la orientación.",
                    "Solo se usan las paredes visibles en ese momento, por lo que los huecos no afectan.",
                    "Límite de seguridad: 16 pulsos por celda.",
                ], size=13),
            ]),
        ]],
        "notes": "Explicar los tres pasos de un tramo recto. La corrección lateral es un control proporcional "
                 "derivativo: actúa según el error y según cuánto cambió desde el pulso anterior. La parada "
                 "usa la pared frontal como referencia porque es la medida más precisa.",
    },
    {
        "section": "3. Metodología",
        "title": "Corrección de errores en los giros",
        "rows": [[
            (0.57, [vsteps([
                ("Hacer espacio",
                 "Si el frente lee menos de 8 cm, retrocede con pulsos lentos (hasta 4) para que las esquinas "
                 "no toquen la pared."),
                ("Girar", "Rota durante el tiempo calibrado: 300 ms para 90°, el doble para media vuelta."),
                ("Escuadrarse con las paredes",
                 "Rota en pasos de 6 a 8°, primero a la derecha y luego a la izquierda, y encuentra el rango de "
                 "orientaciones en el que las paredes esperadas coinciden. Se detiene en el centro de ese "
                 "rango. Máximo 8 pasos por lado."),
                ("Reportar",
                 "Si no encuentra coincidencia, vuelve a la orientación inicial y envía un aviso (NOTE). Sin "
                 "paredes al alcance, el siguiente tramo recto corrige la orientación."),
            ], size=14)]),
            (0.43, [
                box("Principio del escuadrado", body="Una pared plana devuelve el eco casi a la misma distancia "
                    "hasta que el sensor se inclina entre 30 y 45° respecto a ella. Ese rango de orientaciones "
                    "está centrado en la orientación recta, así que su punto medio es la orientación correcta."),
                bullets([
                    "El error de cada giro se corrige antes de pasar a la siguiente orden, así que no se acumula.",
                    "Costo: la búsqueda tarda entre 2 y 5 s por giro.",
                ], size=14),
            ]),
        ]],
        "notes": "Explicar el giro en cuatro pasos. El escuadrado reemplaza la confianza en un tiempo fijo "
                 "por una búsqueda guiada por los sensores.",
    },
    {
        "section": "3. Metodología",
        "title": "Verificación en el computador y comunicación confiable",
        "rows": [[
            (0.52, [box("Localización después de cada tramo recto", items=[
                "Una lectura menor a 28 cm cuenta como pared. El patrón (izquierda, frente, derecha) se compara con el que predice el mapa.",
                "Si coincide, el plan continúa.",
                "Si coincide con la celda anterior o la siguiente de la ruta, y el patrón tiene una o dos paredes, toma una segunda lectura. Si la confirma, corrige la posición y **replanifica**.",
                "Si no coincide con ninguna celda cercana, **pausa** el recorrido para que una persona acomode el carro.",
                "Los patrones ambiguos (todo abierto o todo pared) nunca cambian la posición.",
            ], size=13)]),
            (0.48, [box("Entrega de órdenes", items=[
                "Respuestas del carro: `ACK:START`, `ACK:DONE` con las lecturas finales, `ACK:STOP` y `ACK:ERR`.",
                "Sin `ACK:START` en 0,8 s, o con `ACK:ERR`, la orden se reenvía hasta 3 veces. Una orden no se ejecuta dos veces porque, mientras la cumple, el carro solo atiende la parada.",
                "Una respuesta solo cuenta si corresponde a la acción enviada.",
                "Parada de emergencia: el comando S se envía dos veces, con 60 ms de separación.",
            ], size=13)]),
        ]],
        "notes": "La corrección del carro se complementa con la del computador: si el carro se pasa o se "
                 "queda corto una celda, el computador lo detecta con el patrón de paredes y replanifica. La "
                 "comunicación con confirmaciones evita perder o duplicar órdenes.",
    },
    # 4. Resultados
    {
        "section": "4. Resultados principales",
        "title": "Plan generado para el laberinto de prueba",
        "rows": [[
            (0.4, [maze(4.3, route=True)]),
            (0.6, [
                bullets([
                    f"Inicio en {START} mirando al norte. Meta en {GOAL}.",
                    f"Ruta de **{len(ROUTE) - 1} celdas**."
                    + (" En este laberinto BFS, DFS y A* encuentran la misma ruta." if SAME_ROUTE else ""),
                    f"La ruta se convierte en **{len(ORDERS)} órdenes** (`{ORDER_SUMMARY}`). Cada una indica la acción y las lecturas que el carro debe observar al terminarla:",
                ], size=15),
                code([o.to_line() for o in ORDERS], size=11),
            ]),
        ]],
        "notes": "Mostrar el resultado del planificador sobre el laberinto real: la ruta, la lista de órdenes "
                 "y cómo cada orden lleva sus lecturas esperadas.",
    },
    {
        "section": "4. Resultados principales",
        "title": "De la ejecución fija a la corrección en cada paso",
        "rows": [[(1.0, [table(["Aspecto", "Versión inicial", "Versión final"], [
            ["Orden enviada", "Una letra: N, L, R o U", "Línea con la acción y las lecturas esperadas, por ejemplo @N3,L16,C8,R16"],
            ["Tramo recto", "Una orden por celda, siempre 8 pulsos", "Tramos de hasta 8 celdas. Distancia medida con la pared frontal o, sin ella, conteo de pulsos"],
            ["Centrado", "Sesgo fijo de ±25 PWM", "Corrección proporcional al error y a su cambio, hasta ±40 PWM"],
            ["Giros", "Tiempo fijo de 300 ms", "Tiempo calibrado y escuadrado con las paredes esperadas"],
            ["Antes de girar", "Sin comprobación", "Retrocede si el frente está a menos de 8 cm"],
            ["Papel de los sensores", "Detener ante la pared y verificar al final", "Corregir antes de cada pulso y después de cada giro"],
            ["Comunicación", "Solo confirmación al terminar (ACK:DONE)", "ACK:START y ACK:DONE, reenvío hasta 3 veces"],
        ], [0.2, 0.33, 0.47], size=13)])]],
        "notes": "Resumir la evolución. Al principio el carro intentaba ejecutar cada acción perfectamente con "
                 "parámetros fijos y usaba los sensores solo para detectar errores. La versión final usa los "
                 "mismos sensores para corregir en cada paso.",
    },
    {
        "section": "4. Resultados principales",
        "title": "Resultados en simulación",
        "rows": [
            [(1.0, [stats([
                ("Versión con parámetros fijos", "3 a 8", "contactos con paredes por recorrido"),
                ("Versión con corrección de errores", "0", "contactos con paredes; error final de 4 cm o menos"),
            ])])],
            [
                (0.58, [bullets([
                    "Modelo computacional del carro, sus sensores y el laberinto, que ejecuta el firmware sin modificaciones.",
                    "Laberinto de prueba con errores iniciales deliberados de 4 cm y 12°.",
                    "Variación de ±15 % en la longitud de los pulsos y de ±12 % en el ángulo de giro.",
                    "Estas cifras provienen del modelo, no del carro real. Las constantes se ajustaron en simulación y deben calibrarse en el carro.",
                ], size=14)]),
                (0.42, [placeholder("[Espacio para los resultados de las pruebas con el carro real]", 1.9)]),
            ],
        ],
        "notes": "Presentar las cifras de simulación y aclarar sus condiciones. Si se hicieron pruebas con el "
                 "carro real, describirlas en el recuadro de la derecha.",
    },
    # 5. Conclusiones
    {
        "section": "5. Conclusiones",
        "title": "Conclusiones",
        "rows": [[(1.0, [bullets([
            "Separar el problema en dos niveles funcionó: el computador resuelve la ruta con búsqueda sobre un modelo discreto de 16 celdas, y el carro absorbe los errores continuos del movimiento.",
            "Ejecutar órdenes con parámetros fijos supone un entorno determinista. En el carro real la misma orden produce movimientos distintos y los errores se acumulan.",
            "El movimiento por pulsos con frenado eléctrico hizo el avance lento y medible, y permitió leer los sensores con el carro quieto. Esa fue la base para corregir en cada paso.",
            "Incluir en cada orden las lecturas esperadas cambió el papel de los sensores: pasaron de verificar el resultado a guiar la ejecución.",
            "Comparar las lecturas con el mapa permite al computador corregir la posición estimada y replanificar cuando el carro se pasa o se queda corto.",
            "Limitaciones: sin encoders ni giroscopio, la orientación depende de las paredes. El escuadrado tarda de 2 a 5 s por giro y las aberturas son difíciles de distinguir. Un giroscopio (MPU6050) o encoders en las ruedas son la mejora natural.",
        ], size=16)])]],
        "notes": "Cerrar con las lecciones principales y las limitaciones conocidas.",
    },
    # 6. Trabajo opcional
    {
        "section": "6. Trabajo opcional",
        "title": "Trabajo opcional",
        "rows": [[
            (0.5, [bullets([
                "Interfaz gráfica: editor de laberintos, selección de inicio, meta y orientación, y guardado de laberintos predefinidos.",
                "Comparación de tres algoritmos de búsqueda (BFS, DFS y A*) sobre el mismo laberinto.",
                "Modo de simulación para probar el plan sin el carro.",
                "Ejecución paso a paso, pausa y parada de emergencia desde la interfaz.",
            ], size=16)]),
            (0.5, [bullets([
                "Conducción manual por teclado, con corte de seguridad si no llegan comandos en 0,4 s y ajustes finos de 5°.",
                "Localización por sensores y replanificación automática.",
                "Ejecución desde la línea de comandos, con opción de solo planificar.",
                "Detección automática del puerto Bluetooth en Windows.",
            ], size=16)]),
        ]],
        "notes": "Mencionar las funciones adicionales al objetivo básico. Ajustar esta lista según lo que el "
                 "curso considere trabajo opcional.",
    },
    # 7. Declaración de uso de IA (en blanco)
    {
        "section": "7. Declaración de uso de IA",
        "title": "Declaración de uso de inteligencia artificial",
        "rows": [[(1.0, [empty(4.9)])]],
        "notes": "",
    },
]


# =====================================================================================
#  ESTIMACIÓN DE ALTURAS (pulgadas). La usa el archivo .pptx para ubicar los bloques.
# =====================================================================================
MARKUP = re.compile(r"(\*\*.+?\*\*|`.+?`)")
CHAR_EM = 0.5        # ancho medio de un carácter de Calibri, en em (conservador)
LINE_EM = 1.22       # alto de línea de Calibri con interlineado sencillo


def plain(value):
    return MARKUP.sub(lambda m: m.group(0).strip("*`"), value)


def lh(pt):
    return pt * LINE_EM / 72


def n_lines(value, width, pt, em=CHAR_EM):
    per_line = max(1, int(width * 72 / (pt * em) * 0.93))
    return sum(max(1, math.ceil(len(part) / per_line)) for part in plain(value).split("\n"))


BULLET_INDENT = 0.26
TB_MARGIN_X, TB_MARGIN_Y = 0.05, 0.04


def bullets_height(items, width, pt):
    total = 2 * TB_MARGIN_Y
    for item in items:
        total += n_lines(item, width - 2 * TB_MARGIN_X - BULLET_INDENT, pt) * lh(pt) + pt * 0.4 / 72
    return total


def table_row_heights(block, width):
    pt = block["size"]
    heights = []
    for row in [block["header"]] + block["rows"]:
        lines = max(n_lines(cell, width * ratio - 0.18, pt) for cell, ratio in zip(row, block["widths"]))
        heights.append(max(0.32, lines * lh(pt) + 0.12))
    return heights


def box_layout(block, width):
    pt = block["size"]
    inner = width - 0.42
    title_h = lh(pt + 1) + 0.06 if block["title"] else 0
    if block["items"]:
        body_h = bullets_height(block["items"], inner, pt)
    else:
        body_h = n_lines(block["text"], inner - 2 * TB_MARGIN_X, pt) * lh(pt) + 2 * TB_MARGIN_Y
    return title_h, body_h, title_h + body_h + 0.3


def hsteps_layout(block, width):
    n = len(block["steps"])
    arrow = 0.34
    bw = (width - (n - 1) * arrow) / n
    pt = block["size"]
    h = max(lh(pt + 1) * n_lines(t, bw - 0.24, pt + 1) + 0.05 + lh(pt) * n_lines(d, bw - 0.24, pt)
            for t, d in block["steps"]) + 0.3
    return bw, arrow, h


VSTEP_CIRCLE, VSTEP_TEXT_X, VSTEP_GAP = 0.42, 0.62, 0.16


def vstep_heights(block, width):
    pt = block["size"]
    tw = width - VSTEP_TEXT_X - 2 * TB_MARGIN_X
    return [max(VSTEP_CIRCLE + 0.05, lh(pt + 1) * n_lines(t, tw, pt + 1) + 0.04
                + lh(pt) * n_lines(d, tw, pt) + 2 * TB_MARGIN_Y) for t, d in block["steps"]]


def png_size(path):
    with open(path, "rb") as f:
        head = f.read(24)
    return struct.unpack(">II", head[16:24])


def image_layout(block, width):
    pw, ph = png_size(block["path"])
    w = width
    h = w * ph / pw
    if h > block["max_h"]:
        h = block["max_h"]
        w = h * pw / ph
    cap = lh(11) + 0.1 if block["caption"] else 0
    return w, h, h + cap


def block_height(block, width):
    t = block["type"]
    if t == "bullets":
        return bullets_height(block["items"], width, block["size"])
    if t == "text":
        return n_lines(block["text"], width - 2 * TB_MARGIN_X, block["size"]) * lh(block["size"]) + 2 * TB_MARGIN_Y
    if t == "table":
        return sum(table_row_heights(block, width))
    if t == "code":
        return len(block["lines"]) * block["size"] * 1.2 / 72 + 0.3
    if t == "box":
        return box_layout(block, width)[2]
    if t == "hsteps":
        return hsteps_layout(block, width)[2]
    if t == "vsteps":
        return sum(vstep_heights(block, width)) + VSTEP_GAP * (len(block["steps"]) - 1)
    if t == "stats":
        return 1.75
    if t == "image":
        return image_layout(block, width)[2]
    if t == "maze":
        return block["size"] + (lh(11) + 0.1 if block["caption"] else 0)
    if t in ("placeholder", "empty"):
        return block["height"]
    raise ValueError(t)


# =====================================================================================
#  POWERPOINT
# =====================================================================================
def rgb(hex_value):
    return RGBColor.from_string(hex_value)


def segments(value):
    """Divide '**negrita**' y '`código`' en tramos (texto, negrita, cursiva, código)."""
    out = []
    for part in MARKUP.split(value):
        if not part:
            continue
        if part.startswith("**"):
            out.append((part[2:-2], True, False, False))
        elif part.startswith("`"):
            out.append((part[1:-1], False, False, True))
        else:
            out.append((part, False, False, False))
    return out


def add_runs(paragraph, value, pt, color=TEXT, bold=False, italic=False, font=FONT):
    for chunk, b, i, mono in segments(value):
        run = paragraph.add_run()
        run.text = chunk
        run.font.name = MONO if mono else font
        run.font.size = Pt(pt - 1 if mono else pt)
        run.font.bold = bold or b
        run.font.italic = italic or i
        run.font.color.rgb = rgb(NAVY if mono else color)


def set_bullet(paragraph, indent):
    pPr = paragraph._p.get_or_add_pPr()
    pPr.set("marL", str(int(Inches(indent))))
    pPr.set("indent", str(-int(Inches(indent))))
    clr = pPr.makeelement(qn("a:buClr"), {})
    clr.append(clr.makeelement(qn("a:srgbClr"), {"val": ACCENT}))
    pPr.append(clr)
    pPr.append(pPr.makeelement(qn("a:buFont"), {"typeface": "Arial"}))
    pPr.append(pPr.makeelement(qn("a:buChar"), {"char": "•"}))


def textbox(slide, x, y, w, h, anchor=MSO_ANCHOR.TOP):
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.auto_size = None
    tf.margin_left = tf.margin_right = Inches(TB_MARGIN_X)
    tf.margin_top = tf.margin_bottom = Inches(TB_MARGIN_Y)
    tf.vertical_anchor = anchor
    return tb, tf


def paragraph(tf, first):
    return tf.paragraphs[0] if first else tf.add_paragraph()


def rect(slide, x, y, w, h, fill=None, line=None, shape=MSO_SHAPE.RECTANGLE, line_w=0.75):
    s = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    if fill:
        s.fill.solid()
        s.fill.fore_color.rgb = rgb(fill)
    else:
        s.fill.background()
    if line:
        s.line.color.rgb = rgb(line)
        s.line.width = Pt(line_w)
    else:
        s.line.fill.background()
    s.shadow.inherit = False
    return s


def line(slide, x1, y1, x2, y2, color, width_pt, square_cap=False):
    c = slide.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1), Inches(x2), Inches(y2))
    c.line.color.rgb = rgb(color)
    c.line.width = Pt(width_pt)
    style = c._element.find(qn("p:style"))      # el estilo por defecto añade sombra
    if style is not None:
        c._element.remove(style)
    if square_cap:
        c.line._get_or_add_ln().set("cap", "sq")
    return c


def write_bullets(tf, items, pt):
    for i, item in enumerate(items):
        p = paragraph(tf, i == 0)
        add_runs(p, item, pt)
        p.space_after = Pt(pt * 0.4)
        set_bullet(p, BULLET_INDENT)


def pptx_block(slide, block, x, y, w, h):
    t = block["type"]
    if t == "bullets":
        _, tf = textbox(slide, x, y, w, h)
        write_bullets(tf, block["items"], block["size"])

    elif t == "text":
        _, tf = textbox(slide, x, y, w, h)
        add_runs(tf.paragraphs[0], block["text"], block["size"], color=block["color"], italic=block["italic"])

    elif t == "table":
        heights = table_row_heights(block, w)
        rows = [block["header"]] + block["rows"]
        frame = slide.shapes.add_table(len(rows), len(block["header"]), Inches(x), Inches(y), Inches(w), Inches(h))
        tbl = frame.table
        tbl.first_row = True
        tbl.horz_banding = False
        total = int(Inches(w))
        widths = [int(total * r) for r in block["widths"]]
        widths[-1] = total - sum(widths[:-1])
        for i, cw in enumerate(widths):
            tbl.columns[i].width = Emu(cw)
        for r, row in enumerate(rows):
            tbl.rows[r].height = Inches(heights[r])
            for c, value in enumerate(row):
                cell = tbl.cell(r, c)
                cell.margin_left = cell.margin_right = Inches(0.08)
                cell.margin_top = cell.margin_bottom = Inches(0.05)
                cell.vertical_anchor = MSO_ANCHOR.MIDDLE
                cell.fill.solid()
                cell.fill.fore_color.rgb = rgb(NAVY if r == 0 else (ROW_ALT if r % 2 == 0 else "FFFFFF"))
                p = cell.text_frame.paragraphs[0]
                if r == 0:
                    add_runs(p, value, block["size"], color="FFFFFF", bold=True)
                else:
                    add_runs(p, value, block["size"], color=NAVY if c == 0 else TEXT, bold=(c == 0))

    elif t == "code":
        s = rect(slide, x, y, w, h, fill="F3F4F6")
        tf = s.text_frame
        tf.word_wrap = True
        tf.margin_left = tf.margin_right = Inches(0.16)
        tf.margin_top = tf.margin_bottom = Inches(0.12)
        tf.vertical_anchor = MSO_ANCHOR.TOP
        for i, ln in enumerate(block["lines"]):
            p = paragraph(tf, i == 0)
            p.alignment = PP_ALIGN.LEFT
            run = p.add_run()
            run.text = ln if ln else " "
            run.font.name = MONO
            run.font.size = Pt(block["size"])
            run.font.color.rgb = rgb(NAVY if ln.startswith("@") or "=" in ln else MUTED)

    elif t == "box":
        title_h, body_h, total_h = box_layout(block, w)
        rect(slide, x, y, w, h, fill=LIGHT)
        rect(slide, x, y, 0.06, h, fill=ACCENT)
        ty = y + 0.15
        if block["title"]:
            _, tf = textbox(slide, x + 0.21, ty, w - 0.36, title_h)
            add_runs(tf.paragraphs[0], block["title"], block["size"] + 1, color=NAVY, bold=True)
            ty += title_h
        _, tf = textbox(slide, x + 0.21, ty, w - 0.36, body_h)
        if block["items"]:
            write_bullets(tf, block["items"], block["size"])
        else:
            add_runs(tf.paragraphs[0], block["text"], block["size"])

    elif t == "hsteps":
        bw, arrow, bh = hsteps_layout(block, w)
        pt = block["size"]
        for i, (title, desc) in enumerate(block["steps"]):
            bx = x + i * (bw + arrow)
            s = rect(slide, bx, y, bw, bh, fill=LIGHT, line=GRID)
            tf = s.text_frame
            tf.word_wrap = True
            tf.margin_left = tf.margin_right = Inches(0.12)
            tf.margin_top = tf.margin_bottom = Inches(0.1)
            tf.vertical_anchor = MSO_ANCHOR.MIDDLE
            p = tf.paragraphs[0]
            p.alignment = PP_ALIGN.CENTER
            add_runs(p, title, pt + 1, color=NAVY, bold=True)
            p.space_after = Pt(3)
            p2 = tf.add_paragraph()
            p2.alignment = PP_ALIGN.CENTER
            add_runs(p2, desc, pt)
            if i < len(block["steps"]) - 1:
                a = rect(slide, bx + bw + 0.07, y + bh / 2 - 0.1, arrow - 0.14, 0.2, fill=ACCENT,
                         shape=MSO_SHAPE.RIGHT_ARROW)
                a.text_frame.text = ""

    elif t == "vsteps":
        pt = block["size"]
        cy = y
        for i, ((title, desc), sh) in enumerate(zip(block["steps"], vstep_heights(block, w))):
            c = rect(slide, x, cy, VSTEP_CIRCLE, VSTEP_CIRCLE, fill=NAVY, shape=MSO_SHAPE.OVAL)
            tf = c.text_frame
            tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
            tf.vertical_anchor = MSO_ANCHOR.MIDDLE
            p = tf.paragraphs[0]
            p.alignment = PP_ALIGN.CENTER
            add_runs(p, str(i + 1), 14, color="FFFFFF", bold=True)
            _, tf = textbox(slide, x + VSTEP_TEXT_X, cy, w - VSTEP_TEXT_X, sh)
            p = tf.paragraphs[0]
            add_runs(p, title, pt + 1, color=NAVY, bold=True)
            p.space_after = Pt(2)
            add_runs(tf.add_paragraph(), desc, pt)
            if i < len(block["steps"]) - 1:
                line(slide, x + VSTEP_CIRCLE / 2, cy + VSTEP_CIRCLE + 0.03, x + VSTEP_CIRCLE / 2,
                     cy + sh + VSTEP_GAP - 0.03, GRID, 1.5)
            cy += sh + VSTEP_GAP

    elif t == "stats":
        n = len(block["items"])
        gap = 0.4
        bw = (w - gap * (n - 1)) / n
        for i, (head, value, label) in enumerate(block["items"]):
            bx = x + i * (bw + gap)
            rect(slide, bx, y, bw, h, fill=LIGHT)
            rect(slide, bx, y, 0.06, h, fill=ACCENT)
            _, tf = textbox(slide, bx + 0.3, y + 0.15, bw - 0.45, h - 0.3, anchor=MSO_ANCHOR.MIDDLE)
            p = tf.paragraphs[0]
            add_runs(p, head, 14, color=MUTED, bold=True)
            p2 = tf.add_paragraph()
            add_runs(p2, value, 40, color=NAVY, bold=True)
            p3 = tf.add_paragraph()
            add_runs(p3, label, 15)

    elif t == "image":
        iw, ih, _ = image_layout(block, w)
        ix = x + (w - iw) / 2
        slide.shapes.add_picture(str(block["path"]), Inches(ix), Inches(y), Inches(iw), Inches(ih))
        if block["caption"]:
            _, tf = textbox(slide, x, y + ih + 0.05, w, lh(11) + 0.1)
            tf.paragraphs[0].alignment = PP_ALIGN.CENTER
            add_runs(tf.paragraphs[0], block["caption"], 11, color=MUTED, italic=True)

    elif t == "maze":
        size = block["size"]
        mx = x + (w - size) / 2
        pptx_maze(slide, mx, y, size, block["route"])
        if block["caption"]:
            _, tf = textbox(slide, x, y + size + 0.05, w, lh(11) + 0.1)
            tf.paragraphs[0].alignment = PP_ALIGN.CENTER
            add_runs(tf.paragraphs[0], block["caption"], 11, color=MUTED, italic=True)

    elif t == "placeholder":
        s = rect(slide, x, y, w, h, line=MUTED)
        s.line.dash_style = MSO_LINE.DASH
        tf = s.text_frame
        tf.word_wrap = True
        tf.vertical_anchor = MSO_ANCHOR.MIDDLE
        p = tf.paragraphs[0]
        p.alignment = PP_ALIGN.CENTER
        add_runs(p, block["text"], 14, color=MUTED, italic=True)

    elif t == "empty":
        textbox(slide, x, y, w, h)


def maze_walls():
    """Segmentos de pared en coordenadas de celda (x0, y0, x1, y1), con y hacia arriba."""
    walls = [(0, 0, 4, 0), (0, 4, 4, 4), (0, 0, 0, 4), (4, 0, 4, 4)]
    for x in range(MAZE.width):
        for y in range(MAZE.height - 1):
            if MAZE.h_walls[x][y]:
                walls.append((x, y + 1, x + 1, y + 1))
    for x in range(MAZE.width - 1):
        for y in range(MAZE.height):
            if MAZE.v_walls[x][y]:
                walls.append((x + 1, y, x + 1, y + 1))
    return walls


def pptx_maze(slide, x0, y0, size, route):
    c = size / 4

    def px(cx):
        return x0 + cx * c

    def py(cy):
        return y0 + (4 - cy) * c

    # La etiqueta de inicio va abajo y la de meta arriba, para que la ruta no las cruce.
    for (cx, cy), fill, label, at_bottom in ((START, LIGHT, "Inicio", True), (GOAL, GOAL_FILL, "Meta", False)):
        rect(slide, px(cx), py(cy + 1), c, c, fill=fill)
        ly = py(cy) - 0.34 if at_bottom else py(cy + 1) + 0.04
        _, tf = textbox(slide, px(cx), ly, c, 0.3)
        tf.paragraphs[0].alignment = PP_ALIGN.CENTER
        add_runs(tf.paragraphs[0], label, 11, color=NAVY, bold=True)
    for i in range(1, 4):
        line(slide, px(i), py(0), px(i), py(4), GRID, 0.75)
        line(slide, px(0), py(i), px(4), py(i), GRID, 0.75)
    if route:
        pts = [(int(Inches(px(cx + 0.5))), int(Inches(py(cy + 0.5)))) for cx, cy in ROUTE]
        builder = slide.shapes.build_freeform(pts[0][0], pts[0][1], scale=1.0)
        builder.add_line_segments(pts[1:], close=False)
        shape = builder.convert_to_shape()
        shape.fill.background()
        shape.line.color.rgb = rgb(ACCENT)
        shape.line.width = Pt(2.5)
        ln = shape.line._get_or_add_ln()
        ln.append(ln.makeelement(qn("a:tailEnd"), {"type": "triangle", "w": "med", "len": "med"}))
        shape.shadow.inherit = False
    for wx0, wy0, wx1, wy1 in maze_walls():
        line(slide, px(wx0), py(wy0), px(wx1), py(wy1), NAVY, 4, square_cap=True)


def pptx_header(slide, data, number):
    rect(slide, 0, 0, W, 0.09, fill=NAVY)
    _, tf = textbox(slide, MX, 0.36, W - 2 * MX, 0.34)
    add_runs(tf.paragraphs[0], data["section"].upper(), 12, color=ACCENT, bold=True)
    _, tf = textbox(slide, MX, 0.66, W - 2 * MX, 0.66)
    add_runs(tf.paragraphs[0], data["title"], 28, color=NAVY, bold=True)
    line(slide, MX, 1.36, W - MX, 1.36, GRID, 1)
    _, tf = textbox(slide, MX, 7.0, 9, 0.3)
    add_runs(tf.paragraphs[0], FOOTER, 10, color=MUTED)
    _, tf = textbox(slide, W - MX - 1, 7.0, 1, 0.3)
    tf.paragraphs[0].alignment = PP_ALIGN.RIGHT
    add_runs(tf.paragraphs[0], str(number), 10, color=MUTED)


def pptx_cover(slide, data):
    rect(slide, 0, 0, W, 0.22, fill=NAVY)
    rect(slide, 0, H - 0.22, W, 0.22, fill=NAVY)
    _, tf = textbox(slide, 0.9, 1.75, 11.5, 1.4, anchor=MSO_ANCHOR.BOTTOM)
    add_runs(tf.paragraphs[0], data["title"], 40, color=NAVY, bold=True)
    _, tf = textbox(slide, 0.9, 3.25, 11.5, 0.8)
    add_runs(tf.paragraphs[0], data["subtitle"], 20, color=MUTED)
    line(slide, 0.95, 4.2, 3.6, 4.2, ACCENT, 2.5)
    _, tf = textbox(slide, 0.9, 4.45, 11.5, 0.8)
    for i, value in enumerate(data["lines"]):
        add_runs(paragraph(tf, i == 0), value, 17, bold=(i == 0))
    _, tf = textbox(slide, 0.9, 5.45, 11.5, 0.8)
    add_runs(tf.paragraphs[0], data["authors"], 16)
    add_runs(tf.add_paragraph(), data["date"], 14, color=MUTED)


def layout_rows(data, render):
    """Ubica los bloques de cada fila y columna. Llama a render(block, x, y, w, h)."""
    y = BODY_TOP
    for row in data["rows"]:
        usable = W - 2 * MX - COL_GAP * (len(row) - 1)
        columns = []
        for ratio, blocks in row:
            cw = usable * ratio
            heights = [block_height(b, cw) for b in blocks]
            columns.append((cw, blocks, heights))
        row_h = max(sum(hs) + BLOCK_GAP * (len(hs) - 1) for _, _, hs in columns)
        if equal_boxes(row):
            # Cuando todas las columnas terminan en un recuadro, los recuadros se igualan en altura.
            for _, _, hs in columns:
                hs[-1] += row_h - (sum(hs) + BLOCK_GAP * (len(hs) - 1))
        x = MX
        for cw, blocks, heights in columns:
            cy = y
            for block, bh in zip(blocks, heights):
                render(block, x, cy, cw, bh)
                cy += bh + BLOCK_GAP
            x += cw + COL_GAP
        y += row_h + ROW_GAP
    return y - ROW_GAP


def equal_boxes(row):
    return len(row) > 1 and all(blocks[-1]["type"] == "box" for _, blocks in row)


def build_pptx(path):
    prs = Presentation()
    prs.slide_width, prs.slide_height = Inches(W), Inches(H)
    blank = prs.slide_layouts[6]
    for number, data in enumerate(SLIDES, start=1):
        slide = prs.slides.add_slide(blank)
        if data.get("kind") == "cover":
            pptx_cover(slide, data)
        else:
            pptx_header(slide, data, number)
            bottom = layout_rows(data, lambda b, x, y, w, h: pptx_block(slide, b, x, y, w, h))
            if bottom > BODY_BOTTOM + 0.01:
                print(f"  aviso: la diapositiva {number} podría desbordarse ({bottom:.2f} in)")
        if data.get("notes"):
            slide.notes_slide.notes_text_frame.text = data["notes"]
    prs.save(path)


# =====================================================================================
#  HTML
# =====================================================================================
def inline(value):
    out = []
    for chunk, b, i, mono in segments(value):
        e = html.escape(chunk)
        out.append(f"<code>{e}</code>" if mono else f"<strong>{e}</strong>" if b else f"<em>{e}</em>" if i else e)
    return "".join(out)


def px(inches):
    return f"{inches * 96:.1f}px"


def html_bullets(items, pt):
    lis = "".join(f"<li>{inline(i)}</li>" for i in items)
    return f'<ul class="bl" style="font-size:{pt}pt">{lis}</ul>'


def svg_maze(size, route):
    s = size * 96
    c = s / 4

    def X(cx):
        return cx * c

    def Y(cy):
        return (4 - cy) * c

    parts = [f'<svg class="maze" width="{s:.0f}" height="{s:.0f}" viewBox="-4 -4 {s + 8:.0f} {s + 8:.0f}">']
    for (cx, cy), fill, label, at_bottom in ((START, LIGHT, "Inicio", True), (GOAL, GOAL_FILL, "Meta", False)):
        ty = Y(cy) - 12 if at_bottom else Y(cy + 1) + 22
        parts.append(f'<rect x="{X(cx):.1f}" y="{Y(cy + 1):.1f}" width="{c:.1f}" height="{c:.1f}" fill="#{fill}"/>')
        parts.append(f'<text x="{X(cx + 0.5):.1f}" y="{ty:.1f}" text-anchor="middle" '
                     f'font-size="11pt" font-weight="700" fill="#{NAVY}">{label}</text>')
    for i in range(1, 4):
        parts.append(f'<line x1="{X(i):.1f}" y1="0" x2="{X(i):.1f}" y2="{s:.1f}" stroke="#{GRID}" stroke-width="1"/>')
        parts.append(f'<line x1="0" y1="{Y(i):.1f}" x2="{s:.1f}" y2="{Y(i):.1f}" stroke="#{GRID}" stroke-width="1"/>')
    if route:
        pts = " ".join(f"{X(cx + 0.5):.1f},{Y(cy + 0.5):.1f}" for cx, cy in ROUTE)
        parts.append(f'<defs><marker id="arr" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="5" markerHeight="5" '
                     f'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#{ACCENT}"/></marker></defs>')
        parts.append(f'<polyline points="{pts}" fill="none" stroke="#{ACCENT}" stroke-width="3.3" '
                     f'stroke-linejoin="round" marker-end="url(#arr)"/>')
    for x0, y0, x1, y1 in maze_walls():
        parts.append(f'<line x1="{X(x0):.1f}" y1="{Y(y0):.1f}" x2="{X(x1):.1f}" y2="{Y(y1):.1f}" '
                     f'stroke="#{NAVY}" stroke-width="5.3" stroke-linecap="square"/>')
    parts.append("</svg>")
    return "".join(parts)


_image_cache = {}


def data_uri(path):
    if path not in _image_cache:
        _image_cache[path] = "data:image/png;base64," + base64.b64encode(Path(path).read_bytes()).decode()
    return _image_cache[path]


def html_block(block, width):
    t = block["type"]
    if t == "bullets":
        return html_bullets(block["items"], block["size"])
    if t == "text":
        style = f"font-size:{block['size']}pt;color:#{block['color']};" + ("font-style:italic;" if block["italic"] else "")
        return f'<p class="tx" style="{style}">{inline(block["text"])}</p>'
    if t == "table":
        cols = "".join(f'<col style="width:{r * 100:.1f}%">' for r in block["widths"])
        head = "".join(f"<th>{inline(c)}</th>" for c in block["header"])
        body = "".join("<tr>" + "".join(f"<td>{inline(c)}</td>" for c in row) + "</tr>" for row in block["rows"])
        return (f'<table class="tb" style="font-size:{block["size"]}pt"><colgroup>{cols}</colgroup>'
                f"<thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>")
    if t == "code":
        lines = "\n".join(
            f'<span class="{"k" if (l.startswith("@") or "=" in l) else "c"}">{html.escape(l)}</span>' for l in block["lines"])
        return f'<pre class="code" style="font-size:{block["size"]}pt">{lines}</pre>'
    if t == "box":
        title = f'<div class="bt" style="font-size:{block["size"] + 1}pt">{inline(block["title"])}</div>' if block["title"] else ""
        body = html_bullets(block["items"], block["size"]) if block["items"] else \
            f'<p class="tx" style="font-size:{block["size"]}pt">{inline(block["text"])}</p>'
        return f'<div class="box">{title}{body}</div>'
    if t == "hsteps":
        pt = block["size"]
        cells = []
        for i, (title, desc) in enumerate(block["steps"]):
            cells.append(f'<div class="hs"><div class="hs-t" style="font-size:{pt + 1}pt">{inline(title)}</div>'
                         f'<div style="font-size:{pt}pt">{inline(desc)}</div></div>')
            if i < len(block["steps"]) - 1:
                cells.append('<div class="ha">&#9654;</div>')
        return f'<div class="hsteps">{"".join(cells)}</div>'
    if t == "vsteps":
        pt = block["size"]
        items = "".join(
            f'<li><span class="num">{i + 1}</span><div><div class="vs-t" style="font-size:{pt + 1}pt">{inline(title)}</div>'
            f'<div style="font-size:{pt}pt">{inline(desc)}</div></div></li>'
            for i, (title, desc) in enumerate(block["steps"]))
        return f'<ol class="vsteps">{items}</ol>'
    if t == "stats":
        items = "".join(f'<div class="st"><div class="st-h">{inline(h)}</div><div class="st-v">{inline(v)}</div>'
                        f'<div class="st-l">{inline(l)}</div></div>' for h, v, l in block["items"])
        return f'<div class="stats">{items}</div>'
    if t == "image":
        iw, ih, _ = image_layout(block, width)
        cap = f'<figcaption>{inline(block["caption"])}</figcaption>' if block["caption"] else ""
        return (f'<figure class="fig"><img src="{data_uri(block["path"])}" style="width:{px(iw)};height:{px(ih)}" '
                f'alt="{html.escape(block["caption"] or "")}">{cap}</figure>')
    if t == "maze":
        cap = f'<figcaption>{inline(block["caption"])}</figcaption>' if block["caption"] else ""
        return f'<figure class="fig">{svg_maze(block["size"], block["route"])}{cap}</figure>'
    if t == "placeholder":
        return f'<div class="ph" style="height:{px(block["height"])}">{inline(block["text"])}</div>'
    if t == "empty":
        return f'<div style="height:{px(block["height"])}"></div>'
    raise ValueError(t)


def html_slide(data, number):
    if data.get("kind") == "cover":
        lines = "".join(f'<div class="{"cv-l1" if i == 0 else "cv-l2"}">{inline(l)}</div>' for i, l in enumerate(data["lines"]))
        inner = (f'<div class="cv-bar top"></div><div class="cv-bar bottom"></div>'
                 f'<div class="cv"><h1>{inline(data["title"])}</h1><div class="cv-sub">{inline(data["subtitle"])}</div>'
                 f'<div class="cv-rule"></div>{lines}<div class="cv-auth">{inline(data["authors"])}</div>'
                 f'<div class="cv-date">{inline(data["date"])}</div></div>')
    else:
        rows = []
        for row in data["rows"]:
            usable = W - 2 * MX - COL_GAP * (len(row) - 1)
            cols = "".join(
                f'<div class="col" style="width:{px(usable * ratio)}">'
                + "".join(html_block(b, usable * ratio) for b in blocks) + "</div>"
                for ratio, blocks in row)
            rows.append(f'<div class="row{" eq" if equal_boxes(row) else ""}">{cols}</div>')
        inner = (f'<div class="bar"></div><div class="sec">{inline(data["section"])}</div>'
                 f'<h2>{inline(data["title"])}</h2><div class="rule"></div>'
                 f'<div class="body">{"".join(rows)}</div>'
                 f'<div class="foot"><span>{html.escape(FOOTER)}</span><span>{number}</span></div>')
    notes = f'<aside class="notes"><strong>Guion:</strong> {inline(data["notes"])}</aside>' if data.get("notes") else ""
    return f'<div class="frame"><section class="slide" id="s{number}">{inner}</section></div>{notes}'


CSS = f"""
* {{ box-sizing: border-box; }}
html, body {{ margin: 0; background: #E5E7EB; font-family: {FONT}, Carlito, 'Segoe UI', Arial, sans-serif; color: #{TEXT}; }}
.toolbar {{ position: sticky; top: 0; z-index: 5; background: #{NAVY}; color: #fff; padding: 10px 24px;
  display: flex; gap: 16px; align-items: center; font-size: 14px; }}
.toolbar button {{ font: inherit; background: #fff; color: #{NAVY}; border: 0; padding: 5px 14px; cursor: pointer; }}
.deck {{ max-width: 1280px; margin: 24px auto 60px; padding: 0 16px; }}
.frame {{ position: relative; width: 100%; aspect-ratio: 16 / 9; overflow: hidden; background: #fff;
  box-shadow: 0 1px 4px rgba(0,0,0,.15); margin-top: 28px; }}
.slide {{ position: absolute; left: 0; top: 0; width: 1280px; height: 720px; transform-origin: 0 0;
  transform: scale(var(--s, 1)); background: #fff; overflow: hidden; }}
.notes {{ background: #fff; border-left: 4px solid #{ACCENT}; padding: 10px 14px; font-size: 14px; line-height: 1.45;
  margin-top: 8px; color: #374151; }}
.bar {{ position: absolute; left: 0; top: 0; width: 100%; height: {px(0.09)}; background: #{NAVY}; }}
.sec {{ position: absolute; left: {px(MX)}; top: {px(0.4)}; font-size: 12pt; font-weight: 700; color: #{ACCENT};
  text-transform: uppercase; letter-spacing: .02em; }}
h2 {{ position: absolute; left: {px(MX)}; top: {px(0.7)}; margin: 0; font-size: 28pt; color: #{NAVY}; font-weight: 700; }}
.rule {{ position: absolute; left: {px(MX)}; right: {px(MX)}; top: {px(1.36)}; border-top: 1.3px solid #{GRID}; }}
.body {{ position: absolute; left: {px(MX)}; top: {px(BODY_TOP)}; width: {px(W - 2 * MX)};
  display: flex; flex-direction: column; gap: {px(ROW_GAP)}; }}
.row {{ display: flex; gap: {px(COL_GAP)}; align-items: flex-start; }}
.col {{ display: flex; flex-direction: column; gap: {px(BLOCK_GAP)}; }}
.row.eq {{ align-items: stretch; }}
.row.eq > .col > .box:last-child {{ flex: 1; }}
.foot {{ position: absolute; left: {px(MX)}; right: {px(MX)}; top: {px(7.05)}; display: flex;
  justify-content: space-between; font-size: 10pt; color: #{MUTED}; }}
.bl {{ margin: 0; padding: 0; list-style: none; line-height: 1.22; }}
.bl li {{ position: relative; padding-left: {px(BULLET_INDENT)}; margin-bottom: .4em; }}
.bl li::before {{ content: "\\2022"; position: absolute; left: 2px; color: #{ACCENT}; }}
.bl li:last-child {{ margin-bottom: 0; }}
.tx {{ margin: 0; line-height: 1.22; }}
code {{ font-family: {MONO}, monospace; font-size: .92em; color: #{NAVY}; }}
.tb {{ width: 100%; border-collapse: collapse; line-height: 1.22; }}
.tb th {{ background: #{NAVY}; color: #fff; text-align: left; padding: 5px 8px; font-weight: 700; }}
.tb td {{ padding: 5px 8px; border-bottom: 1px solid #E5E7EB; vertical-align: middle; }}
.tb tbody tr:nth-child(even) td {{ background: #{ROW_ALT}; }}
.tb td:first-child {{ font-weight: 700; color: #{NAVY}; }}
.code {{ margin: 0; background: #F3F4F6; padding: 11px 15px; font-family: {MONO}, monospace; line-height: 1.2;
  white-space: pre-wrap; }}
.code .k {{ color: #{NAVY}; }} .code .c {{ color: #{MUTED}; }}
.box {{ background: #{LIGHT}; border-left: 6px solid #{ACCENT}; padding: 14px 16px 14px 15px; }}
.bt {{ font-weight: 700; color: #{NAVY}; margin-bottom: 6px; }}
.hsteps {{ display: flex; align-items: stretch; }}
.hs {{ flex: 1; background: #{LIGHT}; border: 1px solid #{GRID}; padding: 12px 11px; text-align: center;
  display: flex; flex-direction: column; justify-content: center; line-height: 1.22; }}
.hs-t {{ font-weight: 700; color: #{NAVY}; margin-bottom: 4px; }}
.ha {{ width: {px(0.34)}; display: flex; align-items: center; justify-content: center; color: #{ACCENT}; font-size: 14pt; }}
.vsteps {{ list-style: none; margin: 0; padding: 0; display: flex; flex-direction: column; gap: {px(VSTEP_GAP)}; }}
.vsteps li {{ display: flex; gap: {px(VSTEP_TEXT_X - VSTEP_CIRCLE)}; line-height: 1.22; }}
.num {{ flex: none; width: {px(VSTEP_CIRCLE)}; height: {px(VSTEP_CIRCLE)}; border-radius: 50%; background: #{NAVY};
  color: #fff; font-weight: 700; font-size: 14pt; display: flex; align-items: center; justify-content: center; }}
.vs-t {{ font-weight: 700; color: #{NAVY}; margin-bottom: 2px; }}
.stats {{ display: flex; gap: {px(0.4)}; }}
.st {{ flex: 1; background: #{LIGHT}; border-left: 6px solid #{ACCENT}; padding: 16px 28px; height: {px(1.75)};
  display: flex; flex-direction: column; justify-content: center; }}
.st-h {{ font-size: 14pt; font-weight: 700; color: #{MUTED}; }}
.st-v {{ font-size: 40pt; font-weight: 700; color: #{NAVY}; line-height: 1.1; }}
.st-l {{ font-size: 15pt; }}
.fig {{ margin: 0; display: flex; flex-direction: column; align-items: center; }}
.fig figcaption {{ font-size: 11pt; color: #{MUTED}; font-style: italic; margin-top: 5px; }}
.ph {{ border: 1.5px dashed #{MUTED}; display: flex; align-items: center; justify-content: center; text-align: center;
  color: #{MUTED}; font-style: italic; font-size: 14pt; padding: 12px; }}
.cv-bar {{ position: absolute; left: 0; width: 100%; height: {px(0.22)}; background: #{NAVY}; }}
.cv-bar.top {{ top: 0; }} .cv-bar.bottom {{ bottom: 0; }}
.cv {{ position: absolute; left: {px(0.95)}; top: {px(1.9)}; width: {px(11.5)}; }}
.cv h1 {{ margin: 0; font-size: 40pt; color: #{NAVY}; line-height: 1.15; }}
.cv-sub {{ font-size: 20pt; color: #{MUTED}; margin-top: 18px; }}
.cv-rule {{ width: {px(2.65)}; border-top: 3.3px solid #{ACCENT}; margin: 34px 0 24px; }}
.cv-l1 {{ font-size: 17pt; font-weight: 700; }} .cv-l2 {{ font-size: 17pt; }}
.cv-auth {{ font-size: 16pt; margin-top: 34px; }} .cv-date {{ font-size: 14pt; color: #{MUTED}; }}
body.present {{ background: #000; overflow: hidden; }}
body.present .toolbar, body.present .notes {{ display: none; }}
body.present .deck {{ max-width: none; margin: 0; padding: 0; }}
body.present .frame {{ display: none; position: fixed; margin: 0; box-shadow: none;
  width: min(100vw, calc(100vh * 16 / 9)); left: 50%; top: 50%; transform: translate(-50%, -50%); }}
body.present .frame.on {{ display: block; }}
@page {{ size: 13.333in 7.5in; margin: 0; }}
@media print {{
  html, body {{ background: #fff; }}
  .toolbar, .notes {{ display: none; }}
  .deck {{ max-width: none; margin: 0; padding: 0; }}
  .frame {{ width: 13.333in; height: 7.5in; margin: 0; box-shadow: none; page-break-after: always; break-after: page; }}
  .slide {{ transform: none; }}
}}
"""

JS = """
const frames = [...document.querySelectorAll('.frame')];
let current = 0;
function fit() { frames.forEach(f => f.style.setProperty('--s', f.clientWidth / 1280)); }
function show(i) {
  current = Math.max(0, Math.min(frames.length - 1, i));
  frames.forEach((f, k) => f.classList.toggle('on', k === current));
  fit();
}
function present(on, i) {
  document.body.classList.toggle('present', on);
  if (on) { show(i ?? current); if (document.documentElement.requestFullscreen) document.documentElement.requestFullscreen().catch(() => {}); }
  else { frames.forEach(f => f.classList.remove('on')); if (document.fullscreenElement) document.exitFullscreen(); fit(); }
}
document.getElementById('btn-present').onclick = () => present(true, 0);
document.getElementById('btn-print').onclick = () => window.print();
document.addEventListener('keydown', e => {
  const on = document.body.classList.contains('present');
  if (!on && (e.key === 'p' || e.key === 'P')) { present(true, 0); return; }
  if (!on) return;
  if (['ArrowRight', 'PageDown', ' ', 'Enter'].includes(e.key)) { e.preventDefault(); show(current + 1); }
  else if (['ArrowLeft', 'PageUp', 'Backspace'].includes(e.key)) { e.preventDefault(); show(current - 1); }
  else if (e.key === 'Home') show(0);
  else if (e.key === 'End') show(frames.length - 1);
  else if (e.key === 'Escape') present(false);
});
document.addEventListener('fullscreenchange', () => { if (!document.fullscreenElement && document.body.classList.contains('present')) present(false); });
window.addEventListener('resize', fit);
window.addEventListener('beforeprint', () => frames.forEach(f => f.style.setProperty('--s', 1)));
window.addEventListener('afterprint', fit);
const m = location.hash.match(/^#present-(\\d+)$/);
if (m) { document.body.classList.add('present'); show(parseInt(m[1], 10) - 1); } else { fit(); }
"""


def build_html(path):
    slides = "".join(html_slide(d, n) for n, d in enumerate(SLIDES, start=1))
    doc = f"""<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Carro autónomo para la solución de laberintos</title>
<style>{CSS}</style>
</head>
<body>
<div class="toolbar"><strong>Carro autónomo para la solución de laberintos</strong>
<button id="btn-present">Presentar (P)</button><button id="btn-print">Imprimir / PDF</button>
<span>En modo presentación: flechas para avanzar, Esc para salir.</span></div>
<main class="deck">{slides}</main>
<script>{JS}</script>
</body>
</html>
"""
    Path(path).write_text(doc, encoding="utf-8")


if __name__ == "__main__":
    build_pptx(HERE / "presentacion.pptx")
    build_html(HERE / "presentacion.html")
    print(f"Generado: {HERE / 'presentacion.pptx'}")
    print(f"Generado: {HERE / 'presentacion.html'}")
