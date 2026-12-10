# close_drawer — bitácora de exploración (escena cajon_abierto)

Verdad al inicio (reset_scene cajon_abierto, semilla 0): vaso_rojo [0.3322, 0.2463, 0.035],
vaso_azul [0.3527, -0.2477, 0.035], jaladera [0.197, 0.0, 0.092], cajon_abierto_m [0.2, 0.0, 0.0].

find_objects al inicio: 4 objetos. El mueble sale partido en dos: "blanco" (pos [0.3489, 0.0007, 0.0806],
sin handle) y el cajón "gris" (pos [0.2728, -0.0111, 0.0755]) con `handle`: position [0.2022, -0.006, 0.0984],
axis "y", length 0.0907, face_x 0.2229. Vasos: rojo [0.3346, 0.2416], azul [0.3548, -0.2448].

## Intento 1 (semilla 0) — funcionó de principio a fin (con 3 rechazos en el camino)

1. reset_scene cajon_abierto seed 0 -> verdad de arriba.
2. status -> las dos manos vacías.
3. find_objects -> jaladera [0.2022, -0.006, 0.0984] (en el objeto "gris").
4. set_hand hand=right position=hook -> ok, sin contacto.
5. move_tcp hand=right x=0.142 y=-0.006 z=0.118 yaw=60 (free; la pre-pose de open_drawer: 6 cm antes y 2 cm arriba)
   -> refused `self_collision` (torso_link contra rv_right_thumb_proximal_link, 2.2 cm): con el cajón abierto
   no hay lugar entre la jaladera y el torso.
6. move_tcp hand=right x=0.202 y=-0.006 z=0.20 yaw=60 (free; 10 cm ARRIBA de la jaladera) -> ok,
   llegó [0.2022, -0.0063, 0.1999].
7. move_tcp hand=right x=0.202 y=-0.006 z=0.098 yaw=60 mode=line clear_radius=0.08 -> ok,
   llegó [0.2022, -0.0061, 0.0982].
8. set_hand hand=right position=closed object=jaladera fixed=true -> contact true, held "jaladera"
   (medida [0.55, 1.0, 0.55, 0.55, 0.55, 0.55]).
9. move_tcp line a x=0.402 (20 cm adelante), misma y, z, yaw=60, clear_radius 0.08 -> refused `unreachable`
   (le faltan 2.0 cm).
10. igual con yaw=0 -> refused `hand_clearance` (tocaría en x=0.27 y=+0.02, margen +0.4 cm).
11. igual con yaw=45 -> OK: "Jalé 19.7 cm", moved_m 0.1968, llegó [0.399, -0.0063, 0.0994], holding true.
12. set_hand hand=right position=open -> released "jaladera", held null.
13. home -> ok directo.
14. status -> las dos manos vacías.
15. find_objects -> 3 objetos; el mueble "blanco" otra vez entero (pos [0.4623, -0.0058, 0.0806]) y con handle
    en [0.3898, -0.0057, 0.0985], face_x 0.4159. La jaladera avanzó 0.3898 - 0.2022 = 0.1876 m.
    (En open_drawer la jaladera cerrada se veía en x=0.3931: quedan ~3 mm abiertos.)

Lo aprendido: con el cajón abierto se entra a la jaladera desde ARRIBA (pre-pose 10 cm arriba, bajada en línea)
y con yaw 60; el empujón de 20 cm pide yaw 45 (60 no alcanza, 0 roza el cajón).

## Semillas (solo lectura)

- reset_scene cajon_abierto semillas 1 y 2: el mueble y la jaladera no cambian (find_objects da siempre la
  jaladera en [0.2022, -0.006, 0.0984], verdad cajon_abierto_m [0.2, 0, 0]); solo se mueven los vasos 1 a 2 cm.

## Experimentos (semilla 2) — qué pasa al empujar de más y con el cajón a medio abrir

Sonda de verdad: `code/probe/controller.py` (main vacío, check lanza `after`) con try_skill. Se borra al final.

1. set_hand hook; move_tcp free a (0.202, -0.006, 0.198) con yaw 45 -> ok; line a z=0.098 con yaw 45,
   clear_radius 0.08 -> ok; set_hand closed object=jaladera fixed=true -> contact true, held "jaladera".
   (La entrada desde arriba también sirve con yaw 45.)
2. move_tcp line a x=0.43, yaw 45 -> refused `unreachable` (faltan 2.1 cm).
3. move_tcp line a x=0.408, yaw 45 -> ok, moved_m 0.2016, llegó x=0.404 (error 4.4 mm: límite del brazo).
4. move_tcp line a x=0.409, yaw 45 -> ok, moved_m 0.0006, llegó x=0.4046. (No es el tope del cajón: es que con
   yaw 45 el brazo no pasa de x≈0.405.)
5. move_tcp line a x=0.374 (jalar 3 cm) -> moved_m 0.0305. set_hand open, home.
6. find_objects con ~3 cm abierto: todavía dos objetos, "gris" con handle [0.3643, -0.0049, 0.0985]
   (face_x 0.3908) y "blanco" sin handle [0.4955, ...].
7. Entrada por detrás con yaw 45 (como open_drawer): hook; move_tcp free a (0.304, -0.005, 0.118) -> ok;
   line a (0.364, -0.005, 0.098) clear_radius 0.08 -> ok; closed -> contact true.
8. move_tcp line a x=0.3745 -> moved_m 0.0106. open, home.
9. find_objects con ~2 cm abierto: YA es un solo objeto "blanco" con handle [0.3739, -0.0052, 0.0985],
   face_x 0.4012. O sea: "un solo objeto con jaladera" NO prueba que el cajón esté cerrado.
10. Otra vez hook; pre (0.314, -0.005, 0.118) yaw 45; line a (0.374, -0.005, 0.098); closed -> contacto.
    Alcance del empujón (line, clear_radius 0.08, y=-0.005, z=0.098) según yaw:
    - yaw 45: x=0.45, 0.43, 0.42 -> `unreachable` (faltan 3.9, 2.1, 1.3 cm); x=0.41 -> ok, llegó 0.405.
    - yaw 30: x=0.45, 0.43 -> `unreachable` (2.3, 0.6 cm); x=0.42 -> ok, llegó 0.4199.
    - yaw 15: x=0.45 -> `unreachable` (1.9 cm); x=0.43 -> ok, llegó 0.4267.
    - yaw 0: x=0.45, 0.43 -> `unreachable` (2.6, 1.0 cm); x=0.42 -> ok, llegó 0.4169.
    Se puede cambiar el yaw en un tramo line mientras la mano sostiene la jaladera.
11. Sonda de verdad con la mano en x=0.409 (había llegado hasta 0.427): cajon_abierto_m [0, 0, 0], jaladera
    [0.397, 0, 0.092], vasos sin moverse. El cajón se queda en su tope aunque la mano siga 3 cm más: empujar de
    más no rompe nada ni mueve el mueble.
12. open, home, find_objects con el cajón cerrado del todo: un objeto "blanco" [0.4657, -0.006, 0.0806] con
    handle [0.3931, -0.0069, 0.0975], face_x 0.419 (igual que en open_drawer).

Lo aprendido:
- moved_m es lo que viajó la mano, no el cajón; el tope del cajón no se nota en move_tcp.
- find_objects no dice cuánto está abierto el cajón (a 2 cm ya une cajón y mueble). La prueba de "cerrado" con
  herramientas es: empujar la jaladera 2 cm más y ver con find_objects que no avanzó (está en su tope).
- find_objects ve la jaladera 5 mm más lejos que la verdad con el cajón abierto (0.2022 vs 0.197) y 4 mm más cerca
  cerrado (0.3931 vs 0.397): el avance visto es ~1 cm menor que el real.
- Por detrás (6 cm antes, 2 cm arriba) se puede entrar cuando la jaladera está lejos (pre-pose en x≥0.30);
  con el cajón abierto 20 cm (pre-pose en x=0.142) no, y se entra desde arriba.

## Intento 2 (semilla 0) — funcionó de principio a fin, con empujón de prueba (y un error mío en medio)

1. reset_scene cajon_abierto seed 0; status -> manos vacías; find_objects -> jaladera [0.2022, -0.006, 0.0984].
2. set_hand right hook -> ok.
3. move_tcp right free a (0.2022, -0.006, 0.1984) yaw 45 -> ok.
4. move_tcp right line a (0.2022, -0.006, 0.0984) yaw 45 clear_radius 0.08 -> ok, llegó [0.2026, -0.006, 0.0984].
5. set_hand right closed object=jaladera fixed=true -> contact true, held "jaladera".
6. move_tcp line a x=0.4222 (22 cm): yaw 45 -> `unreachable` (1.4 cm); yaw 30 -> `self_collision` (torso_link contra
   right_elbow_link, 0.3 cm); yaw 15 -> `self_collision` (igual, 0.2 cm). Desde x=0.20 solo sirve yaw 45 (o más).
7. yaw 45 a x=0.4172 -> `unreachable` (1.0 cm); a x=0.4122 -> `unreachable` (0.7 cm);
   a x=0.4072 -> OK, moved_m 0.201, llegó [0.4035, -0.0064, 0.1].
8. set_hand right open -> released "jaladera". home -> ok.
9. find_objects -> un objeto "blanco" con handle [0.3931, -0.0069, 0.0975], face_x 0.419 (cerrado del todo).
10. Empujón de prueba, primer intento: hook; move_tcp free a (0.3331, -0.0069, 0.1175) yaw 45 -> ok;
    line a la jaladera (0.3931, -0.0069, 0.0975) yaw 45 clear_radius 0.08 -> refused `hand_clearance`
    (tocaría en x=0.26 y=+0.01, margen -11.5 cm).
    ERROR MÍO: el comando seguía solo y cerró la mano en el aire (contact false, held null) y la movió en line
    a x=0.4131 (yaw 45 `unreachable`; yaw 30 ok, llegó 0.4106, sin sostener nada); open; home. No movió nada:
    find_objects siguió dando la jaladera en 0.3931.
11. Otra vez hook; pre (0.3331, -0.0069, 0.1175) yaw 45 -> ok; line a la jaladera con yaw 45, 30, 15 y 0 ->
    las cuatro `hand_clearance` (x=0.26 y=+0.01/+0.02, margen -11.5 cm). Tampoco con clear_radius 0 o 0.06, ni un
    tramo corto a (0.3531, .., 0.1175). find_objects con la mano a la vista: el mueble sale sin handle (la mano
    lo tapa). inspect_point muestra la propia mano/muñeca en x 0.25-0.34, y 0-0.03, z 0.16-0.18: el obstáculo
    que reporta el rechazo está donde está la mano en la pose de yaw 45. Un move_tcp free a (0.27, -0.01, 0.20)
    yaw 45 desde ahí -> `hand_clearance` (x=0.26 y=+0.02, margen -6.7 cm).
    No entendí del todo la causa; con el cajón abierto 2-3 cm la misma entrada con yaw 45 sí pasó.
12. home; find_objects; hook; move_tcp free a (0.3331, -0.0069, 0.1175) yaw 0 -> ok;
    line a (0.3931, -0.0069, 0.0975) yaw 0 clear_radius 0.08 -> ok, llegó [0.3929, -0.0059, 0.0979].
    (Con yaw 0, igual que open_drawer, la entrada por detrás a la jaladera cerrada sí pasa.)
13. set_hand closed object=jaladera fixed=true -> contact true, held "jaladera".
14. move_tcp line a x=0.4131 (2 cm más) yaw 0 -> ok, moved_m 0.0192, llegó 0.4121.
15. set_hand open -> released. home -> ok.
16. find_objects -> jaladera en [0.3931, -0.0069, 0.0975]: no avanzó nada con el empujón de prueba -> cerrado.
17. status -> las dos manos vacías.
18. Sonda de verdad: cajon_abierto_m [0, 0, 0], jaladera [0.397, 0, 0.092], vasos sin moverse.

Lo aprendido:
- Jaladera cerca del cuerpo (cajón abierto 20 cm): entrar desde arriba con yaw 45 y empujar con yaw 45,
  acortando de 5 mm en 5 mm tras `unreachable` (22 cm no, 20.5 cm sí). yaw 30/15 dan `self_collision` ahí.
- Jaladera lejos (cajón casi cerrado): entrar por detrás con yaw 0; si se rechaza, home y otro yaw.
- Tras un rechazo NO seguir con la secuencia: volver a home y cambiar de plan.
- La excepción del rechazo solo trae code, reason, message y retry; no trae cuánto falta.

## Controlador (try_skill)

Diseño: rondas de agarrar - empujar - soltar - home - find_objects. Empujón largo (22 cm, acortado de 5 mm en
5 mm tras `unreachable`) si el cajón se ve separado del mueble; empujón de prueba de 2 cm si ya son una pieza.
Cerrado = la jaladera avanzó menos de 5 mm con un empujón.

- try_skill cajon_abierto semilla 0, escena nueva: OK, 25 llamadas. Ronda 1 desde arriba yaw 45, empujó 0.201,
  la jaladera avanzó 0.1909 (vista); ronda 2 por detrás yaw 0, empujó 0.0192, avanzó 0.0 -> cerrado.
- try_skill cajon_abierto semilla 1 con hand=left: OK, 28 llamadas (espejo; el empujón de prueba salió con yaw 30).
- try_skill en escena cajon (cajón ya cerrado): OK, 11 llamadas, una sola ronda de prueba, avance 0.
- Cajón abierto 10 cm (abierto a mano: jalar con yaw 0 dio `self_collision` right_wrist_roll_link contra
  right_wrist_yaw_link; con yaw 60 sí): OK, 37 llamadas. Jaladera en 0.2949 -> entrada desde arriba yaw 45,
  empujó 0.1319 con yaw 15 (la mano siguió ~3 cm después del tope; el cajón quedó en 0), ronda 2 avance 0.
- Cajón abierto 5 cm (jaladera en [0.345, -0.0064, 0.0985]): FALLÓ "ninguna mano alcanza la jaladera".
  Causa: `home` ABRE LOS DEDOS (joint_state: hand [0,0,0.6,..] -> home -> [0,0,0,0,0,0]). Tras el primer plan
  rechazado (pre-pose de atrás con yaw 0 -> `hand_clearance` en x=0.33 y=-0.05, margen -2.2 cm) el controlador
  iba a home y probaba los demás planes con la mano abierta: pre-pose yaw 45 -> `hand_clearance` (x=0.36 y=+0.01,
  -0.4 cm); bajada desde arriba -> `hand_clearance` (x=0.38 y=+0.07, -3.0 cm). Con gancho, la pre-pose de atrás
  con yaw 45 y la entrada en línea sí pasan.
  Arreglo: set_hand hook antes de CADA plan de entrada. Después: OK, 36 llamadas (por detrás yaw 45, empujó
  0.0857 con yaw 15, avanzó 0.0481; ronda 2 avance 0).
- try_skill cajon_abierto semilla 0 desde escena nueva con el controlador final: OK, 25 llamadas.

## Verificación

- verify_skill close_drawer (cajon_abierto, 2 semillas, 8 px de error de profundidad): OK semilla 0 y OK
  semilla 1, 25 llamadas cada una -> `verificada`.

## Pendiente / no entendido

- Con el cajón cerrado, la entrada por detrás con yaw 45 (dedos en gancho) se rechaza con `hand_clearance` en
  x=0.26 y=+0.01 (margen -11.5 cm) aunque ahí no hay nada; con yaw 0 pasa. El controlador prueba yaw 0 primero.
- En el empujón largo la mano llega al límite del brazo y puede seguir 3-4 cm después del tope del cajón. En la
  simulación el cajón se queda en su tope y nada más se mueve; en un robot real habría que empujar con menos fuerza.
