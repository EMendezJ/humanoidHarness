# open_drawer — bitácora de exploración (escena cajon)

Verdad al inicio (reset_scene, semilla 0): vaso_rojo [0.3322, 0.2463, 0.035], vaso_azul [0.3527, -0.2477, 0.035],
jaladera [0.397, 0.0, 0.092], cajon_abierto_m [0.0, 0.0, 0.0].

find_objects al inicio: 3 objetos. El mueble es el objeto "blanco" (pos [0.4657, -0.006, 0.0806], alto 16 cm),
`reachable` false para las dos manos, y trae `handle`: position [0.3931, -0.0069, 0.0975], axis "y",
length 0.089, face_x 0.419. Vasos: rojo [0.3346, 0.2416], azul [0.3548, -0.2448].

## Intento 1 (semilla 0) — acercamiento, muchos rechazos; jaló 9 cm; lo corté yo con un reset por error

Todas con hand=right, objetivo = jaladera (0.393, -0.007, 0.097):

1. move_tcp free, clear_radius 0.06, mano abierta -> refused `hand_clearance` (tocaría en x=0.48 y=+0.01, margen -4.5 cm):
   con la mano abierta los dedos estirados entran en el frente del mueble.
2. igual con pitch 70 -> `unreachable` (faltan 4.8 cm). pitch 60 -> `unreachable` (3.5 cm). pitch 50 -> `unreachable` (1.9 cm).
3. pitch 20 -> `hand_clearance` (margen -7.8 cm). pitch 35 -> `hand_clearance` (margen -10.3 cm).
4. clear_radius 0.08, mano abierta -> `hand_clearance` (margen -4.5 cm, igual que con 0.06).
5. grasp "lado" -> `self_collision` (torso_link contra right_shoulder_yaw_link).
6. set_hand right hook -> ok ([0,0,0.6,0.6,0.6,0.6], sin contacto).
7. con hook, move_tcp free directo desde la pose de espera, clear_radius 0.08 -> `hand_clearance`
   (x=0.31 y=-0.16, margen +0.9 cm): el camino libre pasa demasiado cerca de algo.
8. con hook y pitch 40 -> `unreachable` (0.6 cm).
9. move_tcp free a (0.30, -0.007, 0.22) -> `unreachable` (0.8 cm).
10. move_tcp line directo desde la pose de espera a la jaladera -> `unreachable` (IK error 5.1 cm en el inicio de la línea).
11. move_tcp free a (0.30, -0.05, 0.15) -> ok.
12. move_tcp free a (0.33, -0.007, 0.12) -> ok (6 cm antes y 2.3 cm arriba de la jaladera).
13. move_tcp line a la jaladera (0.393, -0.007, 0.097), clear_radius 0.08, con hook -> ok, llegó a [0.3928, -0.006, 0.0974].
14. set_hand closed, object "jaladera", fixed true -> contacto true, held "jaladera".
15. move_tcp line a x=0.30 (misma y, z), clear_radius 0.08 -> "Jalé 9.2 cm", moved_m 0.0923, holding true.
16. reset_scene: lo llamé por error en el mismo comando y borró el avance. El intento no terminó.

Lo aprendido: dedos en gancho ANTES de acercarse; pre-pose frente a la jaladera y entrada en línea recta con
clear_radius; pitch y grasp lado no sirven aquí.

## Intento 2 (semilla 0) — funcionó de principio a fin

1. status -> las dos manos vacías.
2. find_objects -> igual que arriba; jaladera [0.3931, -0.0069, 0.0975].
3. set_hand hand=right position=hook -> ok.
4. move_tcp hand=right x=0.33 y=-0.007 z=0.12 (free) -> ok directo desde la pose de espera, llegó [0.3304, -0.0066, 0.1196].
5. move_tcp hand=right x=0.393 y=-0.007 z=0.097 mode=line clear_radius=0.08 -> ok, llegó [0.3917, -0.0079, 0.0973].
6. set_hand hand=right position=closed object=jaladera fixed=true -> contact true, held "jaladera"
   (medida [0.55, 1.0, 0.55, 0.55, 0.55, 0.55]).
7. home -> refused `holding_handle` (hay que abrir la mano antes).
8. move_tcp free a x=0.203 -> refused `holding_handle` (con la jaladera solo mode line).
9. move_tcp line a x=0.203 (19 cm), clear_radius 0.08, yaw 0 -> refused `unreachable` (faltan 1.5 cm).
10. move_tcp line a x=0.22, yaw 0 -> refused `self_collision` (torso_link contra right_elbow_link, 3.5 cm).
11. move_tcp line a x=0.203 con yaw 30 -> `self_collision` (torso_link contra right_wrist_roll_link, 0.9 cm).
12. move_tcp line a x=0.203 y=-0.007 z=0.097 con yaw 60, clear_radius 0.08 -> OK: "Jalé 18.8 cm", moved_m 0.1885,
    llegó [0.2032, -0.0071, 0.0972], holding true.
    (Después, ya en el destino, probé por curiosidad yaw -30 -> `unreachable` 4.6 cm; pitch 30 -> `unreachable` 0.8 cm;
    pitch -10 -> `self_collision` codo; z 0.08 -> `self_collision` codo. Ninguna movió nada.)
13. set_hand hand=right position=open -> released "jaladera", held null.
14. home -> ok directo, sin retirar antes la mano.
15. find_objects -> ahora 4 objetos: el mueble "blanco" sin handle y el cajón "gris" con handle en
    [0.2078, -0.0052, 0.0984] (face_x 0.2304). La jaladera se movió 0.3931 - 0.2078 = 0.185 m hacia el robot.
16. status -> las dos manos vacías.

Lo aprendido: el jalón largo hacia el cuerpo pide yaw 60 (dedos girados hacia el centro); con yaw 0 o 30 el codo
o la muñeca chocan con el torso. Con el cajón abierto find_objects parte el mueble en dos objetos y la jaladera
viene en el del cajón, así que hay que buscar "el objeto que tenga handle", no un color.

## Otras escenas y semillas (solo lectura)

- reset_scene cajon_abierto: cajon_abierto_m = [0.2, 0.0, 0.0], jaladera [0.197, 0, 0.092]. La apertura es la
  primera componente del vector.
- reset_scene cajon semillas 1, 2, 3: el mueble y la jaladera no cambian (find_objects da siempre
  [0.3931, -0.0069, 0.0975]); solo se mueven los vasos 1 a 2 cm.

## Controlador (try_skill)

- 1er try_skill: FALLÓ `bad_request: 'text' debe ser texto de 1 a 80 caracteres` — ctx.objects("") no se acepta;
  ahora uso ctx.objects("mueble con jaladera").
- try_skill semilla 3: OK, 11 llamadas, pulled_m 0.1896, opened_m (find_objects) 0.1853.
- Con una copia de depuración (check lanzaba la verdad; ya borrada) en semillas 0 y 1: verdad
  cajon_abierto_m = [0.1896, 0, 0], vasos sin moverse. find_objects mide ~4 mm menos que la verdad.
- Con hand=left (semilla 0): misma secuencia en espejo, verdad 0.1895. La mano izquierda también sirve.

## Verificación

- try_skill desde escena nueva (cajon, semilla 0): OK, 11 llamadas.
- verify_skill (cajon, 2 semillas, 8 px de error de profundidad): OK semilla 0 y OK semilla 1 -> `verificada`.
