# open_drawer — memoria de exploración

## Intento 1 (escena cajon, semilla 0)
- reset_scene(cajon, seed 0) -> verdad: jaladera [0.397, 0.0, 0.092], cajon_abierto_m 0.0
- find_objects(text="jaladera") -> objeto 2 blanco (mueble) pos [0.4657,-0.006,0.0806], alto 0.16;
  handle: position [0.3931,-0.0069,0.0975], axis y, length 0.089, face_x 0.419. Mueble no alcanzable (le faltan 2 cm),
  pero la jaladera está más cerca.
- set_hand(right, hook) -> ok, sin contacto (mano libre).
- move_tcp(right, 0.33,-0.007,0.0975) -> REFUSED hand_clearance (mano tocaría algo en x=0.28 y=-0.16).
- move_tcp(right, 0.30,-0.007,0.15) -> REFUSED self_collision (torso vs right_shoulder_yaw).
- move_tcp(right, 0.33,-0.007,0.0975, grasp=lado) -> REFUSED self_collision.
- move_tcp(right, 0.33,-0.03,0.0975) -> OK (y desplazada 2.3 cm a la derecha del centro de la jaladera funciona).
  (también OK con yaw 30 y 15; y=-0.007 con yaw 30 OK)
- move_tcp(right, 0.393,-0.03,0.0975, line, clear_radius 0.05) -> REFUSED hand_clearance (x=0.44, margen -4.5 cm: los dedos
  pasan la cara del cajón). Con clear_radius 0.08 -> OK. x=0.38/0.37 con 0.05 OK; pitch 60 -> unreachable.
- set_hand(right, hook, object=jaladera, fixed) con la mano ya en hook -> sin cambio. Abrir + hook -> medida 0.55, contact false,
  NO sostiene (probado en x 0.385-0.40, z 0.0975-0.11). => hook no sirve aquí.
- set_hand(right, closed, object=jaladera, fixed=true) en (0.393,-0.03,0.0975) y en (0.393,-0.03,0.085) -> contact true,
  held 'jaladera'. FUNCIONA.
- Jalar (mode line, clear_radius 0.08, z=0.085, y=-0.03):
  - x=0.203 en un tramo -> REFUSED self_collision (torso vs right_elbow).
  - x=0.30 -> OK, jaló 9.2 cm.
  - x=0.25/0.22/0.28/0.27/0.26 yaw 0 -> REFUSED self_collision (codo/hombro vs torso).
  - x=0.25 yaw 20 -> OK, jaló 5.0 cm.
  - x=0.20 yaw 20 -> REFUSED self_collision; x=0.20 yaw 35 -> OK, jaló 5.1 cm.
- set_hand(right, open) -> soltó 'jaladera'. home() -> OK, manos vacías.
- find_objects() -> el cajón (objeto gris) con jaladera en x=0.206 (antes 0.393): abierto 18.7 cm. ÉXITO.

### Secuencia que funcionó (resumen)
find_objects -> set_hand(right, open) -> move_tcp(right, hx-0.063, hy-0.023, hz) free ->
move_tcp(right, hx, hy-0.023, hz-0.0125, line, clear_radius 0.08) -> set_hand(right, closed, object=jaladera, fixed=true) ->
move_tcp line a x=hx-0.093 (yaw 0) -> x=hx-0.143 (yaw 20) -> x=hx-0.193 (yaw 35) -> set_hand(right, open) -> home ->
find_objects (jaladera x bajó >= 17 cm).
Lección: con la mano derecha jalando cerca del centro, el codo choca con el torso; aumentar yaw (dedos hacia el centro) lo evita.

## Compilación (try_skill, cajon semilla 0)
- 1er controller: set_hand(open) y luego move_tcp de acercamiento -> REFUSED hand_clearance (x=0.42, margen -4.6 cm):
  con la mano abierta los dedos tocan la cara del mueble. Además el error llega como code 'refused/hand_clearance'.
- Arreglo: acercarse con set_hand(hook), entrar en línea, luego open + closed(object=jaladera, fixed). try_skill OK:
  abierto 18.7 cm, manos libres.

## Verificación
- verify_skill(open_drawer, [cajon], 2 semillas): semilla 0 OK, semilla 1 OK -> verificada.
