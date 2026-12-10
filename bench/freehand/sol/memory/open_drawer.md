# open_drawer — exploración

## Intento 1 — `cajon`, semilla 0

Los destinos se calcularon con la posición de `handle` de `find_objects`, en metros en el marco de la pelvis. Cada fila es una llamada en orden. Los argumentos omitidos tomaron los valores predeterminados.

| # | Herramienta y argumentos | Datos y resultado |
|---|---|---|
| 0 | `reset_scene {"scene":"cajon","seed":0}` | Inicio limpio. La verdad para `check` incluye `cajon_abierto_m: [0.0,0.0,0.0]`, `jaladera`, `vaso_rojo` y `vaso_azul`; el estado de manos no está en ese diccionario. |
| 1 | `find_objects {"text":"jaladera"}` | Se detectaron dos vasos a los lados y el mueble blanco. El mueble no coincidió por texto, pero su `handle` tenía `position: [0.3931,-0.0069,0.0975]`, `axis: "y"`, `length_m: 0.089` y `face_x: 0.419`. |
| 2 | `set_hand {"hand":"left","position":"open"}` | Mano abierta; ambas vacías. |
| 3 | `move_tcp {"hand":"left","x":0.3481,"y":0.0131,"z":0.0975,"grasp":"lado"}` | `self_collision` (torso y hombro izquierdo). |
| 4 | `move_tcp {"hand":"left","x":0.3481,"y":0.0131,"z":0.0975,"grasp":"arriba"}` | `hand_clearance` cerca de x=0.44, y=0.00. |
| 5 | `move_tcp {"hand":"left","x":0.3481,"y":0.0231,"z":0.1525,"grasp":"arriba","pitch":35}` | `hand_clearance` cerca de x=0.44, y=0.01. |
| 6 | `move_tcp {"hand":"left","x":0.3131,"y":0.0481,"z":0.1925,"grasp":"arriba","pitch":35}` | Punto de espera seguro por delante y encima de la jaladera. TCP alcanzado: [0.3129,0.0479,0.1923]. |
| 7 | `move_tcp {"hand":"left","x":0.3931,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"mode":"line","clear_radius":0.08}` | `hand_clearance` cerca de x=0.48, y=0.00, con los dedos abiertos. |
| 8 | `move_tcp {"hand":"left","x":0.3661,"y":0.0231,"z":0.1095,"grasp":"arriba","pitch":65,"mode":"line","clear_radius":0.08}` | `unreachable`, faltaron 1.2 cm. |
| 9 | `move_tcp {"hand":"left","x":0.3661,"y":0.0331,"z":0.1025,"grasp":"arriba","pitch":35,"mode":"line","clear_radius":0.08}` | `hand_clearance` cerca de x=0.46, y=0.02. |
| 10 | `move_tcp {"hand":"left","x":0.3751,"y":0.0331,"z":0.1005,"grasp":"lado","mode":"line","clear_radius":0.08}` | `hand_clearance` cerca de x=0.47, y=0.05. |
| 11 | `move_tcp {"hand":"left","x":0.3781,"y":0.0331,"z":0.1025,"grasp":"lado","yaw":55,"mode":"line","clear_radius":0.08}` | `unreachable`, faltaron 3.3 cm. |
| 12 | `move_tcp {"hand":"left","x":0.3431,"y":0.0331,"z":0.1025,"grasp":"lado","yaw":20,"mode":"line","clear_radius":0.08}` | `hand_clearance` cerca de x=0.44, y=0.02. |
| 13 | `move_tcp {"hand":"left","x":0.3161,"y":0.0331,"z":0.0975,"grasp":"arriba","pitch":35,"mode":"line","clear_radius":0.08}` | `hand_clearance` cerca de x=0.41, y=0.02. |
| 14 | `set_hand {"hand":"left","position":"hook"}` | Dedos parcialmente doblados; sin contacto ni objeto sostenido. |
| 15 | `move_tcp {"hand":"left","x":0.3931,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"mode":"line","clear_radius":0.08}` | Llegó con los dedos en gancho: TCP [0.3915,0.0130,0.0977]. |
| 16 | `set_hand {"hand":"left","position":"hook","object":"jaladera","fixed":true}` | No registró agarre (`contact: null`, `held: null`); repetir `hook` no cierra más los dedos. |
| 17 | `set_hand {"hand":"left","position":"closed","object":"jaladera","fixed":true}` | Contacto confirmado; izquierda sostiene `jaladera`, derecha libre. |
| 18 | `move_tcp {"hand":"left","x":0.3415,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"mode":"line","clear_radius":0.08}` | Jaló `moved_m: 0.0499`, siguió sosteniendo. |
| 19 | `move_tcp {"hand":"left","x":0.2915,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"mode":"line","clear_radius":0.08}` | Jaló `moved_m: 0.0497`, siguió sosteniendo. |
| 20 | `move_tcp {"hand":"left","x":0.2415,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"mode":"line","clear_radius":0.08}` | `self_collision` entre ejes de muñeca izquierda. |
| 21 | `move_tcp {"hand":"left","x":0.2415,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":15,"mode":"line","clear_radius":0.08}` | El mismo `self_collision`; reducir pitch no sirvió. |
| 22 | `move_tcp {"hand":"left","x":0.2615,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | Tramo más corto con giro de muñeca: `moved_m: 0.0299`. |
| 23 | `move_tcp {"hand":"left","x":0.2315,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | `moved_m: 0.0299`. |
| 24 | `move_tcp {"hand":"left","x":0.2015,"y":0.0131,"z":0.0975,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | `moved_m: 0.0299`. TCP final [0.2022,0.0126,0.0976]. Jalón acumulado reportado: 0.1893 m. |
| 25 | `set_hand {"hand":"left","position":"open"}` | `released: "jaladera"`; ninguna mano sostiene algo. |
| 26 | `status {}` | Ambas manos tienen `held: null`. |
| 27 | `find_objects {"text":"jaladera"}` | Detectó las paredes desplegadas del cajón, pero no reportó `handle` con el cajón abierto. Para la comprobación del controlador, usar el avance de cada jalón y el estado de las manos; validar la apertura real con `check`. |
