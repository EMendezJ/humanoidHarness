# close_drawer — exploración

## Intento 1 — `cajon_abierto`, semilla 0

Coordenadas en metros, marco de la pelvis, a partir de `handle.position` de `find_objects`. Los argumentos no escritos conservaron sus valores predeterminados.

| # | Herramienta y argumentos | Datos y resultado |
|---|---|---|
| 0 | `reset_scene {"scene":"cajon_abierto","seed":0}` | Inicio limpio: `cajon_abierto_m: [0.2,0.0,0.0]`, `jaladera: [0.197,0.0,0.092]`; el dict de verdad no contiene las manos. |
| 1 | `find_objects {"text":"jaladera"}` | Detectó el mueble blanco, el cajón gris y los vasos a los lados. Solo el gris tenía `handle`: `[0.2022,-0.006,0.0984]`, `axis: "y"`, `length_m: 0.0907`, `face_x: 0.2229`. Se usa ese campo aunque el objeto no coincida por texto. |
| 2 | `set_hand {"hand":"left","position":"hook"}` | Izquierda en gancho, sin contacto; ambas libres. |
| 3 | `move_tcp {"hand":"left","x":0.1822,"y":0.059,"z":0.1934,"grasp":"arriba","pitch":35,"yaw":30}` | `unreachable`, faltaron 1.8 cm. El punto de espera estaba demasiado atrás. |
| 4 | `move_tcp {"hand":"left","x":0.2322,"y":0.049,"z":0.2034,"grasp":"arriba","pitch":35,"yaw":30}` | Punto de espera adelantado alcanzado: `[0.2336,0.0499,0.2038]`. |
| 5 | `move_tcp {"hand":"left","x":0.2022,"y":0.014,"z":0.0984,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | `hand_clearance` cerca de x=0.22, y=-0.01. |
| 6 | `move_tcp {"hand":"left","x":0.1922,"y":0.029,"z":0.0984,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | Aproximación más lateral y 1 cm más atrás; TCP alcanzado `[0.193,0.0295,0.099]`. |
| 7 | `set_hand {"hand":"left","position":"closed","object":"jaladera","fixed":true}` | `contact: true`, `held: "jaladera"`. |
| 8 | `move_tcp {"hand":"left","x":0.2322,"y":0.029,"z":0.0984,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | Empuje hacia +x: `moved_m: 0.0399`, `holding: true`. |
| 9 | `move_tcp {"hand":"left","x":0.2722,"y":0.029,"z":0.0984,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | `moved_m: 0.0398`, `holding: true`. |
| 10 | `move_tcp {"hand":"left","x":0.3122,"y":0.029,"z":0.0984,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | `moved_m: 0.0393`, `holding: true`. |
| 11 | `move_tcp {"hand":"left","x":0.3522,"y":0.029,"z":0.0984,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | `moved_m: 0.0403`, `holding: true`. |
| 12 | `move_tcp {"hand":"left","x":0.3922,"y":0.029,"z":0.0984,"grasp":"arriba","pitch":35,"yaw":30,"mode":"line","clear_radius":0.08}` | `moved_m: 0.0374`, `holding: true`. Total: 0.1967 m hacia el mueble. El texto dice «jalé» también al empujar, pero el movimiento fue hacia +x. |
| 13 | `set_hand {"hand":"left","position":"open"}` | Soltó la jaladera. |
| 14 | `status {}` | `held: null` en las dos manos. |
| 15 | `find_objects {"text":"jaladera"}` | No detectó la jaladera con la mano aún delante del cajón. |
| 16 | `home {}` | Retiró ambos brazos a espera, sin nada sostenido. |
| 17 | `find_objects {"text":"jaladera"}` | Jaladera visible en el mueble blanco: `[0.3898,-0.0057,0.0985]`, `face_x: 0.4157`. El frente avanzó 0.1928 m: apertura estimada 0.0072 m, menor que 0.02 m. |
