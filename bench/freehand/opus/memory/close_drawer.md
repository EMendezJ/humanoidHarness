# close_drawer — memoria de exploración (escena cajon_abierto)

## Intento 1 (semilla 0)
- reset_scene(cajon_abierto, 0) -> verdad: jaladera [0.197,0,0.092], cajon_abierto_m 0.2.
- find_objects("jaladera") -> 4 objetos: rojo (0.335,+0.242), blanco=mueble (0.349,0.001, alto 16 cm),
  gris=cajón abierto (0.273,-0.011) con handle {position [0.2022,-0.006,0.0984], axis y, length 0.0907, face_x 0.2229},
  azul (0.355,-0.245). La cara del cajón es más ancha que el mueble (en la imagen ~110-590 px).
- set_hand(right, hook) -> ok, sin contacto.
- move_tcp(right, 0.14,-0.029,0.098) yaw 0 -> REFUSED unreachable (2.5 cm); yaw 20/35 -> REFUSED self_collision (torso vs codo/muñeca).
- varios (x 0.15-0.17, y -0.03..-0.06, yaw 0-35) -> REFUSED unreachable / self_collision.
- desde arriba (x 0.19, z 0.18-0.25) -> REFUSED unreachable / self_collision.
- grid free (grasp arriba/lado, x 0.18/0.20, y -0.045/-0.03, z 0.085/0.098, yaw 0-60, pitch 0-60, clear_radius 0.08)
  -> ningún OK: yaw<=20 self_collision/unreachable; yaw>=40 hand_clearance en x=0.22 y=-0.16 (margen +0.3..+1 cm):
  el camino desde la pose de espera roza el borde derecho de la cara del cajón.
- move_tcp(right, 0.20,-0.03,0.098, yaw 40, line, cr 0.08) desde espera -> REFUSED hand_clearance (x=0.21 y=-0.10, +1.0 cm).
- Staging: move_tcp(right, 0.16,-0.20,0.10, yaw 0) OK; (0.16,-0.20,0.10,yaw30) OK; (0.18,-0.20,0.10,yaw30) OK;
  (0.17,-0.18,0.12,yaw20) OK; (0.15,-0.16,0.12, yaw 30) OK  <- usada.
- Entrar en línea (cr 0.08, yaw 35): (0.17,-0.10,0.10) OK -> (0.19,-0.06,0.09) OK -> (0.202,-0.029,0.086) OK
  (= hx, hy-0.023, hz-0.0125, como en open_drawer).
- set_hand(right, open) OK; set_hand(right, closed, object=jaladera, fixed=true) -> contacto, held jaladera.
- Empujar (line, cr 0.08, y=-0.029, z=0.086): x=0.252 yaw 35 OK (5.0 cm); 0.302 yaw 20 OK (5.0); 0.352 yaw 0 OK (5.0);
  0.402 yaw 0 OK (4.9).
- set_hand(right, open) -> soltó jaladera. home() OK. status: dos manos vacías.
- find_objects: ya no hay objeto gris; el mueble blanco (0.466,-0.006) tiene la jaladera en [0.3931,-0.0057,0.0975],
  face_x 0.4185. => cajón cerrado (la cara se movió 0.1956 = lo que estaba abierto). FUNCIONÓ.

## Intento 2 (semilla 0, repetición) — el camino de IK depende de los movimientos previos
- Con staging directo (0.15,-0.16,0.12,yaw30) desde la pose de espera, la entrada en línea falla:
  (0.17,-0.10,0.10,yaw35,line) REFUSED self_collision (torso vs right_shoulder_yaw); (0.202,-0.029,0.086) REFUSED
  hand_clearance (x=0.21 y=-0.02, +0.6 cm); el cierre sin contacto no sostiene; empujes REFUSED self_collision;
  x=0.43 REFUSED unreachable (0.7 cm).
- Repetir la secuencia exacta del intento 1 vuelve a funcionar (determinista).
- Variantes de staging antes de la entrada en línea: B = sólo (0.16,-0.20,0.10,yaw0) -> OK; A, C, E OK;
  D = sólo (0.18,-0.20,0.10,yaw30) -> REFUSED self_collision en (0.17,-0.10,0.10). Uso B.

## Intento 3 (semilla 0): tope del cajón
- B + entrada en línea + agarre + empuje a 0.252/0.302/0.352 (5 cm c/u) y 0.392 (3.8 cm) OK; luego 0.42 -> la mano se
  movió 2.7 cm (moved_m es de la mano), pero tras soltar y home la jaladera está en x=0.393: el cajón se detiene en el
  tope (cerrado) y la mano lo pasa. Sobre-empujar no hace daño y prueba que topó.

## Secuencia que funcionó (en relativo a la jaladera h = (hx,hy,hz) de find_objects)
set_hand(right, hook) -> move_tcp(right, hx-0.042, hy-0.194, hz+0.002, yaw 0, free)
-> line cr 0.08 yaw 35: (hx-0.032, hy-0.094, hz+0.002) -> (hx-0.012, hy-0.054, hz-0.008) -> (hx, hy-0.023, hz-0.0125)
-> set_hand(open) -> set_hand(closed, object=jaladera, fixed=true)
-> line cr 0.08: x=hx+0.05 yaw 35 -> hx+0.10 yaw 20 -> hx+0.15 yaw 0 -> hx+0.225 yaw 0 (llegó a 0.423; cajón topó)
-> set_hand(open) -> home -> find_objects: jaladera en 0.393 (avanzó 0.191, la mano la pasó 3.0 cm) -> joint_state: manos libres.

## Compilar
- controller.py escrito con esa secuencia; try_skill desde reset (semilla 0): OK, 16 llamadas, pushed 0.191, overshoot 0.030.

## Verificar
- verify_skill(close_drawer, [cajon_abierto], 2 semillas): semilla 0 OK, semilla 1 OK -> verificada.
