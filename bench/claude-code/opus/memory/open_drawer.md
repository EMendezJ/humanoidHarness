# open_drawer — exploración (escena cajon, semilla 0)

## Intento 1 (éxito)
Estado inicial (reset_scene): jaladera [0.397, 0.0, 0.092], cajon_abierto_m 0.0, vaso_rojo y=+0.25, vaso_azul y=-0.25.

1. `find_objects(text="jaladera")` → objeto blanco (mueble) con `handle`: position [0.3931, -0.0069, 0.0975],
   axis "y", length 0.089, face_x 0.419. Mueble no alcanzable como objeto, pero la jaladera sí.
2. `set_hand(right, hook)` → ok, sin contacto.
3. `move_tcp(right, x=0.33, y=-0.007, z=0.0975, grasp=lado)` → **self_collision** (torso vs right_shoulder_yaw).
4. `move_tcp(right, x=0.33, y=-0.007, z=0.0975, grasp=arriba)` → **hand_clearance** (x=0.28 y=-0.16).
5. `move_tcp(right, x=0.33, y=-0.03, z=0.18)` → ok (pre-aproximación alta).
6. `move_tcp(right, x=0.393, y=-0.007, z=0.17)` → ok (encima de la jaladera).
7. `move_tcp(right, x=0.393, y=-0.007, z=0.0975, line, clear_radius=0.05)` → **self_collision** (hombro vs torso).
8. mismo con pitch=30 → **hand_clearance** (x=0.44, margen -1.3 cm: dedos contra el frente).
9. mismo con pitch=10 → **hand_clearance**; con x=0.38 pitch=10 → **hand_clearance**;
   con clear_radius=0.08 pitch=10 → **self_collision**.
10. `move_tcp(right, x=0.393, y=-0.03, z=0.0975, line, clear_radius=0.06)` → **ok**. Clave: agarrar la jaladera
    ~2.3 cm a la derecha de su centro (y = handle_y - 0.023) para que el hombro no choque con el torso.
11. `set_hand(right, closed, object="jaladera", fixed=true)` → contacto, mano sostiene la jaladera.
12. `move_tcp(right, x=0.193, y=-0.03, z=0.0975, line, clear_radius=0.06)` → **unreachable** (faltan 1.3 cm).
13. `move_tcp(right, x=0.293, ...)` → ok, jaló 9.8 cm (moved_m 0.0985).
14. `move_tcp(right, x=0.213, ...)` → **self_collision** (torso vs right_elbow); x=0.243 → **self_collision**.
15. `move_tcp(right, x=0.243, ..., yaw=30)` → ok, jaló 5.1 cm. Clave: yaw 30 saca el codo del torso.
16. `move_tcp(right, x=0.213, ..., yaw=30)` → ok, jaló 3.0 cm. Total ≈ 17.9 cm.
17. `set_hand(right, open)` → soltó la jaladera.
18. `move_tcp(right, x=0.213, y=-0.03, z=0.17, line, clear_radius=0.06, yaw=30)` → ok (sube, sale de la jaladera).
19. `home` → ok, manos vacías.
20. `find_objects()` → el cajón aparece como objeto gris con handle position [0.2155, -0.0041, 0.0984],
    face_x 0.2391. Apertura = 0.419 - 0.239 = 0.18 m (jaladera 0.393 → 0.2155 = 17.8 cm). Manos vacías.

## Compilado
- try_skill (semilla 0): OK, opened_m 0.19 (tramo final hasta hx-0.20 con yaw 30 sí alcanzó).
- verify_skill cajon, semillas 0 y 1: OK las dos → verificada.

## Lecciones
- Apertura medible con find_objects: diferencia del face_x / x de la jaladera antes y después.
- Margen fino (17.8 vs 17): en el controlador intentar jalar un poco más (hasta ~0.19-0.20) y retroceder ante
  unreachable/self_collision.
