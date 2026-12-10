Goal: Abrir el cajón del mueble que está sobre la mesa jalándolo de su jaladera, hasta al menos 17 cm, y dejar las dos manos libres.
Arguments: open_m=0.19 (cuánto jalar el cajón, en metros; de 0.17 a 0.20), hand="auto" (auto = la mano del lado de la jaladera y la otra como respaldo; o "left" / "right")

## Estado inicial

- Escena `cajon`: un mueble blanco sobre la mesa frente al robot, con un cajón cerrado
  (`cajon_abierto_m` = 0) y una jaladera horizontal al frente.
- Puede haber vasos sobre la mesa a los lados del mueble; no se tocan.
- Las dos manos están vacías, en la pose de espera.

## Prueba de éxito

- Verdad del simulador (`check`): `cajon_abierto_m` vale al menos 0.17 m después de correr, y los vasos
  no se movieron (menos de 2 cm).
- Con herramientas (dentro del controlador): `status`/`joint_state` dicen que ninguna mano sostiene nada
  (`held` = null en las dos), y `find_objects` ve la jaladera del mueble al menos 17 cm más cerca del
  robot (x menor) que al inicio.
