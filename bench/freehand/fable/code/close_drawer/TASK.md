Goal: Cerrar el cajón abierto del mueble que está sobre la mesa empujándolo con su jaladera, hasta que quede abierto menos de 2 cm, y dejar las dos manos libres.
Arguments: hand="auto" (auto = la mano del lado de la jaladera y la otra como respaldo; o "left" / "right")

## Estado inicial

- Escena `cajon_abierto`: un mueble blanco sobre la mesa frente al robot, con su cajón abierto
  (`cajon_abierto_m` ≈ 0.20) y una jaladera horizontal al frente del cajón.
- Puede haber otros objetos sobre la mesa a los lados del mueble; no se tocan.
- Las dos manos están vacías, en la pose de espera.

## Prueba de éxito

- Verdad del simulador (`check`): `cajon_abierto_m` vale menos de 0.02 m después de correr, los demás
  objetos no se movieron (menos de 2 cm) y el resultado dice que ninguna mano sostiene nada.
- Con herramientas (dentro del controlador): `find_objects` no dice cuánto está abierto el cajón (a 2 cm ya ve
  cajón y mueble como una sola pieza), así que la prueba es el tope: la mano empuja la jaladera hacia el
  mueble, la suelta, y `find_objects` ve que la jaladera avanzó menos de 5 mm con ese empujón. Además `status`
  dice que ninguna mano sostiene nada (`held` = null en las dos).
