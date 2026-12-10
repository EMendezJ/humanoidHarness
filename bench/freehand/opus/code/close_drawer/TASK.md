Goal: Cerrar el cajón abierto del mueble que está sobre la mesa empujándolo de su jaladera hasta que quede abierto menos de 2 cm, y dejar las dos manos libres.
Arguments: none

## Estado inicial
- Escena `cajon_abierto`: un mueble blanco (~16 cm de alto) al centro de la mesa, frente al robot, con su cajón
  (gris) abierto ~20 cm; la jaladera horizontal (eje y, ~9 cm) queda cerca del robot (x ≈ 0.20 m).
  Un vaso rojo a la izquierda y un vaso azul a la derecha.
- Las dos manos libres, en la pose de espera. El mueble y los vasos se mueven un poco entre semillas.

## Prueba de éxito
- La simulación reporta `cajon_abierto_m < 0.02` (el cajón abierto menos de 2 cm).
- `joint_state` muestra que ninguna mano sostiene nada (las dos manos libres).
- En el controlador: después del último movimiento, `find_objects` vuelve a ver la jaladera y está a menos de 2 cm
  de la posición de cerrado (la cara del mueble blanco), es decir se movió hacia adelante (x mayor) lo que estaba
  abierto menos 2 cm; y `joint_state` dice que ninguna mano sostiene algo.
