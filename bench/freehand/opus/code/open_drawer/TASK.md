Goal: Abrir el cajón del mueble que está sobre la mesa jalándolo de su jaladera, hasta al menos 17 cm, y dejar las dos manos libres.
Arguments: none

## Estado inicial
- Escena `cajon`: un mueble blanco (~16 cm de alto) al centro de la mesa, frente al robot, con un cajón cerrado
  y una jaladera horizontal (eje y, ~9 cm) en su cara frontal; un vaso rojo a la izquierda y un vaso azul a la derecha.
- Las dos manos libres, en la pose de espera. El mueble y los vasos se mueven un poco entre semillas.

## Prueba de éxito
- La simulación reporta `cajon_abierto_m >= 0.17` (el cajón abierto al menos 17 cm).
- `status` / `joint_state` muestran que ninguna mano sostiene nada (las dos manos libres).
- En el controlador: después del último movimiento, `find_objects` vuelve a ver la jaladera y está al menos
  17 cm más cerca del robot (x menor) que al inicio, y `joint_state` dice que ninguna mano sostiene algo.
