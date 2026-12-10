Goal: Abrir el cajón del mueble que está sobre la mesa jalándolo de su jaladera, hasta al menos 17 cm, y dejar las dos manos libres.
Arguments: none

## Estado inicial
Escena `cajon`: un mueble blanco con un cajón cerrado (`cajon_abierto_m` = 0.0) al centro de la mesa, con una
jaladera horizontal (eje y) en su frente, cerca de x≈0.39, y≈0, z≈0.10 en el marco de la pelvis. Un vaso rojo a
la izquierda y uno azul a la derecha. Las dos manos arriba y vacías.

## Prueba de éxito
- La simulación muestra `cajon_abierto_m` >= 0.17 (el cajón abierto al menos 17 cm).
- `status` muestra que ninguna mano sostiene nada (las dos manos libres).
- Los vasos no se movieron más de 2 cm.
