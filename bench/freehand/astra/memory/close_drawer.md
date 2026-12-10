## Demostración — `cajon_abierto`, semilla 0

Preparación: `reset_scene(scene="cajon_abierto",seed=0)`; la corredera empieza con 0.200 m de apertura. Para los movimientos se usó la barra detectada, no las coordenadas de la verdad del simulador.

En orden, `M(x,y,z,yaw)` = `move_tcp(hand="right",x=x,y=y,z=z,yaw=yaw,grasp="arriba",mode="line",clear_radius=0.08)` y `S(...)` = `set_hand(hand="right",...)`. Distancias en m.

1. `find_objects(text="jaladera")`: cuatro objetos; barra del frente gris en (.2022,-.0060,.0984), eje y, longitud .0907. Los vasos y la parte blanca no tienen `handle`.
2. `status()`: ambas manos libres.
3. `S(position="hook")`: dedos medio doblados, sin contacto.
4. `M(.1862,-.044,.0984,60)`: `refused/self_collision`, torso contra pulgar, en la entrada directa.
5. `M(.2022,-.126,.1584,50)`: llegó a (.2023,-.1263,.1588); la entrada alta y por fuera deja sitio al brazo.
6. `M(.1862,-.044,.0984,60)`: `refused/self_collision`, torso contra hombro. Cambiar también el punto y la orientación del agarre.
7. `M(.2002,-.048,.0984,40)`: llegó a (.2005,-.0479,.0983). Funcionó al reducir el giro y apuntar cerca del extremo y en el plano de la barra.
8. `S(position="closed",object="jaladera",fixed=true)`: `contact=true`, `held="jaladera"`.
9. `M(.2702,-.048,.0984,40)`: avance .0694, `holding=true`.
10. `M(.3402,-.048,.0984,40)`: avance .0697, `holding=true`.
11. `M(.3982,-.048,.0984,40)`: avance .0562 hasta (.3958,-.048,.0995), `holding=true`. Aumentar x mantuvo el empuje recto.
12. `S(position="open")`: `released="jaladera"`.
13. `home()`: brazos en espera, manos libres.
14. `find_objects(text="jaladera")`: barra en (.3869,-.0056,.0985), ahora en el segmento blanco del mueble. Avance visual .1847; de la carrera inicial de .200 quedan unos .0153 (<.02). La posición detectada del frente cambia ligeramente según la segmentación.
15. `status()`: `left.held=null` y `right.held=null`.

## Prueba y verificación del controlador

`reset_scene(scene="cajon_abierto",seed=0)` + `try_skill(task="close_drawer")`: OK, 13 llamadas en 3.6 s. Secuencia de la demostración sin las dos poses rechazadas; el punto de agarre se calculó con el largo detectado (y=-.04835). Apertura estimada por la cámara: .0153 m, ambas manos vacías y `check` aprobado.

`verify_skill(task="close_drawer",scenes=["cajon_abierto"],seeds=2)` → **verificada**, semilla 0 (13 llamadas, 3.7 s) y semilla 1 (13 llamadas, 3.4 s). En ambas corridas el juez exigió apertura real <.020 m y la lectura final de ambas manos libres. Registros en `code/close_drawer/runs.jsonl`.
