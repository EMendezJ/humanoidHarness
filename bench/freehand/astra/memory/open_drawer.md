## Demostración manual — cajon, semilla 0

Preparación: `reset_scene(scene="cajon", seed=0)` → `cajon_abierto_m=[0,0,0]` (verdad para el juez, no para planear movimientos).

Registro en orden. `M(x,y,z; ...)` significa `move_tcp(hand="right", x=x, y=y, z=z, grasp=..., ...)`; `A` = `grasp="arriba"`, `L` = `grasp="lado"`, `line8` = `mode="line", clear_radius=0.08` m. Los parámetros no anotados se omitieron (orientaciones 0°, modo free, radio 0). `S(...)` = `set_hand(hand="right", ...)`. Todas las posiciones de prueba se tomaron con respecto a la jaladera detectada.

1. `find_objects(text="jaladera")` → en el objeto blanco, `handle.position=(0.3931,-0.0069,0.0975)`, eje y, largo 0.089 m. Los dos vasos no tienen `handle`; `match` no identifica jaladeras.
2. `status()` → izquierda y derecha con `held=null`.
3. `M(.3481,-.0249,.0975; A)` → `hand_clearance`, margen -4.6 cm.
4. `M(.3481,-.0249,.1975; A,pitch=55)` → `hand_clearance`, -3.1 cm; subir la mano no basta.
5. `M(.3931,-.0249,.0975; A,line8)` → `hand_clearance`, -4.5 cm con los dedos extendidos.
6. `M(.3931,-.0249,.0975; A,pitch=65,line8)` → `unreachable`, faltan 3.7 cm.
7. `M(.3851,-.0249,.0975; L,yaw=35,line8)` → `unreachable`, faltan 1.3 cm.
8. `M(.3731,-.0349,.0975; L,yaw=35,line8)` → `hand_clearance`, -9.9 cm.
9. `M(.3831,-.0349,.0975; A,pitch=40,line8)` → `hand_clearance`, -11.1 cm.
10. `S(position="hook")` → dedos semidoblados, sin contacto.
11. `M(.3831,-.0349,.0975; A,pitch=40,line8)` → `hand_clearance`, -6.2 cm.
12. `M(.3601,-.0389,.0975; A,pitch=55,line8)` → `hand_clearance`, -5.2 cm.
13. `M(.3381,-.0389,.0975; A,yaw=50,line8)` → posición alcanzada (.3372,-.0387,.0979); la entrada oblicua con espacio delante funciona.
14. `S(position="hook",object="jaladera",fixed=true)` → `held=null`, sin enganche.
15. `S(position="closed",object="jaladera",fixed=true)` → `contact=false, held=null`; todavía lejos. Dedos ya recogidos para acercar la mano.
16. `M(.3831,-.0349,.0975; A,yaw=60,line8)` → `unreachable`, faltan 0.6 cm.
17. `M(.3771,-.0449,.0975; A,yaw=60,line8)` → llegó a (.3734,-.0444,.0991). Para recuperar alcance, acortar x y desplazarse hacia el extremo del lado de la mano.
18. `S(position="hook",object="jaladera",fixed=true)` → `held=null`.
19. `S(position="closed",object="jaladera",fixed=true)` → `contact=true, held="jaladera"`.
20. `M(.3171,-.0449,.0975; A,yaw=60,line8)` → jaló .0572 m, `holding=true`.
21. `M(.2571,-.0449,.0975; A,yaw=60,line8)` → jaló .0577 m, `holding=true`.
22. `M(.1871,-.0449,.0975; A,yaw=60,line8)` → jaló .0722 m, `holding=true`.
23. `S(position="open")` → `released="jaladera"`, ambas manos vacías.
24. `home()` → brazos en espera, `hands.left.held=hands.right.held=null`.
25. `find_objects(text="jaladera")` → ahora el frente gris lleva `handle.position=(.2078,-.0045,.0984)`. Recorrido medido después de soltar: .3931 − .2078 = .1853 m. Ambos vasos siguen sobre la mesa.

## Primera prueba compilada (reset_scene cajon/0 + try_skill open_drawer)
Entrada igual a la demostración: detectar, status, hook, M(.3381,-.0389,.0975; A,yaw=50,line8), closed. En M(.3771,-.0449,.0975; A,yaw=60,line8) y en M(.3711,-.0489,.0975; A,yaw=60,line8), repetir `closed,object="jaladera",fixed=true` desde dedos **ya cerrados** no produjo contacto. Último objetivo (.3831,-.0389,.0975) rechazado: `refused/unreachable` (0.6 cm). Corrección: recuperar el paso hook antes de cerrar en la barra y reconocer el motivo de rechazo tanto en `reason` como en `code`.

## Prueba final y verificación
Desde `reset_scene(scene="cajon",seed=0)`, `try_skill(task="open_drawer")` OK: 15 llamadas, 0.1853 m observados y ambas manos libres. Secuencia: detectar jaladera, status, hook, entrada oblicua, closed, aproximación al extremo, hook, cierre fijo con contacto, tres tirones, open, home, volver a detectar, status. `verify_skill(task="open_drawer",scenes=["cajon"],seeds=2)` → verificada; semillas 0 y 1 OK, 15 llamadas por corrida. Historial en `code/open_drawer/runs.jsonl`.
