# humanoidHarness — Claude Fable 5.2 maneja un Unitree G1 con manos BrainCo Revo2

Arnés para que un LLM (Claude Fable 5.2) haga pick-and-place con un humanoide Unitree G1 Edu U7 y manos
BrainCo Revo2 de 5 dedos. Funciona en simulación (MuJoCo). **El despliegue en el G1 real está en progreso (WIP)**;
ver [Robot real](#robot-real-wip).

![demo: Fable recoge la mesa con las dos manos](docs/media/demo_recoger_mesa.gif)

Instrucción: *"Recoge la mesa: guarda en la charola azul solo los objetos cilíndricos, usando una mano para cada
uno. Lo que no sea cilindro se queda donde está."* Fable distingue los cilindros de la caja y la pelota, elige el
agarre de lado, toma uno con cada mano y los deja en la charola. Fueron 3 llamadas a la API y ~$0.10.
El panel de abajo muestra el resumen de su razonamiento, lo que dice y cada herramienta con su resultado.
Video completo: [`docs/media/demo_recoger_mesa.mp4`](docs/media/demo_recoger_mesa.mp4) (a velocidad real, 84 s).

Fable 5.2 (`claude-fable-5-2`) ve la cámara de la cabeza y decide **qué** tomar y **dónde** dejarlo,
señalando píxeles. El código local decide **cómo** moverse:

```
Fable 5.2 ──herramientas──► look · inspect_point · pick(x,y,mano,objeto,agarre) · place(x,y,mano) · home
                                │
   píxel → máscara SAM2 + depth D435i → objeto 3D (centro, radio, alto; marco pelvis)
   → plan IK completo (pinocchio, por brazo; agarre "arriba" o "lado")
   → trayectoria articular lenta → rt/lowcmd (modo debug) + rt/brainco/*/cmd (Revo2 de 5 dedos)
```

Cada plan se resuelve completo (todos los puntos de IK) antes de mover el brazo. En el robot real,
cada `pick`, `place` y `home` espera tu Enter.

Dentro de `pick`, siguiendo a HomeBody (Stanford TML):
- **Segmentación.** Con el servidor de SAM2, el objeto se segmenta desde el clic de Fable.
- **Segunda mirada.** Antes de bajar vuelve a mirar desde arriba. Si el objeto se movió menos de 4 cm corrige el agarre; si se movió más, aborta.
- **Verificación.** Al levantar revisa que los dedos hicieron contacto y que el lugar del objeto en la mesa quedó vacío. Si falló, abre la mano y se lo dice a Fable.

| archivo | qué hace |
|---|---|
| `agent.py` | ciclo con Fable 5.2: streaming, herramientas `strict`, historial que solo crece, caching, fallback por rechazo, registro en `runs/` |
| `robot_service.py` | servicio del robot: el único proceso que manda al robot; revisa argumentos, interruptor del operador, stop y registro de auditoría |
| `service_client.py` | cliente del servicio, con la misma `call()` que usa `agent.py` |
| `robot_mcp.py` | servidor MCP (stdio) que da las herramientas del servicio a Claude Code u otro agente MCP |
| `motion.py` | percepción (píxel→3D, máscara SAM2, superficie de apoyo), planes de agarre (arriba/lado) y soltar, ejecución |
| `segment.py` | servidor SAM2 2.1 tiny por ZMQ (GPU en la laptop, CPU en la Jetson) y su cliente |
| `kinematics.py` | IK por brazo (codo hacia afuera), pose de la cámara (`d435_joint` del URDF), TCP de la mano, gravedad |
| `hand_model.py` | BrainCo Revo2 de 5 dedos desde sus URDF/mallas: montaje en la muñeca, 6 comandos → 11 articulaciones, centro del agarre, puntos de su superficie |
| `g1_model.py` | G1 con las Revo2 en lugar de las Dex3, para la simulación y el detector de choques |
| `collision.py` | autocolisión de cada trayectoria planeada (envolventes de las mallas en MuJoCo) |
| `robot_sim.py` | G1 colgado en MuJoCo con mesa, charola y escenas (`recoger_mesa`, `lata_vaso`, `lata_caja`, `cilindro_azul`); graba MP4 con el panel de razonamiento |
| `robot_real.py` | controlador propio en modo debug + BrainCo + cliente de cámara |
| `cam_server.py` | corre en la Jetson: color + depth alineado + intrínsecos por ZMQ |
| `check_real.py` | puesta en marcha paso a paso: cámara, ArUco, mano, brazo |
| `aruco.py` | detección de ArUco/AprilTag (diccionario automático), pose 3D por profundidad y por PnP |
| `calib.py` | calibración de la cámara de la cabeza con un ArUco en el dorso de la mano (convención de HomeBody) |
| `hh.sh`, `start_cam.sh`, `stop_cam.sh`, `start_seg.sh` | arranque en la Jetson del G1 |
| `measurements.py` | registro de costo y tiempo para reportes en `docs/measurements.csv`; ver `docs/MEASUREMENTS.md` |
| `run_skill.py` | corre y verifica skills compiladas (`code/<tarea>/controller.py`, sin IA); ver `docs/agents/compile-skill.md` |
| `selftest_sim.py` | prueba sin API: un oráculo señala los objetos y usa las mismas herramientas |

## Instalación

Python 3.10, dependencias en [`requirements.txt`](requirements.txt). Para el robot real también hace falta
[`unitree_sdk2py`](https://github.com/unitreerobotics/unitree_sdk2_python).

Los modelos del G1 y de la Revo2 **no vienen en este repo**: se toman de un checkout de
[`xr_teleoperate`](https://github.com/unitreerobotics/xr_teleoperate) (carpeta `assets/`). Por defecto se buscan en
`~/xr_teleoperate/assets`; para otra ruta usa estas variables:

| variable | por defecto |
|---|---|
| `FABLE_PICK_URDF` | `~/xr_teleoperate/assets/g1/g1_body29_hand14.urdf` |
| `FABLE_PICK_MJCF` | `~/xr_teleoperate/assets/g1/g1_body29_hand14.xml` |
| `FABLE_PICK_BRAINCO` | `~/xr_teleoperate/assets/brainco_hand` |

Credenciales de la API: `ant auth login` (CLI de Anthropic) o `export ANTHROPIC_API_KEY=...` (de
[platform.claude.com](https://platform.claude.com/settings/keys)).

En la laptop del laboratorio el entorno es un venv encima del env conda `tv` (pinocchio, SDK de Unitree):

```bash
~/miniconda3/envs/tv/bin/python -m venv --system-site-packages .venv
PYTHONNOUSERSITE=1 .venv/bin/pip install anthropic mujoco
```

Ahí usa siempre `PYTHONNOUSERSITE=1` (un numpy de `~/.local` rompe pinocchio).

## Simulación

```bash
MUJOCO_GL=egl PYTHONNOUSERSITE=1 .venv/bin/python selftest_sim.py --seeds 5 --video runs/prueba.mp4   # sin API
PYTHONNOUSERSITE=1 .venv/bin/python robot_service.py --backend sim --viewer --scene lata_caja --record runs/fable.mp4  # terminal 1
PYTHONNOUSERSITE=1 .venv/bin/python agent.py                                                                         # terminal 2
```

`agent.py` solo habla con el servicio del robot. Las opciones del robot (`--backend`, `--scene`, `--viewer`,
`--record`, `--seg-host`, `--arms`, `--view`) van en `robot_service.py`. El video se cierra cuando detienes el
servicio con Ctrl+C.

La demo de arriba, con SAM2 en la GPU de la laptop:

```bash
.venv-seg/bin/python segment.py serve --device cuda &      # venv con torch + sam2; checkpoint en .cache/models/
MUJOCO_GL=egl PYTHONNOUSERSITE=1 .venv/bin/python robot_service.py --backend sim --scene recoger_mesa \
    --seg-host 127.0.0.1 --record runs/demo.mp4 &
PYTHONNOUSERSITE=1 .venv/bin/python agent.py \
    --task "Recoge la mesa: guarda en la charola azul solo los objetos cilíndricos, usando una mano para cada uno."
```

En la simulación el robot es cinemático y no choca con los objetos; al cerrar la mano cerca de un objeto, este
se pega a la mano. Sirve para probar percepción → IK → movimiento y las decisiones de Fable, no la física del
agarre. Las revisiones de seguridad sí son las mismas del robot real: cada plan se revisa contra autocolisión
(brazo contra torso, etc.) y contra un mapa de alturas sacado de la profundidad (mesa, otros objetos), para la
mano y para el objeto que carga; si algo estorba prueba trayectos más altos o se niega a moverse.

### Código del robot real sin el robot (`fake_g1.py`)

`fake_g1.py` envuelve la misma simulación y habla lo mismo que el G1 y su Jetson. Publica `rt/lowstate` y recibe
`rt/lowcmd`. También usa los tópicos `rt/brainco/*` de las manos y responde como `cam_server.py`. Así
`robot_real.py`, `check_real.py` y `robot_service.py --backend fake` corren sin cambios contra la simulación.

El fake usa el dominio DDS 1 en `lo`, como `unitree_mujoco`. El robot real usa el dominio 0. Los clientes eligen
el dominio con `HH_DOMAIN`, que vale 0 si no se define. Un cliente en el dominio 0 no ve al fake. Si otro
proceso ya publica `rt/lowstate` en el mismo dominio, por ejemplo un fake que quedó corriendo, el fake no arranca.
Dos fuentes de estado mezclan sus mensajes sin ningún error.

```bash
python fake_g1.py --scene lata_caja --viewer                                   # terminal 1
HH_DOMAIN=1 python check_real.py status --iface lo                             # terminal 2
python robot_service.py --backend fake --arms left                            # terminal 3: dominio 1, lo
python agent.py                                                                # terminal 4
MUJOCO_GL=egl python selftest_dds.py --scene lata_caja                         # sin API: arranca su propio fake
```

El fake también es cinemático: los brazos siguen el `q` de `rt/lowcmd` exacto y no usa `kp` ni `kd`. Prueba el
código del deploy: DDS, el límite de velocidad del publicador, las manos, el cliente de cámara y las pausas
que esperan tu Enter. No prueba las ganancias ni la física del agarre.

### Servicio del robot (`robot_service.py`)

`robot_service.py` es el único proceso que manda comandos al robot. Un agente le pide herramientas por ZMQ y
nunca toca el robot. El servicio revisa los argumentos de cada llamada y guarda cada llamada en
`runs/<fecha>_service_<backend>/audit.jsonl`. Los límites viven en el servicio, así que ningún agente los cambia:
los brazos que se mueven, la velocidad con un tope por backend y la caja de trabajo de `motion.py`.

El operador arma el robot con un archivo. Un movimiento solo corre si existe `<operator-dir>/armed`. Si borras el
archivo a medio movimiento, los brazos se quedan quietos. Ctrl+C en la terminal del servicio también los detiene.
Con `--backend real`, `--operator-dir` es obligatorio. Los errores tienen la misma forma para todos los clientes:
`code` (`refused`, `rejected`, `stopped`, `disarmed`, `bad_request`, `internal`), `message`, `retry` y `reason`.
Con `refused`, `reason` dice qué rechazó la llamada, por ejemplo `hand_clearance` o `unreachable` (lista en
`motion.REASONS`). Una respuesta correcta trae `text` para el agente, `data` con los mismos datos en JSON para
controladores y pruebas, e `images`. Cada herramienta se declara una sola vez, en `tool_catalog()` de
`robot_service.py`.

```bash
MUJOCO_GL=egl python robot_service.py --backend sim --scene lata_caja --operator-dir /tmp/hh_op   # terminal 1
touch /tmp/hh_op/armed                                                                           # armar
python agent.py --service 127.0.0.1:55620                                                        # terminal 2
MUJOCO_GL=egl python selftest_service.py --seeds 2           # sin API: oráculo, interruptor, stop, argumentos, bajo nivel
MUJOCO_GL=egl python selftest_service.py --backend fake --scenes lata_caja
```

`agent.py` siempre usa el servicio. `--service` cambia la dirección, que por defecto es `127.0.0.1:55620`.

#### Herramientas del servicio

Las herramientas de alto nivel son `look`, `status`, `inspect_point`, `find_objects`, `pick`, `place`, `place_at` y
`home`. `find_objects` encuentra los objetos que sobresalen de la mesa y da su píxel, posición 3D, alto, ancho,
color y, si es un mueble, su jaladera, sin que nadie señale un píxel. `place_at` es `place` con el destino en metros,
por ejemplo dentro de un cajón abierto. `run_skill` corre una skill verificada de `code/` (aparece solo si hay alguna). Las de
bajo nivel son estas:

- `joint_state` lee los ángulos de los brazos, la pose del punto de la herramienta en el marco de la pelvis, los
  dedos y qué sostiene cada mano.
- `depth` regresa la imagen de profundidad en colores y su rango en metros.
- `move_tcp` lleva el punto de la herramienta de una mano a `x`, `y`, `z` en metros, marco de la pelvis. Usa la
  orientación de `pick` (`grasp`, `pitch`, `yaw`), en movimiento articular (`free`) o en línea recta (`line`).
- `set_hand` pone los dedos en `open`, `closed`, `hook` (a medio doblar, para jaladeras) o 6 valores de 0 a 1. Si la
  mano cierra con `object` y los dedos tocan algo, la mano queda marcada como sosteniendo ese objeto. Con
  `fixed: true` el objeto es la jaladera de un mueble: mientras la sostiene, cada `move_tcp` en línea recta con
  `clear_radius` jala o empuja la parte que se mueve. Si la mano abre, suelta lo que sostiene.

Cada `move_tcp` pasa por las mismas revisiones que `pick`: la caja de trabajo, los choques del robot consigo mismo
y la distancia de la mano a la mesa y a los objetos según la imagen de profundidad. Para bajar junto a un objeto,
pasa `clear_radius`: la mano puede entrar en una columna de ese radio alrededor del objetivo, pero la mesa sigue
contando. Con dos brazos libres, las herramientas de bajo nivel piden `hand` explícito.

#### Claude Code por MCP (`robot_mcp.py`)

`robot_mcp.py` es un servidor MCP que solo reenvía llamadas al servicio. Las revisiones, el interruptor, el stop y
la auditoría siguen en el servicio. Si cancelas una herramienta en Claude Code (Esc), el servidor manda un stop
al servicio. Ofrece las 10 herramientas de arriba, sin `sim_objects` ni `feed`.

Primero arranca el servicio en el contenedor, como arriba. Después registra el servidor en Claude Code, en el host:

```bash
claude mcp add g1 -- docker exec -i vanttec-dev bash -lc 'source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /opt/humanoid/venv/bin/activate; cd /vanttec/humanoide/humanoidHarness; exec python robot_mcp.py'
```

Si el servicio corre en otra máquina o puerto, agrega `--service host:puerto` al final del comando.

### Cuánto error aguanta el pick (`selftest_errors.py`)

`selftest_errors.py` corre la prueba del oráculo con errores que tiene el robot real y la simulación no. El
planificador sigue usando los valores nominales, como en el robot antes de calibrar. El oráculo señala el
centro del objeto en la imagen de color, como Fable.

```bash
MUJOCO_GL=egl python selftest_errors.py --depth-shift -8          # profundidad 8 px a la izquierda del color
MUJOCO_GL=egl python selftest_errors.py --cam-error 0,2,0,0,0,0   # cámara: rx,ry,rz en grados, tx,ty,tz en m
MUJOCO_GL=egl python selftest_errors.py --tcp-error=-0.02,0,0     # TCP en m, marco del TCP; los negativos llevan "="
```

Cada objeto termina como OK, FAIL o MISS. FAIL significa que una revisión detectó el problema. MISS significa que
el robot creyó que funcionó y el objeto no quedó en la charola.

Resultado del 30 nov 2026, con 16 picks por configuración: no hubo ningún MISS. Con la profundidad corrida 8 px o
más hacia la izquierda, falla el place del segundo objeto. Lo mismo pasa con 2° de error en el pitch de la cámara. La revisión
de choques ve el objeto que ya está en la charola sobre el punto de destino y se niega a moverse. Con errores
hacia la derecha de hasta 31 px, o de 1° y 1 cm en la cámara, todo sale bien. La simulación acepta errores del
TCP de hasta 5 cm en horizontal, porque pega el objeto a la mano con 2 cm de holgura. Por eso no sirve para
medir esa tolerancia.

## Robot real (WIP)

> **En progreso.** Esto ya funciona en el G1: cámara junto al servicio del equipo, calibración de la cámara con
> ArUco (error de 0.5 cm), mano izquierda, subir y bajar el brazo sin chocar con la cadera, y SAM2 en la CPU de la
> Jetson. Lo que falta: todavía no hay un pick completo exitoso en el robot. Antes de grabar una demo real hay que
> calibrar en la mano real el TCP de la Revo2 y su cierre (`CLOSED`), y validar el registro profundidad→color
> (`cam_server.DEPTH_TX`, corregido el 2026-11-12). Por ahora solo se mueve el brazo izquierdo y la cintura queda
> fija.

### 1. La mesa (lo más importante)

Los brazos del G1 son cortos y la D435i de la cabeza ve hacia abajo a 47.6° con 42.6° de campo vertical.
La zona donde el robot **ve y alcanza a la vez** es pequeña:

- **Superficie de la mesa a la altura del pelvis (±3 cm).** Con la mesa 9 cm más baja, la zona se reduce a la
  quinta parte.
- Objetos entre **28 y 40 cm delante del pelvis** y a menos de **±20 cm** a los lados: una franja de unos
  12 × 40 cm.
- Objetos de 4 a 9 cm de ancho y **8 cm de alto o más** (lata, vaso, caja de jugo): el agarre es lateral y la
  Revo2 mide ~9 cm de canto. Recipiente de borde bajo (≤1.5 cm, tipo charola) al centro, porque las dos manos
  llegan ahí.
- La mano va del lado exterior del objeto con los dedos hacia adelante: deja **8-10 cm libres** a ese lado.
  En la franja caben la charola y un objeto por lado.
- La mano derecha trabaja del lado derecho de la imagen y la izquierda del izquierdo.

### 2. Jetson

```bash
# la cámara la tienen ocupada teleimager y el video_hub de Unitree
sudo systemctl stop teleimager
conda activate tv && python ~/svc_switch.py video_hub_pc4 off    # no persiste tras reiniciar
pip install pyrealsense2                                          # hay wheel aarch64 cp310
python cam_server.py                                              # copia el archivo con scp
# manos: brainco_hand.service corriendo; reinícialo cuando las dos manos estén en verde fijo
```

### 3. Robot en modo debug, colgado

Igual que para el teleop sin `--motion`: robot en el arnés y en modo debug. Al conectarse,
`robot_real.py` sostiene **todas** las articulaciones en la posición en que estén (piernas con kp 300). No usa
`G1_29_ArmController` del teleop, porque esa clase manda los brazos de golpe a la pose cero al crearse.

### 4. Puesta en marcha, en este orden

Solo se mueve el brazo de `--side` (por defecto el izquierdo). El otro brazo se queda congelado en la pose en
que esté al arrancar, sin cambio de torque, y su mano no recibe ningún comando. La cintura y las piernas se
sostienen en sus ángulos de arranque.

```bash
P="PYTHONNOUSERSITE=1 .venv/bin/python"
$P check_real.py cam   --cam-host <IP Jetson>                       # solo lectura: mesa vacía => z igual en todos los puntos
$P check_real.py aruco --cam-host <IP Jetson> --marker-size 0.05    # solo lectura: marcador, mesa, inclinación, PnP vs profundidad
$P check_real.py hand  --side left                                  # abrir (pulgar arriba) / cerrar / abrir
$P check_real.py arm   --side left --aruco <id>                     # pose de espera y flotar 12 cm sobre el marcador
```

- `aruco`: `--marker-size` es el lado del **cuadro negro** medido con regla. El script prueba solo los
  diccionarios comunes (4x4 a 7x7, original, AprilTag 36h11). Interpreta así los resultados:
  - el lado medido por profundidad debe coincidir con el impreso;
  - la diferencia entre PnP y profundidad debe ser menor de 10 mm;
  - `z` debe estar entre −0.03 y +0.03;
  - una inclinación de más de 2-3° indica que la mesa no está nivelada respecto al torso.
- Antes del **primer movimiento** a la pose de espera, aleja la mesa. La cámara no ve el borde de la mesa
  pegado al robot, así que ese trayecto solo se revisa contra el propio cuerpo. Acércala cuando la mano esté
  arriba.
- `arm --aruco`: el plan se revisa contra lo que ve la profundidad, así que deja libre el lado exterior del
  marcador. Mide con regla cuánto se desvía del centro del marcador el punto frente a la palma, a media palma.
  Si se desvía, ajusta en `hand_model.py` el montaje (`MOUNT_X`, grosor del adaptador) o el centro del agarre
  (`TCP_ALONG`, `OBJECT_RADIUS`). `CLOSED` (fuerza del cierre) también se afina con la mano real.

### Este laboratorio: Jetson del G1 con `rpc-camera-guard`

Todo corre **en la Jetson** (`~/humanoidHarness`). La red con los motores ahí es local; por ZeroTier la
latencia es de 40 a 280 ms, demasiada para mandar comandos de motor. `hh.sh` carga el entorno (conda `tv` + `.venv`)
y fija `HH_IFACE=eth0`, `HH_CAM_HOST=127.0.0.1` y `HH_MARKER_SIZE=0.17`.

La cámara de la cabeza es de `rpc-camera-guard.service`, el servicio del equipo, y no se detiene:
`cam_server.py --source rpc` toma el color de su ZMQ y lee la profundidad en paralelo. Después de reiniciar la
Jetson:

```bash
ssh unitree@<jetson> '~/humanoidHarness/hh.sh check_real.py status'      # 0 Hz = modo debug, nadie más manda
ssh unitree@<jetson> 'cat /tmp/rpc_camera_status; ~/humanoidHarness/start_cam.sh'   # "ok mono" y arranca la nuestra
ssh unitree@<jetson> '~/humanoidHarness/hh.sh check_real.py aruco'       # solo lectura
ssh -t unitree@<jetson> '~/humanoidHarness/hh.sh check_real.py arm --side left --aruco 4'
ssh unitree@<jetson> '~/humanoidHarness/hh.sh check_real.py fxcal'       # con el marcador cerca; ver abajo
```

`fxcal` compara el lado del marcador medido con regla contra lo que miden la imagen y la profundidad. Si la
escala focal está corrida, imprime el comando para guardarla en `camera_fx_scale`; `start_cam.sh` la lee al
arrancar.

### 5. Fable

```bash
$P robot_service.py --backend real --arms left --iface enx0c37969f434c --cam-host <IP Jetson> --view \
    --operator-dir ~/hh_operator                                         # terminal 1: confirma cada movimiento aquí
touch ~/hh_operator/armed                                                 # armar; rm para detener y desarmar
$P agent.py                                                               # terminal 2
```

#### Segmentación con SAM2

Con el servidor de SAM2 (`segment.py`) corriendo, `pick` segmenta el objeto bajo el clic de Fable, como en
HomeBody (Stanford TML). Usa todos los puntos de la máscara para el centro (corregido por la curvatura: la cámara
solo ve el frente), el radio y la altura. Antes de bajar vuelve a mirar desde la pose de pre-agarre: si el objeto
se movió menos de 4 cm corrige el agarre, y si se movió más, aborta. Al levantar revisa que su lugar en la mesa
haya quedado vacío. Sin el servidor, el pick usa la profundidad alrededor del clic como antes.

Para crear `.venv-seg` en la laptop (GPU RTX 50, CUDA 12.8):

```bash
python3 -m venv .venv-seg
.venv-seg/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
.venv-seg/bin/pip install sam2 opencv-python-headless pyzmq numpy
mkdir -p .cache/models && wget -O .cache/models/sam2.1_hiera_tiny.pt \
    https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt
```

```bash
ssh -t unitree@<jetson> '~/humanoidHarness/start_seg.sh'      # Jetson: CPU, núcleos 3-7, ~4 s por máscara
.venv-seg/bin/python segment.py serve --device cuda             # laptop con GPU (sim): ~0.03 s
```

`hh.sh` usa `HH_SEG_HOST=127.0.0.1`. El agente pregunta al arrancar si el servidor responde; si no responde,
sigue sin SAM2. `--seg-host` elige otro servidor.

`--arms left` bloquea el brazo derecho igual que `check_real.py`, y Fable recibe en sus instrucciones que solo
puede usar la mano izquierda.

- Velocidad articular por defecto de 0.4 rad/s (`--speed`). El hilo que publica limita además a 1.0 rad/s.
- Caja de seguridad para el TCP en `motion.WORKSPACE`.
- **Ctrl+C durante un movimiento** deja los brazos quietos donde están y le avisa a Fable, sin salir del
  programa. Otro Ctrl+C en el prompt sí sale. Al salir se deja de publicar `rt/lowcmd`: deja el robot en
  `home` y ten el control a la mano.
- Notas de hardware: según las notas de BFM-Zero, el roll del hombro derecho llegaba al tope de torque. Si la
  mano derecha no llega, usa la izquierda.

## Costos y opciones

Fable 5.2 cuesta $8 / $40 por MTok (caché $0.20). Cada foto de 640×480 son unos 400 tokens. El agente
imprime el costo de cada llamada y el total de la sesión.

- `--effort` (por defecto `high`): `medium` contesta más rápido y más barato; `xhigh` para tareas largas.
- `--fast`: genera tokens unas 2.5 veces más rápido a precio doble.
- Fallback por rechazo activado (`fallbacks: "default"`, beta `server-side-fallback-2026-07-01`): si un
  clasificador declina, la API reintenta con otro modelo y el agente avisa. Quítalo en `agent.py` si no lo
  quieres.

## Pendientes

- Primer pick completo en el G1 real (WIP): calibrar `TCP_OFFSET` y cierre de la Revo2 en la mano real; confirmar
  el registro profundidad→color con un objeto parado; luego los dos brazos.
- Agarre de pinza para objetos planos (desarmador, plumón): hoy se piden ~4 cm de alto.
- Profundidad estéreo aprendida (Fast-FoundationStereo con el par IR, como HomeBody) para objetos delgados y espuma.
- Inclinar la cintura hacia adelante (waist pitch) ampliaría mucho la zona útil. La cinemática ya trabaja en el
  marco del torso; faltaría usar el ángulo de cintura medido para "arriba" y para la superficie de apoyo.
- Ajedrez (v2): tablero con AprilTags y homografía en vez de que Fable señale casillas, más python-chess para
  validar jugadas.

## Licencia

MIT, ver [`LICENSE`](LICENSE). Los modelos del G1 y de la Revo2 que se usan desde `xr_teleoperate` no forman parte
de este repo y conservan sus propias licencias.
