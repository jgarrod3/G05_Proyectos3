# PRII3 - Robots Inteligentes (Grupo 5)

Workspace de ROS 2 del Grupo 5 para el Proyecto RII 3 (EUROBOT 2027). Contiene el trabajo de
los cuatro sprints: control de turtlesim (Sprint 1), movimiento y evitación de obstáculos con
TurtleBot3 y JetBot (Sprint 2), navegación con Nav2 por el laboratorio F1L3 (Sprint 3) y
navegación sobre el tablero Eurobot guiada por odometría y por la cámara cenital (Sprint 4).

## Índice

1. [Instalación](#instalación)
2. [Paquetes del workspace](#paquetes-del-workspace)
3. [Sprint 1: turtlesim](#sprint-1-turtlesim)
4. [Sprint 2: movimiento y evitación de obstáculos](#sprint-2-movimiento-y-evitación-de-obstáculos)
5. [Sprint 3: navegación por el laboratorio F1L3](#sprint-3-navegación-por-el-laboratorio-f1l3)
6. [Sprint 4: navegación en el tablero Eurobot](#sprint-4-navegación-en-el-tablero-eurobot)

## Instalación

**Requisitos:** Ubuntu 22.04 y ROS 2 Humble.

```bash
# 1. Clonar el repositorio como workspace
git clone https://github.com/jgarrod3/G05_Proyectos3.git ~/g05_prii3_ws
cd ~/g05_prii3_ws

# 2. Dependencias (Gazebo, TurtleBot3, Nav2, OpenCV...)
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y ros-humble-turtlesim ros-humble-gazebo-ros-pkgs \
    ros-humble-turtlebot3 ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-navigation2 \
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-cv-bridge python3-opencv
rosdep install --from-paths src --ignore-src -r -y

# 3. Compilar y cargar el entorno
colcon build
source install/setup.bash
```

En cada terminal nueva hay que volver a cargar el entorno:

```bash
source /opt/ros/humble/setup.bash && source ~/g05_prii3_ws/install/setup.bash
```

Los launch de simulación de los sprints 3 y 4 fijan ellos mismos `TURTLEBOT3_MODEL`. Para el
Sprint 2 hay que exportarlo antes (ver su apartado).

## Paquetes del workspace

| Paquete | Sprint | Contenido |
|---|---|---|
| `g05_prii3_turtlesim` | 1 | Nodo que dibuja el 5 en turtlesim, con servicios de pausa y reinicio |
| `g05_prii3_move_turtlebot` | 2 | `draw_number`, `collision_avoidance` y `obstacle_avoidance` en simulación (TurtleBot3) |
| `g05_prii3_move_jetbot` | 2 | Los mismos nodos para el JetBot real |
| `g05_prii3_nav_turtlebot` | 3 | Mundo F1L3 en Gazebo, mapa y nodos de navegación (simulación) |
| `g05_prii3_nav_jetbot` | 3 | Mapa real de F1L3 y nodos de navegación para el JetBot |
| `g05_prii3_vision` | 4 | Cámara cenital: un topic por cada ArUco detectado (`overhead_camera`) y visor (`ver_camara`) |
| `eurobot_gazebo` | 4 | Tablero Eurobot en Gazebo y las demos del Sprint 4 en simulación |
| `g05_prii3_eurobot` | 4 | Las demos del Sprint 4 con el JetBot real |
| `Vision_Bueno/` (no es paquete ROS) | 2 | Calibración de la cámara y detección de ArUcos con OpenCV |

## Sprint 1: turtlesim

**PBI 1.1 - Entorno ROS 2.** Comprobación de las variables de entorno:

```bash
printenv | grep -E 'ROS_VERSION|ROS_PYTHON_VERSION|ROS_DISTRO'
```

**PBI 1.2 - Workspace y paquete.** Workspace `g05_prii3_ws` con el paquete
`g05_prii3_turtlesim`. Se compila con `colcon build --packages-select g05_prii3_turtlesim`.

**PBI 1.3 - Nodo de control de turtlesim.** Un único launch abre turtlesim y el nodo
`dibujar_5`, que dibuja el número del grupo:

```bash
ros2 launch g05_prii3_turtlesim turtlesim_group5.launch.py
```

Servicios para controlar el dibujo (desde otra terminal):

```bash
ros2 service call /pause_resume_drawing std_srvs/srv/SetBool "{data: true}"   # pausar
ros2 service call /pause_resume_drawing std_srvs/srv/SetBool "{data: false}"  # reanudar
ros2 service call /reset_drawing std_srvs/srv/Empty                           # reiniciar
```

El nodo publica `geometry_msgs/Twist` en `/turtle1/cmd_vel` desde un temporizador a 10 Hz que
recorre los tramos del 5 como una máquina de estados. Los servicios cambian su estado interno
sin detener el proceso. El reinicio llama además a `/reset` de turtlesim para borrar el dibujo.

**PBI 1.5 - Cámaras.** Trabajo de laboratorio con las cámaras (ópticas, parámetros, tubo
extensor, filtros). No tiene código en el repositorio.

## Sprint 2: movimiento y evitación de obstáculos

Ambos paquetes tienen los mismos nodos y la misma interfaz:

- `draw_number` dibuja el 5 publicando en `/cmd_vel` y ofrece los servicios
  `pause_resume_drawing` (`std_srvs/SetBool`) y `reset_drawing` (`std_srvs/Empty`), igual que
  en el Sprint 1.
- `collision_avoidance` (PBI 2.2) lee el lidar (`/scan`) y, si hay un obstáculo a menos de
  30 cm en un cono de ±30° al frente, pausa el dibujo con `pause_resume_drawing`. Lo reanuda
  cuando el obstáculo desaparece.
- `obstacle_avoidance` (PBI 2.2) se pone entre el dibujo y los motores: `draw_number` publica
  en `/cmd_vel_dibujo` y este nodo reenvía esas órdenes a `/cmd_vel`. Si hay un obstáculo
  delante (a menos de 0,75 m), sustituye las órdenes por un giro para esquivarlo sin pararse.

### Simulación (`g05_prii3_move_turtlebot`)

Primero se abre Gazebo con el TurtleBot3 y después el launch de la demo, que añade un cubo
como obstáculo:

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo empty_world.launch.py

# En otra terminal, una de las dos demos:
ros2 launch g05_prii3_move_turtlebot collision_drawing.launch.py   # se detiene ante el cubo
ros2 launch g05_prii3_move_turtlebot obstacle_drawing.launch.py    # esquiva el cubo
```

`collision_drawing` pone un cubo delante del robot que desaparece a los 5 s (`spawn_cubo`): el
robot se detiene mientras está y reanuda el dibujo cuando se quita. `obstacle_drawing` pone un
cubo fijo en el camino (`spawn_cubo_fijo`).

### JetBot real (`g05_prii3_move_jetbot`)

Se ejecuta en el JetBot. El launch arranca también el driver `jetbot_pro_ros2`:

```bash
ros2 launch g05_prii3_move_jetbot collision_drawing.launch.py
ros2 launch g05_prii3_move_jetbot obstacle_drawing.launch.py
```

### PBI 2.3 - Calibración de cámara y ArUcos (`Vision_Bueno/`)

Scripts de OpenCV, independientes de ROS:

```bash
cd ~/g05_prii3_ws/Vision_Bueno/calibracion_camara
python3 calibrar_simple.py     # calibra con las fotos del tablero de ajedrez de fotos/
                               # y guarda camera_calibration.yml (comparacion.jpg: antes/después)

cd ../Arucos
python3 Generar_Aruco.py       # genera un marcador para imprimir
python3 Detectar_Aruco.py      # detecta ArUcos con la cámara del portátil
```

## Sprint 3: navegación por el laboratorio F1L3

Cada paquete tiene un único launch con el argumento `demo` para elegir el PBI:

| `demo:=` | PBI | Qué hace |
|---|---|---|
| `guiada` (por defecto) | 3.2 | Nav2 + RViz; los objetivos se dan con "2D Goal Pose" en RViz |
| `predefinida` | 3.3 | Nodo `predefined_navigation`: del pasillo a un punto fijo del laboratorio |
| `autonoma` | 3.4 | Nodo `autonomous_navigation`: pasillo → puerta → lee el ArUco → pose final según el ID |

En la 3.4, cada uno de los tres ArUco de la puerta lleva a una pose distinta dentro del
laboratorio. Si no se detecta ninguno en 20 s, el nodo se detiene.

### Simulación (`g05_prii3_nav_turtlebot`)

Abre Gazebo con el mundo F1L3, Nav2 con el mapa del laboratorio y RViz:

```bash
ros2 launch g05_prii3_nav_turtlebot navigation.launch.py demo:=guiada
ros2 launch g05_prii3_nav_turtlebot navigation.launch.py demo:=predefinida
ros2 launch g05_prii3_nav_turtlebot navigation.launch.py demo:=autonoma
```

En simulación los marcadores de la puerta son los ArUco 5, 6 y 17 del diccionario
`DICT_5X5_100`, el que indicó el profesor para el simulador. El robot los lee con su cámara
(`/camera/image_raw`).

### JetBot real (`g05_prii3_nav_jetbot`)

Driver del JetBot + Nav2 con el mapa real de F1L3 + RViz:

```bash
ros2 launch g05_prii3_nav_jetbot navigation.launch.py demo:=guiada
ros2 launch g05_prii3_nav_jetbot navigation.launch.py demo:=predefinida
ros2 launch g05_prii3_nav_jetbot navigation.launch.py demo:=autonoma
```

Argumentos útiles:

- `use_driver:=false` lanza solo Nav2 y RViz desde el PC, con el driver ya corriendo en el
  JetBot.
- `use_rviz:=false` no abre RViz.
- `image_topic:=...` indica el topic de la cámara (por defecto `/image_raw`).

Los marcadores físicos de la puerta del laboratorio son del diccionario `DICT_4X4_50`. Para
publicar la cámara CSI del JetBot en `/image_raw`:

```bash
python3 src/g05_prii3_nav_jetbot/scripts_csi_camera.py
```

`scripts_diag_aruco.py` sirve para comprobar que llegan imágenes y qué diccionario se detecta.

### PBI 3.2 - Mapa

Los mapas de F1L3 ya están en el repositorio (`maps/f1l3.yaml` de cada paquete). Para volver a
generar el de simulación con SLAM y guardarlo:

```bash
ros2 launch g05_prii3_nav_turtlebot f1l3_world.launch.py
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
ros2 run turtlebot3_teleop teleop_keyboard            # recorrer el laboratorio
ros2 run nav2_map_server map_saver_cli -f ~/f1l3
```

### PBI 3.1 - Cámara cenital

Sustituido por el nodo `overhead_camera` del Sprint 4 (PBI 4.1). El nodo original
(`g05_prii3_vision/Aruco_Cenital.py`, que publicaba todos los ArUcos en el topic
`/g05/arucos`) está en el historial de git, en el commit `6b82252`.

## Sprint 4: navegación en el tablero Eurobot

Coordenadas del reglamento Eurobot: origen en la esquina del lado amarillo y tablero de
3 × 2 m, con el centro en (1,5, 1,0). Los ArUco fijos del tablero son 20 (0,6, 1,4),
21 (2,4, 1,4), 22 (0,6, 0,6) y 23 (2,4, 0,6). Los robots llevan encima un ArUco del 51 al 59.
Diccionario `DICT_4X4_100`. Recorrido: centro → 22 → 20 → 21 → 23 → centro.

Cada demo se ejecuta desde un único launch, con el argumento `demo` para elegir el PBI:

| | `demo:=odometria` (PBI 4.2) | `demo:=vision` (PBI 4.1 + 4.3) | `demo:=vision_nav2` (PBI 4.3 con Nav2) |
|---|---|---|---|
| Simulación | `ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=odometria` | `ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=vision` | `ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=vision_nav2` |
| JetBot real | `ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=odometria` | `ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=vision` | `ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=vision_nav2` |

**Dominio ROS.** En el laboratorio todas las máquinas usan `ROS_DOMAIN_ID=28`.
`jetbot_eurobot.launch.py` y `camara.sh` ya lo fijan solos (en el launch, argumento
`domain_id`). Para ver los topics desde otra terminal hay que exportarlo antes:
`export ROS_DOMAIN_ID=28`.

**Namespace del JetBot.** Todos los robots del laboratorio comparten `ROS_DOMAIN_ID`, así que
`jetbot_eurobot.launch.py` lanza todo lo del robot bajo el namespace `/g05`: driver, mapa, Nav2,
`aruco_tour` y `vision_tour`. Sus topics quedan como `/g05/cmd_vel`, `/g05/odom`, `/g05/scan` y
`/g05/navigate_to_pose`, y la TF va a `/g05/tf` y `/g05/tf_static`, para no mezclarse con la de
los otros robots. La cámara cenital no lleva namespace: publica en `/overhead_camera/aruco_<ID>`.
Para mover el robot a mano, por ejemplo:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/g05/cmd_vel
```

Otros argumentos de los dos launch:

- `tour:=false` no lanza el nodo del recorrido.
- `aruco:=51..59` indica el ArUco que lleva el robot (por defecto, 51).
- `namespace:=...` cambia el namespace del JetBot (por defecto, `g05`; solo en el JetBot).
- `rviz:=false` no abre RViz (solo en `odometria`).
- En simulación, `world:=false` usa un Gazebo ya abierto.

### PBI 4.1 - ArUcos de la cámara cenital (`g05_prii3_vision`)

El nodo `overhead_camera` publica un topic por cada ArUco detectado,
`/overhead_camera/aruco_<ID>` (`std_msgs/String` con JSON):

```
data: '{"id": 51, "x": 1.548, "y": 0.996, "yaw": -0.01, "u": 644.2, "v": 341.0}'
```

- `x`, `y`: posición en metros sobre el tablero.
- `yaw`: orientación del marcador, en radianes.
- `u`, `v`: posición del marcador en la imagen, en píxeles.

El topic de un ArUco aparece cuando se ha visto en 3 imágenes seguidas, para evitar falsos
positivos. Si deja de verse durante 1 s, su topic desaparece de `ros2 topic list`, y vuelve a
aparecer al detectarlo de nuevo.

Para pasar de píxeles a metros, el nodo calcula la pose de la cámara (`solvePnP`) con las
esquinas de los ArUco 20-23, cuyas posiciones son conocidas; basta con ver 2 de los 4.
Después sitúa cada marcador cortando su rayo con el plano de su altura: el suelo para los del
tablero y `robot_marker_height` para los de los robots, porque van encima del robot. Si la
cámara no está calibrada, estima la focal al arrancar con los cuatro ArUco del tablero.

**Tablero fijo, robot rápido.** Los ArUco del tablero no se mueven, así que no hace falta
recalcular la pose de la cámara en cada imagen:

- La pose de la cámara se fija con las esquinas del tablero de las primeras 30 imágenes
  (`fix_camera_pose`, `pose_frames`). Después solo se comprueba; si la reproyección sale mal
  (alguien ha movido la cámara), se vuelve a calcular.
- El robot se busca solo en una ventana alrededor de su última posición (`roi_tracking`), que
  es unas 10 veces más rápido que buscar en la imagen entera (0,5 ms frente a 4,8 ms con
  1280×720).
- La imagen completa se analiza cada 0,25 s (`full_period`) para no perder de vista el
  tablero ni un robot nuevo, y también en cuanto el robot no aparece en su ventana.

Para lanzarlo con la cámara real (busca sola la primera cámara USB o, si no hay, la CSI de la
torre, y abre el visor):

```bash
./camara.sh robot_marker_height:=<altura del ArUco del robot en m>
```

Para la demostración del PBI, desde otra terminal:

```bash
./camara.sh topics      # = ros2 topic list | grep aruco
./camara.sh echo 51     # = ros2 topic echo /overhead_camera/aruco_51
```

Con `demo:=vision`, los dos launch del Sprint 4 arrancan la cámara solos. La documentación
completa del paquete (opciones, visor, calibración, problemas frecuentes) está en
[src/g05_prii3_vision/README.md](src/g05_prii3_vision/README.md).

### PBI 4.2 - Navegación guiada por odometría

El nodo `aruco_tour` envía cada punto del recorrido a Nav2 (`/navigate_to_pose`) en el frame
`map`. La localización es solo por odometría: el lidar pasa por encima de la valla del
tablero, así que no hay AMCL.

En el JetBot hay que colocar el robot en el centro del tablero, mirando hacia x = 0 (hacia los
ArUco 20 y 22), antes de lanzarlo:

```bash
cd ~/G05_Proyectos3 && git pull
colcon build --symlink-install --packages-select g05_prii3_eurobot
source install/setup.bash
ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=odometria rviz:=false
```

`aruco_tour` usa la API de Nav2 para Python (`nav2_simple_commander.BasicNavigator`): envía cada
objetivo con `goToPose` y espera a que termine. Solo odometría: sin AMCL (la TF map -> odom es
fija) ni lidar.

**Nav2 en el JetBot** (`navigation_launch.py` de `nav2_bringup` con
[config/nav2_params_jetbot.yaml](src/g05_prii3_eurobot/config/nav2_params_jetbot.yaml)):

- **Controlador Regulated Pure Pursuit, no DWB.** Los motores del JetBot no se mueven por
  debajo de ~0,08 m/s (zona muerta). DWB frena al acercarse al objetivo, el robot se quedaba
  parado a 10-25 cm y Nav2 entraba en recuperaciones. RPP tiene velocidad mínima de
  aproximación (0,08 m/s) y gira en el sitio a velocidad fija (0,5 rad/s).
- **Árbol de la propia Nav2 `navigate_w_replanning_only_if_path_becomes_invalid`:** planifica
  una vez y sin recuperaciones. En el JetBot, con el árbol por defecto, la Jetson saturada daba
  timeouts y saltaban giros de recuperación a mitad de camino.
- **Llega a 3 cm de cada ArUco**, con la orientación final libre.
- **Costmaps solo con el mapa** y controlador a 10 Hz.

Probado contra Gazebo con el mismo launch del JetBot y una zona muerta de 0,08 m/s y
0,5 rad/s (`eurobot_gazebo jetbot_sim_bridge`): 5/5, error real de 1,9 a 2,4 cm.

```bash
# Prueba en simulación del launch del JetBot (dominio aparte para no mezclarse con el lab)
export ROS_DOMAIN_ID=77
ros2 launch eurobot_gazebo eurobot_world.launch.py
ros2 run eurobot_gazebo jetbot_sim_bridge --ros-args -p use_sim_time:=true
ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=odometria use_driver:=false \
    use_sim_time:=true rviz:=false domain_id:=77
```

Argumentos de esta demo en el JetBot:

- `x`, `y`, `yaw`: pose inicial del robot, si no empieza en el centro.
- `use_driver:=false`: no arranca el driver del JetBot (tiene que estar ya corriendo en `/g05`).
- `params_file:=...`: otro fichero de parámetros de Nav2.

### PBI 4.3 - Navegación guiada por visión

El nodo `vision_tour` usa solo lo que publica la cámara cenital, sin odometría, mapa ni Nav2:

- Obtiene la pose del robot de `/overhead_camera/aruco_<ID del robot>`.
- Obtiene los objetivos de `/overhead_camera/aruco_20..23`. Como son fijos, guarda la media de
  las 10 primeras lecturas de cada uno (`board_samples`) y deja de escuchar esos topics; así
  no importa que el robot los tape al pasar por encima. El centro es el punto medio de los
  cuatro.
- **Corrección de altura del ArUco del robot.** La cámara sitúa el ArUco del robot cortando
  su rayo a la altura `robot_marker_height` con la que se lanzó (0,45 m por defecto en la
  torre). Si el ArUco del JetBot está a otra altura, la posición publicada sale desplazada
  hacia fuera de la vertical de la cámara (unos 20 cm en el centro del tablero). vision_tour lo
  corrige sin tocar la cámara: con los píxeles de los ArUco del tablero calcula dónde cae en
  el suelo el píxel del robot, y corta la recta suelo → punto publicado a la altura real. En
  el JetBot: `robot_marker_height:=<altura medida>` y, si la torre no usa 0,45,
  `altura_camara:=<la de la torre>`. En simulación se prueba con `altura_camara:=0.45`.
- Mueve el robot con `/cmd_vel`: gira hacia el objetivo y avanza corrigiendo el rumbo.
- Si la cámara deja de ver el robot, lo para.
- **Precisión en cada objetivo:** los últimos 10 cm los hace despacio y para al entrar en 2 cm
  o al pasar por el punto más cercano. Con el robot ya quieto, promedia varias lecturas de la
  cámara y, si el error real supera 3 cm, hace una corrección corta (hasta dos). Si se pasa,
  retrocede en vez de dar media vuelta. El log muestra el error real de cada objetivo y el
  error medio y máximo del recorrido. En simulación: 0,4-1,4 cm de media.

Con el JetBot real hay dos máquinas:

1. **Cámara cenital** (torre del laboratorio): se lanza como siempre; no se toca.
2. **JetBot**: arranca el driver y `vision_tour`, los dos en `/g05`. Nuestro JetBot lleva el
   ArUco 52, a **0,19 m** del suelo (medido; es el valor por defecto). Así es como se lanza:

```bash
cd ~/G05_Proyectos3 && git pull
colcon build --symlink-install --packages-select g05_prii3_eurobot
source install/setup.bash
ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=vision camara_cenital:=false robot_marker_height:=0.19
```

Antes de lanzarlo, se pone el robot con su ArUco encima de uno del tablero (por ejemplo, el 22
en (0,60; 0,60)). Al arrancar, la línea `ArUco del robot en (x, y) m (la cámara lo publica en
...)` debe dar casi la posición de ese ArUco; si no, la altura no es la buena. La altura va en
metros (`19` también vale: se entiende como centímetros). Si la torre no se lanzó con su valor
por defecto (0,45), se añade `altura_camara:=<el de la torre>`.

**Autocalibración.** El ArUco puede estar pegado girado o desplazado respecto al centro del
robot. Antes del recorrido, `vision_tour` mide esa relación solo, con dos maniobras:

1. **Avance:** avanza unos 15 cm y vuelve. La dirección en la que se mueve el ArUco es el frente
   del robot, y su diferencia con el `yaw` del marcador da el giro.
2. **Vuelta:** gira una vuelta sobre sí mismo. El ArUco describe un círculo alrededor del centro
   de giro del robot; ajustándolo por mínimos cuadrados sale su desplazamiento.

Al terminar, el log muestra los valores medidos y cómo pasarlos para no repetir la
calibración. Hace falta unos 40 cm libres alrededor del centro del tablero. En simulación,
partiendo de valores falsos, encuentra los reales: 180° y −5 cm.

Argumentos propios de esta demo en el JetBot:

- `camara_cenital:=false`: no arranca la cámara cenital, porque ya está publicando en otro
  ordenador (por ejemplo, con `camara.sh` en la torre).
- `camara`: `auto` (por defecto), `usb` o `torre`.
- `camera_index`: cámara USB (`/dev/videoN`; por defecto, la primera que haya).
- `visor:=false`: sin la ventana del visor.
- `aruco`: ArUco del JetBot (por defecto, 52).
- `robot_marker_height`: altura del ArUco del JetBot sobre el suelo, en metros. Es lo único que
  hay que medir a mano.
- `calibrar:=false`: no hace la autocalibración y usa `robot_yaw_offset` (giro del ArUco
  respecto al frente del robot, en radianes), `marker_offset` (hacia delante, en metros) y
  `marker_offset_y` (hacia la izquierda, en metros).
- `min_linear`, `max_linear`: velocidades mínima y máxima de avance (por defecto, 0,08 y
  0,18 m/s). Por debajo de la mínima, las ruedas del JetBot no giran.
- `min_angular`: velocidad mínima de giro sobre sí mismo (por defecto, 0). Subirla si el robot
  se queda atascado intentando girar.
- `tolerancia`: distancia a la que para en cada objetivo (por defecto, 0,02 m).

### PBI 4.3 con Nav2 (`demo:=vision_nav2`)

Una segunda versión del PBI 4.3: el mismo recorrido que el PBI 4.2 con Nav2 y `aruco_tour`, pero
la cámara cenital hace de localización, como haría AMCL. La demo `vision` sigue igual.

El nodo `camera_localizer` sustituye a la TF fija `map -> odom` del PBI 4.2:

- Lee la pose del robot de `/overhead_camera/aruco_<ID del robot>`, con la misma corrección de
  altura que `vision_tour`.
- Con la odometría (TF `odom -> base_link`) calcula `map -> odom` = (robot en `map` según la
  cámara) · (robot en `odom`)⁻¹ y la publica a 20 Hz, filtrada. Así se corrige la deriva de la
  odometría mientras el robot se mueve.
- Mientras no ve el robot, usa la pose inicial (`x`, `y`, `yaw`), como el PBI 4.2.
- Al arrancar, con el robot parado en la pose inicial, mide el giro del ArUco respecto al frente
  del robot. El desplazamiento del ArUco respecto al centro del robot se pasa con
  `marker_offset` y `marker_offset_y`; los da la autocalibración de `demo:=vision`.

```bash
# Simulación
ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=vision_nav2

# JetBot: en el centro del tablero mirando hacia x = 0, con la torre ya publicando
ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=vision_nav2 camara_cenital:=false \
    robot_marker_height:=0.19 rviz:=false
```

Si `demo:=vision` ya dio los valores de la autocalibración, se añaden
`marker_offset:=<valor> marker_offset_y:=<valor>`.
