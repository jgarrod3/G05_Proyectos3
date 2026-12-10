# g05_prii3_vision · PBI 4.1 · ArUcos de la cámara cenital

El nodo `overhead_camera` publica un topic por cada ArUco detectado, `/overhead_camera/aruco_<ID>`
(`std_msgs/String` con JSON):

```
data: '{"id": 51, "x": 1.548, "y": 0.996, "yaw": -0.01, "u": 644.2, "v": 341.0}'
```
- `x`, `y`: posición en metros sobre el tablero (marco del reglamento de Eurobot).
- `yaw`: orientación del marcador, en radianes.
- `u`, `v`: posición del marcador en la imagen, en píxeles.

Si un ArUco deja de verse durante 1 s (`marker_timeout`), su topic desaparece de `ros2 topic list` y vuelve a
aparecer al detectarlo de nuevo. Diccionario `DICT_4X4_100`: ArUco 20–23 en el tablero y 51–59 en los robots.

## Píxeles → metros
1. **Pose de la cámara** con `solvePnP` (IPPE y luego iterativo) a partir de las esquinas de los ArUco 20–23, cuyas
   posiciones son conocidas: (0,6, 1,4), (2,4, 1,4), (0,6, 0,6), (2,4, 0,6), lado 0,10 m. Basta con ver
   `min_board_markers` (2); si se tapan, se usa la última pose buena (la cámara está quieta).
2. **Cada marcador**: el rayo de su píxel (sin distorsión) se corta con el plano de su altura: el suelo (z = 0) para
   los del tablero y `robot_marker_height` para los de los robots (51–59), porque van encima del robot.

**Intrínseca:** con `calibration_file` (YAML de `camera_calibration`; si es de otra resolución, se escala). Sin ella,
la focal se estima con los 4 ArUco del tablero (centro óptico en el centro de la imagen, sin distorsión) y, si no
sale, con `hfov_deg`. Sirve para la demo; para precisión con los robots, calibrar.

## Compilar
```bash
cd ~/g05_prii3_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select g05_prii3_vision
source install/setup.bash
```

## Lanzar
Una sola orden, sin hacer `source` (detecta la cámara: la primera USB y, si no hay, la IMX477 de la torre por CSI):
```bash
~/g05_prii3_ws/camara.sh
~/g05_prii3_ws/camara.sh robot_marker_height:=0.20               # altura medida del marcador
~/g05_prii3_ws/camara.sh camara:=usb camera_index:=4              # forzar una cámara
```
En otra terminal: `~/g05_prii3_ws/camara.sh topics` y `~/g05_prii3_ws/camara.sh echo 53`.

Es lo mismo que `ros2 launch g05_prii3_vision overhead_camera.launch.py …`. Cada cámara tiene su configuración:
`config/usb.yaml` (1280×720, focal estimada con el tablero) y `config/torre.yaml` (1920×1080, girada 180°, con
`~/.ros/torre/imx477_1920x1080.yaml`). A mano, sin launch:
```bash
ros2 run g05_prii3_vision overhead_camera --ros-args -p source:=usb -p camera_index:=4
```
Otras fuentes: `source:=topic -p image_topic:=/camera/image_raw`, `source:=video -p video_path:=prueba.mp4`.

Imagen con las detecciones: `ros2 run rqt_image_view rqt_image_view /overhead_camera/image_debug`.

## Visor (lo que ve la cámara)
`camara.sh` abre también `ver_camara`, como el visor de la torre (ventana de 1280×720):
- **Imagen**: corregida (sin la distorsión de la lente) y con el zoom justo para el tablero. Encima van el tablero
  (bordes, rejilla de 0,5 m, ejes x/y en el origen, los ArUco 20–23 donde deberían estar) y cada ArUco detectado:
  contorno, flecha de su yaw y (x, y). Verde = tablero, naranja = robots (51–59), cian = otros, gris = aún sin topic.
- **Derecha**: los ArUco con topic y lo que se publica (x, y, yaw, u, v).
- **Abajo**: pose de la cámara, error de reproyección, calibración, fps.
- **Teclas**: `r` corregida / en bruto, `m` tablero sí/no, `c` solo la cámara, `f` foto (`~/.ros/g05_prii3/`),
  `q` / Esc salir. **Al cerrar el visor se para todo.**

Sin visor: `camara.sh visor:=false`. Solo el visor, con la cámara ya lanzada: `camara.sh visor`.
Lee `/overhead_camera/image` (a `view_width`, 960 px) y `/overhead_camera/estado` (JSON: calibración, pose de la
cámara y detecciones de cada imagen), que `overhead_camera` solo publica si alguien los escucha.

## Demostración
```bash
ros2 topic list | grep aruco
ros2 topic echo /overhead_camera/aruco_51
```
- Mover el ArUco 51: `x`, `y`, `yaw`, `u`, `v` cambian en el `echo`.
- Taparlo: a 1 s su topic desaparece de `ros2 topic list` (el `echo` se queda esperando); al destaparlo, vuelve.

## Parámetros principales
| Parámetro | Por defecto | |
|---|---|---|
| `source` | `usb` | `usb`, `csi`, `topic`, `video` |
| `camera_index` | 0 | `/dev/videoN` |
| `width`, `height`, `fps` | 1280, 720, 30 | |
| `calibration_file` | `''` | intrínseca |
| `robot_marker_height` | 0,45 | m. **Medirlo** en nuestros robots |
| `marker_timeout` | 1,0 | s |
| `min_detections` | 3 | imágenes seguidas antes de crear el topic (quita falsos positivos de una imagen) |
| `show` | false | ventana de OpenCV |
| `fix_camera_pose` | true | fija la pose de la cámara tras `pose_frames` (30) imágenes; solo se recalcula si la reproyección falla |
| `roi_tracking` | true | busca cada robot solo en una ventana alrededor de su última posición (~10× más rápido) |
| `full_period` | 0,25 | s entre análisis de la imagen completa (tablero y robots nuevos) |
| `roi_margin` | 2,5 | semilado de la ventana, en lados del marcador |
