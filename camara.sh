#!/bin/bash
# Lanza la cámara cenital (PBI 4.1) y el visor, sin tener que hacer source a mano. Al cerrar el visor (q) se para todo.
#   ~/g05_prii3_ws/camara.sh                         # detecta la cámara (USB o la de la torre) y abre el visor
#   ~/g05_prii3_ws/camara.sh robot_marker_height:=0.20 visor:=false
# En otra terminal:  ~/g05_prii3_ws/camara.sh topics   ·   ~/g05_prii3_ws/camara.sh echo 53   ·   ~/g05_prii3_ws/camara.sh visor
WS="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
# Dominio ROS del laboratorio (el mismo que el JetBot y el resto de máquinas)
export ROS_DOMAIN_ID=28
source "$WS/install/setup.bash"
# Pantalla: la de la sesión gráfica abierta, también si se lanza por SSH
if [ -z "$DISPLAY" ]; then
    X=$(ls /tmp/.X11-unix/ 2>/dev/null | head -1)
    export DISPLAY=":${X#X}"
    [ "$DISPLAY" = ":" ] && export DISPLAY=:0
fi
[ -z "$XAUTHORITY" ] && [ -f "/run/user/$(id -u)/gdm/Xauthority" ] && export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
case "$1" in
  topics) ros2 topic list | grep aruco ;;
  echo)   exec ros2 topic echo "/overhead_camera/aruco_${2:?falta el ID: camara.sh echo 53}" ;;
  visor)  exec ros2 run g05_prii3_vision ver_camara ;;
  *)      exec ros2 launch g05_prii3_vision overhead_camera.launch.py "$@" ;;
esac
