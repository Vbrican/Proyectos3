# PRII3-G14 · Sprint 4

Workspace ROS 2 Humble para el tablero Eurobot de 3 × 2 m. El **grupo es el 14** y el **ArUco del JetBot es el 56**. Las cinco demostraciones se seleccionan desde `sprint4.launch.py`.

| Demostración | Dónde se ejecuta | Qué necesita |
|---|---|---|
| PBI 4.1 · Detección cenital USB | Portátil | Cámara cenital conectada por USB |
| PBI 4.2 · Odometría simulada | Portátil | Gazebo Classic y Nav2 |
| PBI 4.3 · Visión simulada | Portátil | Gazebo Classic |
| PBI 4.2 · Odometría real | JetBot por SSH | Driver G14 de 300 ms, odometría, TF y LiDAR |
| PBI 4.3 · Visión real | JetBot por SSH | Driver G14 de 300 ms y cámara oficial de la red del laboratorio |

## 1. Portátil · Descargar y compilar

Usa Ubuntu 22.04 y ROS 2 Humble. Si todavía falta instalar ROS, sigue la guía de paquetes de Ubuntu antes de continuar. [Instalación oficial de ROS 2 Humble](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst)

Instala las herramientas y resuelve las dependencias del workspace. `rosdep init` solo hace falta la primera vez en cada equipo. [Guía oficial de rosdep](https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Intermediate/Rosdep.rst)

```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-rosdep

cd "$HOME"
git clone --branch main --single-branch https://github.com/Vbrican/Proyectos3.git Proyectos3_G14
cd "$HOME/Proyectos3_G14/Sprint_4"

source /opt/ros/humble/setup.bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --base-paths src --packages-up-to g14_sprint4
source install/setup.bash
ros2 pkg prefix g14_sprint4
```

Los bloques asumen que has clonado el repositorio en `~/Proyectos3_G14`. La primera compilación crea `install/setup.bash`. Si ya tienes una copia en otra carpeta, sustituye la ruta en los bloques. Desde GitHub, los archivos del sprint están juntos en `Sprint_4/`.

### Archivos principales

```text
Sprint_4/
├── README.md
├── src/
│   ├── g14_sprint4/             # Cámara USB y launch principal
│   ├── eurobot_gazebo/          # Mundo, mapa, modelos, Nav2 y odometría
│   ├── navegacion_vision/       # Detector y controlador de Gazebo
│   └── navegacion_vision_real/  # Controlador de visión del JetBot
├── jetbot/                     # Preparación del driver de 300 ms
└── validacion/                 # Resultados y procedencia
```

| Archivo | Función |
|---|---|
| `sprint4.launch.py` | Selecciona una demostración y abre los componentes correspondientes. |
| `eurobot_world.launch.py` | Abre Gazebo y coloca el TurtleBot3 Waffle con el ArUco 56. |
| `navigation.launch.py` | Carga el mapa de Eurobot y abre Nav2 y RViz. |
| `camara_cenital.py` | Publica el ID y las coordenadas de los marcadores de la cámara USB. |
| `navegacion_eurobot.py` y `navegacion_real.py` | Envían a Nav2 los objetivos en simulación y en el JetBot, respectivamente. |
| `overhead_aruco_detector.py` y `vision_navigation.py` | Detectan marcadores y guían el robot en Gazebo. El paquete `navegacion_vision_real` contiene su propio `vision_navigation.py` para el JetBot. |

Comprueba las opciones del launch con `ros2 launch g14_sprint4 sprint4.launch.py --show-args`. El mapa, las texturas y los modelos de Gazebo ya vienen en `src/eurobot_gazebo`.

## 2. Portátil · Probar la cámara USB y las simulaciones

Abre una terminal local y carga este entorno. Repite el bloque en cada terminal de estas pruebas.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle
```

Ejecuta un modo cada vez. Termina con `Ctrl+C` antes de abrir el siguiente.

### 2.1. PBI 4.1 · Detección con la cámara cenital USB

**Portátil, terminal 1.** Conecta la cámara USB, comprueba los dispositivos y selecciona su índice. Para `/dev/video0` usa `camera_index:=0`.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle

ls /dev/video*
ros2 launch g14_sprint4 sprint4.launch.py modo:=camara_usb camera_index:=0
```

**Portátil, terminal 2.** Carga el entorno de la sección 2 y coloca el ArUco 56 a la vista. Comprueba que salen su ID y coordenadas, que las coordenadas cambian al moverlo y que la publicación desaparece al taparlo.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle

ros2 topic list | grep '^/overhead_camera/aruco_'
ros2 topic echo /overhead_camera/aruco_56
```

Puedes repetir el `echo` con los IDs del tablero, del 20 al 23. `gui:=false` mantiene los topics y cierra la opción de mostrar la ventana de cámara.

### 2.2. PBI 4.2 · Odometría simulada

**Portátil.** Con el entorno de la sección 2, arranca el mundo, el mapa y Nav2. El robot simulado parte del centro y empieza cuando la navegación está disponible.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle

ros2 launch g14_sprint4 sprint4.launch.py modo:=odometria_sim
```

La ruta esperada es **20 → 21 → 23 → 22 → centro**. El launch abre **Gazebo y RViz**. Salen cinco mensajes `Destino alcanzado`, incluido el regreso al centro. En este modo los objetivos se envían automáticamente desde el nodo de odometría. Añade `gui:=false` para ejecutar sin Gazebo gráfico ni RViz.

### 2.3. PBI 4.3 · Visión simulada

**Portátil.** Cierra la odometría simulada y usa el mismo entorno local.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle

ros2 launch g14_sprint4 sprint4.launch.py modo:=vision_sim
```

El launch abre **Gazebo y la ventana del detector OpenCV**. Gazebo coloca el ArUco 56 en el robot. El detector cenital pasa sus poses al controlador. Comprueba las llegadas **20 → 21 → 23 → 22 → centro** en la terminal. Añade `gui:=false` si quieres ejecutar sin ventanas.

### 2.4. Abrir Gazebo y RViz por separado para inspeccionar la simulación

Para evaluar el Sprint 4, usa los modos automáticos de las secciones 2.2 y 2.3. Este procedimiento es para comprobar las ventanas y el mapa por separado. Cierra los launches anteriores antes de empezar.

**Portátil, terminal 1.** Abre Gazebo y deja la terminal abierta. Deberías ver el tablero Eurobot y el TurtleBot3 en el centro.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle

ros2 launch eurobot_gazebo eurobot_world.launch.py aruco:=56 gui:=true
```

**Portátil, terminal 2.** Con Gazebo abierto, inicia Nav2 con el mapa incluido. El launch publica la transformación fija `map → odom` que requiere este tablero.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle

ros2 launch eurobot_gazebo navigation.launch.py use_sim_time:=true rviz:=true
```

En RViz, comprueba que el **Fixed Frame** sea `map` y que aparezcan el mapa y el robot. Para hacer una prueba manual, usa **Nav2 Goal**, haz clic dentro del tablero y arrastra para indicar la orientación. Para volver a la secuencia automática, cierra las dos terminales con **Ctrl+C** y ejecuta el modo `odometria_sim` de la sección 2.2.

## 3. Portátil → JetBot · Conexión y preparación

### 3.1. Conectarse por SSH

Conecta ambos equipos a la red del laboratorio. La última IP usada para el JetBot fue `192.168.111.11`. Si cambió o no responde, ejecuta `hostname -I` desde la **consola local del JetBot** y usa la IP de su interfaz conectada al laboratorio.

**Portátil.** Abre una terminal y conéctate. Usa las credenciales del equipo.

```bash
JETBOT_IP=192.168.111.11
ssh -t "jetbot@$JETBOT_IP"
```

A partir del inicio de sesión, esa terminal ejecuta comandos en el **JetBot**. Abre otra terminal local en el portátil cuando necesites consultar ROS 2 desde allí. Si SSH advierte que la identidad del host cambió, confirma primero que la IP corresponde al JetBot.

### 3.2. Descargar y preparar el driver corregido

**JetBot por SSH.** Necesitas Ubuntu 22.04, ROS 2 Humble y el workspace del fabricante con `jetbot_pro_ros2`. El repositorio incluye el parche G14 y el script para compilarlo por separado. El código base y el hardware del fabricante vienen del JetBot. El parche se preparó contra la versión de `jetbot_pro_ros2` que tenía el G14.

```bash
cd "$HOME"
git clone --branch main --single-branch https://github.com/Vbrican/Proyectos3.git Proyectos3_G14
cd "$HOME/Proyectos3_G14/Sprint_4"

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
```

Si el repositorio es privado y el JetBot no tiene acceso a GitHub, clónalo en el portátil y copia la carpeta fuente antes de compilar en el JetBot. Por ejemplo, **desde el portátil**:

```bash
JETBOT_IP=192.168.111.11
ssh "jetbot@$JETBOT_IP" 'mkdir -p "$HOME/Proyectos3_G14/Sprint_4"'
rsync -a --exclude=.git --exclude=build --exclude=install --exclude=log \
  "$HOME/Proyectos3_G14/Sprint_4/" "jetbot@$JETBOT_IP:Proyectos3_G14/Sprint_4/"
```

**JetBot por SSH.** Si ya tienes el overlay corregido en la ruta siguiente, pasa a la compilación del Sprint 4. Si necesitas prepararlo, usa el script incluido. Si el directorio de instalación ya existe y necesitas recompilar, elige otro directorio vacío y usa su `install/local_setup.bash` en los pasos posteriores.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
bash jetbot/preparar_watchdog_jetbot.sh \
  "$HOME/ros2_ws/jetbot_pro_ros2" \
  "$HOME/ros2_ws/g14_ibvs_watchdog_300ms"
```

El script copia el código del fabricante, aplica el parche, compila el driver y comprueba el launch con `--show-args`. Si el parche falla, revisa la versión del código base antes de continuar. El parámetro esperado del driver activo es `g14_cmd_watchdog_ms = 300`.

### 3.3. Compilar el Sprint 4 en el JetBot

**JetBot por SSH.** Instala Git, colcon y rosdep si faltan, igual que en el portátil. Para los modos reales puedes omitir las dependencias gráficas y de Gazebo.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/ros2_ws/g14_ibvs_watchdog_300ms/install/local_setup.bash"

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble \
  --skip-keys "gazebo_ros turtlebot3_gazebo rviz2" -y
colcon build --base-paths src --packages-up-to g14_sprint4
```

### 3.4. Cargar el entorno real en cada SSH

**JetBot por SSH.** Repite este bloque al abrir cada terminal para el robot real.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/ros2_ws/g14_ibvs_watchdog_300ms/install/local_setup.bash"
source install/local_setup.bash
export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0
```

**Portátil, si quieres observar el grafo real.** Abre una terminal nueva. La cámara oficial publica por la red del laboratorio. El modo USB de la sección 2 debe quedar en su dominio local.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0
ros2 topic list | grep -E '^/robot14/|^/overhead_camera/'
```

## 4. JetBot · Probar las dos demostraciones reales

Antes de usar `mover:=true`, verifica con las ruedas levantadas el sentido de giro, la parada y el watchdog. En el tablero, mantén despejada la trayectoria y la parada física accesible. Usa un modo real a la vez. El único topic de mando del JetBot G14 es `/robot14/cmd_vel`.

### 4.1. PBI 4.2 · Odometría real

**JetBot por SSH.** Carga la sección 3.4. Cierra cualquier launch anterior que haya abierto el driver. Coloca el JetBot en el centro del tablero **(1,5 m, 1,0 m)**, alineado con **+X**, antes de inicializar la odometría. El launch arranca el hardware corregido y comprueba el watchdog, el driver exclusivo y las señales privadas de navegación.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/ros2_ws/g14_ibvs_watchdog_300ms/install/local_setup.bash"
source install/local_setup.bash
export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0

ros2 launch g14_sprint4 sprint4.launch.py modo:=odometria_real hardware:=true mover:=true
```

Cuando la terminal pida una tecla, pulsa **`j`** para iniciar o **`q`** para cancelar. La ruta es **22 → 20 → 23 → 21 → centro**. Termina el launch con `Ctrl+C`.

Si ya tienes iniciado el hardware corregido y publica `/robot14/tf`, `/robot14/tf_static`, `/robot14/odometry/filtered` y `/robot14/scan`, puedes sustituir `hardware:=true` por `hardware:=false`. Si el prearranque señala que falta `/robot14/scan`, comprueba el LiDAR y arranca el driver del LiDAR del G14 bajo ese namespace. Si la odometría filtrada está ausente o contiene valores inválidos, revisa el bringup antes de continuar.

### 4.2. PBI 4.3 · Visión real

**JetBot por SSH, terminal 1.** Cierra la demostración real anterior. Carga la sección 3.4 y arranca solo el bringup del JetBot corregido para este modo.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/ros2_ws/g14_ibvs_watchdog_300ms/install/local_setup.bash"
source install/local_setup.bash
export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0

ros2 launch "$PWD/jetbot/jetbot_g14.launch.py"
```

**JetBot por SSH, terminal 2.** Carga la sección 3.4. Comprueba el watchdog y que el único suscriptor de `/robot14/cmd_vel` sea `/robot14/jetbot`, con cero publicadores antes de iniciar. Con el ArUco 56 visible, comprueba que la cámara oficial envía datos.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/ros2_ws/g14_ibvs_watchdog_300ms/install/local_setup.bash"
source install/local_setup.bash
export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0

ros2 param get /robot14/jetbot g14_cmd_watchdog_ms
ros2 topic info /robot14/cmd_vel -v
ros2 topic echo /overhead_camera/aruco_56 --once
ros2 launch g14_sprint4 sprint4.launch.py modo:=vision_real
```

El último comando es **en seco**. Usa la cámara real y calcula el estado de navegación sin crear un publicador de velocidades. Ciérralo con `Ctrl+C` antes de habilitar los motores.

**JetBot por SSH, terminal 2.** Coloca el JetBot en el centro. Con el tablero despejado y después de las comprobaciones, habilita la demostración.

```bash
cd "$HOME/Proyectos3_G14/Sprint_4"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/ros2_ws/g14_ibvs_watchdog_300ms/install/local_setup.bash"
source install/local_setup.bash
export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=0

ros2 launch g14_sprint4 sprint4.launch.py modo:=vision_real mover:=true
```

Este modo **arranca automáticamente cuando dispone de la pose del robot y de los objetivos**. La ruta esperada es **20 → 21 → 23 → 22 → centro**. Detén el controlador con `Ctrl+C` en la terminal 2 y después el bringup en la terminal 1. Si la detección del robot desaparece o caduca, el controlador ordena velocidad cero.

## 5. Estado de las pruebas

El código adaptado del G09 conserva su atribución y sus condiciones de reutilización. [Procedencia y comparación de código](validacion/procedencia.md)

Se compilaron los cuatro paquetes y se completaron ambos recorridos en Gazebo. La navegación real se comprobó en seco. Quedan la prueba física en el laboratorio y la demostración con la cenital USB. Las dos variantes de visión G09 controlan en coordenadas métricas. Si se exige IBVS puro en píxeles, esa variante sigue pendiente en este workspace. [Registros y resultados](validacion/resultados.md)
