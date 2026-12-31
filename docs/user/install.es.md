---
english: d0dbbaf6bc8f
---

# Instalar y compilar

Ubuntu 24.04 con ROS 2 Jazzy, o Ubuntu 26.04 con ROS 2 Lyrical; C++17, CMake >= 3.22. ROS 2 hace falta para el nodo, los
mensajes y la línea de comandos; la biblioteca principal y el simulador también se compilan sin ROS (Ubuntu 24.04).

Las listas de paquetes están en un solo sitio, [scripts/install_deps.sh](../../scripts/install_deps.sh); la comprobación
automática ejecuta las dos recetas de abajo en sistemas limpios (`scripts/check_install.sh` hace lo mismo en tu
ordenador con Docker).

## Sistema completo (ROS 2 Jazzy o Lyrical)

Primero [instala ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) (su repositorio apt
trae `ros-jazzy-gtsam`); con
[Lyrical](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html), lee `lyrical` donde abajo
pone `jazzy` (`install_deps.sh ros` toma la distribución del ROS 2 que tengas cargado; en Lyrical, con GTSAM 4.3).
Después clona el repositorio **dentro** de la carpeta `src/` de un espacio de trabajo y compílalo con colcon:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/strataslam_ws/src && cd ~/strataslam_ws/src
git clone https://github.com/EasyNavigation/StrataSLAM.git
StrataSLAM/scripts/install_deps.sh ros
cd ~/strataslam_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
strataslam --help            # la línea de comandos ya está en el PATH
```

`source install/setup.bash` vale para la terminal en la que se ejecuta. En **cada terminal nueva**, antes de `strataslam`,
`ros2 launch strataslam_ros ...` o `ros2 run strataslam_ros ...`, vuelve a cargar el espacio de trabajo (carga también
ROS 2), o añádelo una vez a `~/.bashrc`:

```bash
source ~/strataslam_ws/install/setup.bash
# opcional: que lo haga cada terminal nueva
echo "source ~/strataslam_ws/install/setup.bash" >> ~/.bashrc
```

Sin eso, la terminal responde `strataslam: command not found` y `ros2` no conoce `strataslam_ros`. No basta con cargar
`/opt/ros/jazzy/setup.bash`: la línea de comandos está en el espacio de trabajo.

La vista en vivo (`viewer:=true`) necesita Rerun, que no se instala con los pasos anteriores
([por qué esta versión](viewers.md#the-live-view-rerun)):

```bash
pip install --user --break-system-packages "rerun-sdk[numpy1]==0.45.0"
```

colcon compila cinco paquetes: `strataslam_core`, `strataslam_sim`, `strataslam_msgs`, `strataslam_ros` y
`strataslam_tools` (cuatro sin el simulador, mira más abajo). Si dice que son menos, comprueba que has clonado en `src/`
(la carpeta `superbuild/` lleva un `COLCON_IGNORE` a propósito).

El simulador (`strataslam_sim`) solo hace falta para [el tutorial en simulación](../tutorials/simulation.md), las pruebas
de ROS 2 y los escenarios sintéticos. Para mapear con tu propio robot puedes dejarlo fuera:
`colcon build --symlink-install --packages-ignore strataslam_sim --cmake-args -DCMAKE_BUILD_TYPE=Release` compila los
otros cuatro paquetes, sin `strataslam_sim_export_bag`.

La primera compilación descarga small_gicp en un commit fijo (FetchContent): necesita red una vez. Compilar lleva unos
minutos (unos 2 minutos con 20 hilos, 10 o más en un portátil).

Ejecuta las pruebas con `colcon test && colcon test-result --verbose` (las de ROS 2 generan rosbags con el simulador, así
que tardan varios minutos; `colcon test` devuelve 0 aunque fallen pruebas, `colcon test-result` no). Cuatro pruebas de
Python comprueban que Open3D lee las nubes que escribe StrataSLAM; se saltan si Open3D no está instalado
(el entorno de [Las herramientas de Python sin colcon](#python-tools-without-colcon) lo trae).

## Solo la biblioteca principal y el simulador (sin ROS)

```bash
git clone https://github.com/EasyNavigation/StrataSLAM.git && cd StrataSLAM
scripts/install_deps.sh core
cmake -S superbuild -B build -DCMAKE_BUILD_TYPE=Release
# 4 tareas de más de 1 GB de memoria cada una: menos en un ordenador pequeño
cmake --build build -j4
ctest --test-dir build --output-on-failure      # pruebas unitarias y los escenarios S01-S17
```

`install_deps.sh core` instala el `libgtsam-dev` de Ubuntu y las bibliotecas que necesita su exportación de CMake (Boost,
METIS, SuiteSparse), y crea un `libCppUnitLite.a` vacío: el paquete de Ubuntu hace referencia a ese fichero sin traerlo, y
CMake solo comprueba que existe (ADR-0007). Si tienes instalado ROS 2 Jazzy, puedes usar su GTSAM en vez de ese:
`source scripts/dev_env.sh` antes de `cmake`.

## Las herramientas de Python sin colcon

La línea de comandos `strataslam` es un paquete normal de Python. Fuera de un espacio de trabajo de colcon:

```bash
# en un entorno propio: Ubuntu no deja que pip instale en el Python del sistema
python3 -m venv --system-site-packages ~/strataslam_venv
source ~/strataslam_venv/bin/activate
# dev añade pytest, ruff, mypy y Open3D; viewer, Rerun
pip install -e "strataslam_tools[dev,viewer]" "numpy==1.26.4"
```

`export`, `traversability` y `eval` son solo Python. `fuse` ejecuta el programa `strataslam_fuse` de la biblioteca principal: la línea de
comandos lo encuentra en un espacio de trabajo de colcon cargado, en `build/strataslam_core/` de este repositorio (la
compilación con CMake de arriba) o en el `PATH`.
`strataslam profile`, `strataslam doctor`, `strataslam map` y `strataslam imu-noise` necesitan un entorno de ROS 2 cargado
(rclpy, rosbag2_py). `strataslam vocab train` necesita el espacio de trabajo de colcon
(`strataslam_ros`).

## Notas

- small_gicp (MIT) lo descarga y compila CMake en un commit fijo (necesita red la primera vez).
- XFeat (puntos aprendidos, con ONNX Runtime) no se compila; se usa ORB.
- Sanitizers: `-DSTRATASLAM_ENABLE_SANITIZERS=ON`. Cobertura: `-DSTRATASLAM_ENABLE_COVERAGE=ON` y después
  `scripts/check_coverage.py`.
- Las pruebas de `strataslam_tools` se saltan lo que necesita una dependencia opcional que falta (Open3D en las cuatro
  pruebas de compatibilidad de las nubes, Rerun en la de la vista en vivo, los programas de la biblioteca principal
  `strataslam_write_sample_clouds` y `strataslam_eval_tool`). Con `STRATASLAM_TEST_STRICT=1`, como en la comprobación
  automática, cada una de ellas es un fallo.
- La comprobación automática son cinco workflows en cada pull request y uno más cada noche, cada uno con su distintivo en
  el README: `core.yml` (biblioteca
  principal, simulador y herramientas sin ROS, cobertura, sanitizers), `ros-jazzy.yml` y `ros-lyrical.yml` (esta guía en
  un contenedor de ROS 2, mediante `ros.yml`), `lint.yml` (formato, clang-tidy, ruff, mypy, licencias, enlaces), `docs.yml`
  (esta web) y, por la noche, `nightly.yml` (los resultados publicados). Lo que
  necesitan sus tareas además de `install_deps.sh`: `gcovr` para la cobertura, `clang-tidy` y `libomp-dev` para el
  análisis de C++, y Python 3.12 con `pip install -e "strataslam_tools[dev,viewer]" "numpy==1.26.4"` para ruff, mypy y pytest. `ctest` tarda unos
  20 minutos en serie (por los escenarios); `-j` con tantas tareas como núcleos lo acorta. `colcon test` no devuelve error
  en la terminal si fallan pruebas: `colcon test-result --verbose`, sí.
- `scripts/check_before_push.sh` hace en tu ordenador las comprobaciones rápidas de la automática: clang-format,
  clang-tidy en los ficheros de la biblioteca principal que cambian los commits sin subir (en todos si ha cambiado una
  cabecera, o con `--all`), ruff, mypy, los enlaces de la documentación y la auditoría de licencias. `--install-hook` lo
  convierte en un hook `pre-push` de git (`git push --no-verify` se lo salta); al subir desde otro worktree del
  repositorio se comprueba ese worktree, con una base de datos de compilación propia (`--where` dice cuál).
  Necesita `clang-format-18`, `clang-tidy`, ruff 0.17.3 y mypy 1.9.0, y dice cuál falta.

Siguiente: [escribir un perfil](profiles.md).
