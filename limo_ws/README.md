# Workspace ROS 2 per LIMO

Il workspace contiene un clone locale dei driver AgileX. Per ricreare il clone su un altro computer, dalla
directory `limo_ws` eseguire:

```bash
git clone --branch foxy --single-branch https://github.com/agilexrobotics/limo_ros2.git src/limo_ros2
git -C src/limo_ros2 checkout 2faf97f82993dbf3422a435eeccc7949a1ff2958
git -C src/limo_ros2 apply ../../limo_ros2-compat.patch
```

Il nodo che corregge l'odometria con il LiDAR è in
[`limo_estimation`](../ros2_ws/src/limo_estimation/README.md).

## Driver AgileX

Per compilare i driver, eseguire questi comandi da `limo_ws` con la distribuzione ROS 2 installata:

```bash
distro=humble
source "/opt/ros/$distro/setup.bash"
rosdep install --from-paths src --ignore-src -r -y
colcon --log-base "log-$distro" build --build-base "build-$distro" \
  --install-base "install-$distro"
```

La patch dichiara la dipendenza di `limo_base` da `tf2_geometry_msgs` e seleziona
l’header disponibile nella distribuzione ROS 2. Aggiorna anche la
dichiarazione dei parametri C++ e gli argomenti del launch del LiDAR.
Il parametro booleano `use_mcnamu` parte da `false`.

Per ottenere `/scan` sulla LIMO,
il launch del LiDAR richiama anche il pacchetto esterno
`ydlidar_ros2_driver`, che deve essere disponibile nell'ambiente del
bringup.
