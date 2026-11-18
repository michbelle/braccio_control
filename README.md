# Costruzione del modello di un braccio 6DOF

## install deps

```bash
rosdep install --from-paths src -y --ignore-src
```

## install rust

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
```


## pixi autocomplete
```bash
eval "$(register-python-argcomplete ros2)"
```

### pixi build zenoh-c
```bash
cmake .. -DCMAKE_INSTALL_PREFIX=../../../.pixi/envs/default/
cmake --build . --target install
```

### moveit debug
se fallisce l'import di qualche componente necessita di questo davanti al comando
```bash
LC_ALL=C 
```



## install zenoh
curl -L https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key | sudo gpg --dearmor --yes --output /etc/apt/keyrings/zenoh-public-key.gpg

echo "deb [signed-by=/etc/apt/keyrings/zenoh-public-key.gpg] https://download.eclipse.org/zenoh/debian-repo/ /" | sudo tee -a /etc/apt/sources.list > /dev/null

sudo apt update

sudo apt install zenoh


# TODO read
https://zenoh.io/blog/2022-08-12-zenoh-serial/
https://kamathrobotics.com/hardware-abstraction-for-sts3215-servos
https://github.com/derek-diaz/Carto
https://github.com/arounamounchili/linkforge
https://github.com/open-planning/roboplan


## doc

https://robofoundry.medium.com/esp32-micro-ros-actually-working-over-wifi-and-udp-transport-519a8ad52f65
https://micro.ros.org/docs/tutorials/core/first_application_linux/
https://zenoh.io/blog/2021-10-04-zenoh-pico-guide/
https://docs.px4.io/main/en/middleware/zenoh
https://zenoh.io/blog/2021-11-09-ros2-zenoh-pico/
https://control.ros.org/kilted/doc/getting_started/getting_started.html

https://control.ros.org/kilted/doc/ros2_control_demos/doc/index.html
https://github.com/ros-controls/ros2_control_demos/tree/master/example_7

### hardware components

https://control.ros.org/kilted/doc/getting_started/getting_started.html#hardware-components
https://youtu.be/ZRrC6Hss01Y

### NIX

#### update
```bash
nix-channel --update
```


https://sgvd.ai/post/2026-03-25-ros2-with-nix/
https://github.com/lopsided98/nix-ros-overlay
https://index.0x77.dev/blog/ros-devenv

### Gl application

#### WORK
You can also install nixgl in a nix profile

```bash
nix profile install github:guibou/nixGL --impure
```

#### WORKED but no more
```bash
nix-channel --add https://github.com/nix-community/nixGL/archive/main.tar.gz nixgl && nix-channel --update
nix-env -iA nixgl.auto.nixGLDefault
nixGLDefault
nixGLNvidia
nixGLNvidiaBumblebee
nixVulkanNvidia
```

### flake 


```bash
nix develop
```

### devenv

https://devenv.sh/

```bash
devenv update
```

#### update
```bash
devenv update
```

## Costruzione del modello del braccio


##Creazione del file per la realizzazionde della navigazione del braccio


#arduino
rosrun servo_control serial_node.py /dev/ttyACM0

#Commander
tool per comandare in terminal il braccio

rosrun moveit_commander moveit_commander_cmdline.py


### devcontainer

start ssh agent
```bash
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519
```

then run
```bash
DOCKER_BUILDKIT=1 docker build -t braccio_control_img . --ssh default
```

then launch the image with all build in with

share x with:
```bash
xhost local:root
```


```bash
colcon build --symlink-install --packages-select braccio_simulation braccio_control braccio_moveit
```

build zenoh-cpp
install in /usr/local
```bash
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=../../../.pixi/envs/default/
cmake --build . --target install
```