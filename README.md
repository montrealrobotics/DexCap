# ARCap: Collecting High-quality Human Demonstrations for robot Learning with Augmented Reality Feedback (Part II)

-------
## Table of Contents
- [Overview](#overview)
- [Installation](#installation)
- [Collecting data with the launcher](#collecting-data-with-the-launcher)
- [Running by hand](#running-by-hand)
- [Troubleshooting](#troubleshooting)
- [Acknowledgements](#acknowledgements)
- [BibTeX](#bibtex)
- [License](#license)

-------
## Overview

A person wearing a Quest 3 headset and a Rokoko glove drives a robot arm (xArm6 or Franka) and robot hand (LEAP hand or xArm gripper), and every demonstration is recorded. Everything is started and monitored from one page in a browser, the **teleop launcher** (`launcher/launcher.py`, http://localhost:8090).

| Machine                                   | What runs there                                                                                                                                                                                                                                                                                  |
| :---------------------------------------- | :----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Windows laptop**                        | The launcher, Rokoko Studio, VcXsrv (window for the pybullet view), and two Docker containers: `dexcap` (this repo: reads the glove and headset, solves IK, records data) and `deoxys_xarm_cont` (the xArm controller from [deoxys_control](https://github.com/montrealrobotics/deoxys_control)) |
| **Control computer** (Jetson Orin or NUC) | Only needed for a LEAP hand, the Franka, or if you choose to run the xArm controller here. If using a LEAP hand: its driver, in the `leap-hand-ros2` container from [LEAP_Hand_API](https://github.com/montrealrobotics/LEAP_Hand_API). If using the Franka: its controller                      |
| **Quest 3 headset**                       | The ARCap app ([ARCap](https://github.com/montrealrobotics/ARCap), branch `add_more_grippers`): streams head and wrist poses to the laptop and shows the virtual robot                                                                                                                           |
| **Rokoko glove**                          | Stream finger motion to Rokoko Studio on the laptop over WiFi                                                                                                                                                                                                                                    |

The xArm gripper needs no extra software: it is driven by the xArm controller. The laptop, headset and glove must be on the same WiFi network. The laptop, control computer and arm control box share a wired network (e.g. 192.168.42.x). Older (first-generation) Rokoko gloves can't see WPA3 networks: give them a WPA2-Personal network on the same subnet.

-------
## Installation

### Windows laptop

**Prerequisites**

1. Git for Windows.
2. Python 3.11 or newer from [python.org](https://www.python.org/downloads/windows/), with **Add python.exe to PATH** ticked. The launcher only uses the standard library. If `python` opens the Microsoft Store, turn off the python entries in **Settings → Apps → Advanced app settings → App execution aliases**.
3. NVIDIA driver and Docker Desktop (WSL 2 backend).
4. [VcXsrv](https://vcxsrv.com/), in its default folder. The launcher starts it with the right options.
5. [Rokoko Studio](https://www.rokoko.com/products/studio/download).
6. [scrcpy v5.0.1](https://github.com/Genymobile/scrcpy/releases/tag/v5.0.1), unzipped so that `%USERPROFILE%\tools\scrcpy-win64-v5.0.1\scrcpy.exe` exists. It gives the launcher's **Show headset view** button, and its `adb` keeps the headset awake. If [Meta Quest Developer Hub](https://developer.oculus.com/meta-quest-developer-hub/) is installed, its `adb` is used instead.
7. Only for cameras and tactile sensors: [usbipd-win](https://github.com/dorssel/usbipd-win) and the Ubuntu WSL distribution (`wsl --install -d Ubuntu`).
8. Only to build the headset app: Unity Hub with Unity 2022.3.34f1 and Android Build Support.

**Clone** the repositories side by side (the `dexcap` container mounts the whole `src` folder as `/workspace`):

```powershell
mkdir -p ~/dexcap_ws/src
cd ~/dexcap_ws/src
git clone https://github.com/montrealrobotics/DexCap -b main
git clone https://github.com/montrealrobotics/deoxys_control -b xarm
git clone https://github.com/montrealrobotics/ARCap -b add_more_grippers
```

**Reserve the headset port.** Other Windows services can grab UDP port 12346 (headset → laptop). Once, in an administrator PowerShell:

```powershell
netsh interface ipv4 add excludedportrange protocol=udp startport=12346 numberofports=1 store=persistent
```

**Build the Docker images** (from a PowerShell window on the laptop's desktop, not over SSH, or the build fails with "error getting credentials"):

```powershell
cd ~/dexcap_ws/src/DexCap
docker compose build

cd ~/dexcap_ws/src/deoxys_control
docker compose build deoxys_xarm_gpu
```

The launcher creates and starts the containers when needed. Docker Desktop on Windows doesn't support `network_mode: host`, so the containers publish their ports instead.

**Rokoko Studio**

1. Configure each glove over USB in Studio to join the WiFi network, then power it from a power bank.
2. Create a scene, add an actor and link the right glove to it. Leave Studio on this scene between sessions.
3. Under **Streaming**, open the settings of the custom stream (cube icon): forward IP = the laptop's WiFi IP, port **14043**, data format **JSONv3**.
4. In **Settings → Command API**, enable the API with port **14053** and key **1234**. The launcher uses it to turn streaming on and off.

**SSH key to the control computer** (if using a LEAP hand, or running the xArm controller there). The launcher starts them over SSH without a password:

```powershell
ssh-keygen -t ed25519
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh <user>@<control_computer_ip> "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
```

**Headset app.** Enable developer mode on the headset, connect it by USB and accept **Allow USB debugging** (tick **Always allow**). Open `ARCap\ARCap_Unity` in Unity 2022.3.34f1 and choose **File → Build And Run**.

**Desktop icon** for the launcher:

```powershell
cd ~/dexcap_ws/src/DexCap/launcher
$s = (New-Object -ComObject WScript.Shell).CreateShortcut("$([Environment]::GetFolderPath('Desktop'))\Teleop Launcher.lnk")
$s.TargetPath = "$PWD\launch.bat"; $s.WorkingDirectory = "$PWD"; $s.IconLocation = "$PWD\headset.ico,0"; $s.Save()
```

**First run.** Open the launcher's **Settings** tab and set the Quest IP, the xArm controller IP (your arm's control box) and the control computer's IP and login. The laptop's own WiFi IP is detected automatically.

### Control computer

Skip this if you use the xArm gripper and run the xArm controller on the laptop. The launcher expects the repositories in `~/arcap_ws/src` and the user to be able to run `docker` without `sudo`.

**If using a LEAP hand:**

```bash
mkdir -p ~/arcap_ws/src && cd ~/arcap_ws/src
git clone https://github.com/montrealrobotics/LEAP_Hand_API -b main
cd LEAP_Hand_API
docker compose build leap-hand-ros2
```

**If running the xArm controller here** instead of on the laptop: clone `deoxys_control` (branch `xarm`) into `~/arcap_ws/src`, run `docker compose build deoxys_xarm_gpu`, and choose **xArm controller runs on → Control computer** in the launcher.

<details>
    <summary>Franka arm</summary>

On the NUC, clone `deoxys_control` and build the controller in `deoxys_control/deoxys/`:

```shell
make -j build_franka=1
```

or build the `deoxys_franka` Docker image with `docker compose build deoxys_franka`.
</details>

-------
## Collecting data with the launcher

1. Power on the arm control box, the glove and the headset, and if used the control computer and the LEAP hand. Release the arm's e-stop. Open Rokoko Studio on the glove scene.
2. Open the launcher (desktop icon, or `python launcher\launcher.py`).
3. On **Data collection**, choose the robot arm, where the xArm controller runs, the robot hand (LEAP hand or xArm gripper), what to run (arm + hand, arm only, hand only, or simulation only), if using a LEAP hand the hand control (fingertip targets or a GeoRT model), and the folder to save recordings in.
4. Press **Start**. If a banner says Docker Desktop or VcXsrv isn't running, press its **Start it** button. The launcher starts in order, waiting for each: Rokoko streaming, the LEAP hand (if using one), the xArm controller and the teleop server. Each row turns green when its part is up, and the page says what to do next.
5. In the headset, open the ARCap app:
   - The laptop's IP is remembered; the keyboard only appears the first time (enter the IP the launcher shows). **Change IP** enters a different one.
   - Choose the arm and hand, then **Start**.
   - The virtual robot follows the left controller; press **X** to fix its base there.
   - **A** starts and stops a recording; the real arm only follows you while recording. **B** deletes the last recording. **Y** (when not recording) goes back to placing the robot.
6. Press **Stop** in the launcher when done. It stops everything and sets the hand back to neutral.

Recordings are saved as `<data folder>/<placement time>/<recording time>/traj.hdf5` (224x224 images for training), with a full-resolution video per camera (`wrist.mp4`, `left.mp4`, `tactile_left.mp4`, ...) and `<name>_timestamps.csv` next to it.

While the teleop runs, the launcher shows its status page: one card per data stream (Quest poses, IK results, Rokoko glove, xArm state, LEAP hand redis if using a LEAP hand, robot commands) with its rate and the time since its last packet, so a dropped stream shows up as a red card.

**Headset view and sleep.** **Show headset view** mirrors the headset on the laptop, and while a session runs the launcher keeps the headset awake even when it is taken off. Both work over WiFi, but the headset turns wireless debugging off when it reboots: after a reboot, have the USB cable plugged in when you press **Start** or **Show headset view**, then unplug it.

**Cameras and tactile sensors.** On the **Cameras** tab, press **Connect devices** (Windows asks for permission the first time), click a device's picture to see it live and drag it onto its role (wrist / left / right camera, left / right tactile sensor). Roles are remembered by USB port, so keep each device in the same port. Docker Desktop only sees USB devices attached to WSL; the launcher attaches the chosen ones at Start (with the Ubuntu WSL distribution running) and passes their `/dev/video` numbers to the teleop.

**Hand mapping (if using a LEAP hand; GeoRT, optional).** The **Hand mapping** tab records your hand with the glove, trains a [GeoRT](https://github.com/facebookresearch/GeoRT) model (cloned next to this repo), and tries any mapping, or plain fingertip targets, on the LEAP hand without the headset or arm. Models trained for the Allegro hand and converted to the LEAP hand follow the glove better than models trained for the LEAP hand. GeoRT needs its own GPU Python environment in the `dexcap` container, which is not yet part of the image.

**Franka.** Choosing Franka keeps the old setup: the arm controller (`auto_arm.sh`) and its LEAP hand run on the NUC (`CTRL_HOST.IP_ETH` in `franka.yaml`) and are started there by hand. The launcher shows the commands, waits for the NUC, the Franka and the LEAP hand's redis to answer, then starts the teleop with `--robot_arm franka`. The laptop's Ethernet must be on the Franka network (172.16.0.2).

Addresses, teleop arguments and container names are in `CONFIG` at the top of `launcher/launcher.py`; the Settings tab saves the addresses in `dexcap/configs/xarm.yaml` and `franka.yaml`. The page only listens on localhost, since it can move the robot. Reopen the launcher after changing its code.

-------
## Running manually

The launcher runs these steps; they are useful for debugging.

**If using a LEAP hand**, start it in the `leap-hand-ros2` container on the control computer:

```
ros2 launch leap_hand launch_leap_redis.py
```

**xArm controller**, in the `deoxys_xarm_cont` container. If using a gripper, add `-g`, and `-t` chooses which (`robotiq` or `xarm`):

```
docker exec -it deoxys_xarm_cont bash
cd deoxys_control
python deoxys/deoxys/robot_interfaces/xarm_interface/xarm_client.py <arm_ip> -g
```

<details>
    <summary>Franka controller (on the NUC)</summary>

Start the Franka: power on, unlock the joints, release the user stop and activate FCI. Then, in `deoxys_control/deoxys/`:

```shell
./auto_scripts/auto_arm.sh config/franka.yml
```
</details>

**Teleop server**, in the `dexcap` container:

```
docker exec -it dexcap bash
source /home/.venv/bin/activate
cd /workspace/DexCap
uv run --active scripts/teleop_server.py --real_robot True --use_gloves True --robot_arm xarm --laptop_ip <laptop_wifi_ip>
```

Without `--laptop_ip`, `--vr_host` and `--arm_host`, the addresses in `dexcap/configs/xarm.yaml` are used.

**Quest / Rokoko ports.** Docker Desktop stops forwarding a published UDP port into the container once the program listening on it exits. The launcher therefore runs `scripts/udp_relay.py` in the `dexcap` container: it keeps ports 12346 (Quest) and 14043 (Rokoko) open and passes the packets on to 22346 and 24043, where the teleop listens. If the relay is running, add `--pose_port 22346 --rokoko_port 24043` to the teleop command; without the relay, restart the container before each run.

-------
## Troubleshooting

| Problem                                      | Cause and fix                                                                                                                                                                                                                                                          |
| :------------------------------------------- | :--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The desktop icon says Python can't be found  | Python isn't installed or isn't on PATH                                                                                                                                                                                                                                |
| Everything is green but the arm doesn't move | Check the xArm log. "Cannot connect to the xArm at …": the arm is off or its IP in Settings is wrong. "xArm is stopped or in the wrong mode": the arm was stopped (e.g. from UFactory Studio); press Stop then Start. Also check the configured IP isn't another arm's |
| "Studio is not answering"                    | Open a scene in Rokoko Studio and enable **Settings → Command API** (port 14053, key 1234)                                                                                                                                                                             |
| No data from Rokoko                          | Check the custom stream in Studio forwards to the laptop's WiFi IP, port 14043, JSONv3                                                                                                                                                                                 |
| Show headset view: "adb not found"           | scrcpy isn't in `%USERPROFILE%\tools\scrcpy-win64-v5.0.1`, or the launcher was open before it was installed (reopen it)                                                                                                                                                |
| adb: "more than one device/emulator"         | The xArm container's port 5555 looks like an emulator to adb: use `adb -s <serial> …` (see `adb devices`)                                                                                                                                                              |
| The headset goes to sleep                    | Keep-awake needs adb: install scrcpy, authorize the laptop on the headset, and after a headset reboot press Start with the USB cable plugged in                                                                                                                        |
| "Lost the Quest stream"                      | Expected while placing the robot (the app sends nothing then). If it persists, restart the app after the teleop server is up                                                                                                                                           |

-------
## Acknowledgements
- Our policy training is implemented based on [robomimic](https://github.com/ARISE-Initiative/robomimic), [Diffusion Policy](https://github.com/real-stanford/diffusion_policy).
- The robot arm controller is based on [Deoxys](https://github.com/UT-Austin-RPL/deoxys_control).
- The robot LEAP hand controller is based on [LEAP_Hand_API](https://github.com/leap-hand/LEAP_Hand_API).
- The learned hand mapping uses [GeoRT](https://github.com/facebookresearch/GeoRT).

-------
## BibTeX
```
@article{}
```

-------
## License
Licensed under the [MIT License](LICENSE)
