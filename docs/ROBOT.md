# The real robot: network, services, hands, camera

Everything we found out about the event robot (Unitree G1 29-DoF with Inspire RH56DFQ hands, rented from MYBOTSHOP), and how to bring it up. Status as of 28 Nov 2026.

**Safety first.** Never command the robot unless someone supervises it with the e-stop in reach. Keep the hoist cable clear of the arms. The first time a hand driver starts, keep the hands clear: one hand still had a stored "fingers closed" target from an earlier user.

## 1. Network

```
 laptop enp12s0 192.168.123.2/24 ──(Ethernet)── G1 switch ─┬─ PC1 192.168.123.161  locomotion / balance (Unitree's, closed; answers ping only)
                                                           └─ PC2 192.168.123.164  Jetson Orin NX 16 GB, Ubuntu 20.04: our camera server + hand service
 laptop Wi-Fi hotspot 10.42.0.1 ──── Quest 3 (VR teleop only; the robot LAN has no Wi-Fi)
```

```bash
scripts/setup_network.sh enp12s0        # once per laptop: NetworkManager profile "g1-robot", static 192.168.123.2/24
nmcli con up g1-robot                   # later sessions
ping 192.168.123.164
ssh unitree@192.168.123.164             # PC2 (user unitree, password auth; ask the robot provider for the password)
```

- **DDS:** the robot publishes on domain 0. The laptop receives `rt/lowstate` at about 1 kHz (29 joints, IMU, motor temperatures) and `rt/inspire/state` at about 100 Hz once the hand service runs. Set `robot.network_interface` in `configs/task.yaml` to your wired interface.
- **PC2 clock:** it was set to 1970 and the robot has no network time, so TLS and certificate dates can fail. Set it after every reboot, for example from the laptop: `ssh -t unitree@192.168.123.164 "sudo date -u -s '$(date -u +'%Y-%m-%d %H:%M:%S')'"`.

## 2. Services on PC2

Two services, both read-only until a teleop program sends commands:

| Service | What | How it runs |
|---|---|---|
| Camera server | teleimager **v2.0.8**, conda env `teleimager_v2`, head camera over ZMQ port 55555, WebRTC off | config: [`robot/teleimager_server.yaml`](../robot/teleimager_server.yaml), installed as `~/.config/teleimager/teleimager_server.yaml` |
| Inspire hand service | Unitree's `~/DFX_inspire_service/build/inspire_g1 --network eth0` (needs sudo for the serial ports) | publishes `rt/inspire/state`, listens on `rt/inspire/cmd` |

```bash
scripts/robot_services.sh status     # ports 55555 / 60000 listening? inspire_g1 running?
scripts/robot_services.sh start      # asks for the robot password: once for ssh, once for sudo
scripts/robot_services.sh stop
```

**Why WebRTC is off:** with WebRTC the Quest would fetch the video directly from the robot (192.168.123.164), but the Quest sits on the laptop's hotspot and cannot reach the robot's LAN. With ZMQ only, the laptop relays the frames to the headset.

**What we installed on PC2** (it has no internet, so packages were copied over with `scp` and installed offline):
- a new conda env `teleimager_v2` with teleimager **v2.0.8** installed with `--no-deps` (the same version as the laptop's xr_teleoperate submodule);
- PyTurboJPEG **1.8.3** (2.x needs libjpeg-turbo 3; PC2's Ubuntu 20.04 has 2.x), `logging_mp` 0.2.5 and `psutil`;
- `robot/teleimager_server.yaml` from this repo copied to `~/.config/teleimager/teleimager_server.yaml` (put your own D435i serial number in it: `rs-enumerate-devices -s`).

Use the same teleimager version on the laptop and PC2 (we did not try mixing the old v1.5.0 with v2.0.8).

## 3. Hands

- Model: Inspire RH56DFQ-2L (left) / -2R (right). Connected through an FTDI FT4232H quad USB-serial adapter on PC2 (`/dev/ttyUSB0-3`). **Right hand = `/dev/ttyUSB1`, left = `/dev/ttyUSB2`** (as Unitree's service assumes; *not yet confirmed by watching which hand moves*). Both hands have ID 1, 115200 baud, Modbus RTU, RH56DFX/DFQ register map.
- If left and right are crossed: swap the two ports in `inspire_g1.cpp` in `~/DFX_inspire_service` and rebuild.
- In xr_teleoperate the hands are `--ee inspire_dfx` (serial service). The dataset robot type is `Unitree_G1_Inspire_HeadCam` (our patch), the eval name `inspire1`. All mapped in `configs/task.yaml` `ee_map`.
- **Known problem (28 Nov): the fingers did not move.** Commands reached the service (one matched reader on `rt/inspire/cmd`) and the state read fine, but the measured angles never changed. Likely cause on the hand side: speed / force setpoint registers at 0, or a stuck status. Next step: stop `inspire_g1`, read the SPEED_SET / FORCE_SET / ERROR / STATUS registers (read-only), restart. Because of this, our task uses the **palms only** (push and press), no grasping.

## 4. Camera

One Intel RealSense D435i on the head (USB on PC2), used monocular at 640×480, 30 fps. No wrist cameras. Upstream `unitree_lerobot` expects a stereo head camera plus two wrist cameras for the Inspire robot type, hence our patch `patches/unitree_lerobot_single_head_camera.patch` (adds `Unitree_G1_Inspire_HeadCam`, and stops eval from splitting a monocular frame in two).

## 5. Ways to move the arms

| Program | Input | Notes |
|---|---|---|
| `sim/digital_twin.py --send-real` | game controller / twin | what we used; safest path, see [GAMEPAD_TWIN.md](GAMEPAD_TWIN.md) |
| `scripts/teleop_record.sh` (xr_teleoperate) | Quest 3 hand tracking | see [VR_TELEOP.md](VR_TELEOP.md) section 3. Upstream allows only hand tracking with Inspire hands. On quit it sends the arms to their home pose |
| `scripts/eval_real.sh --i-am-supervising policy|replay` | trained policy / recorded episode | upstream `eval_g1.py` / `replay_robot.py`: always command the robot |

All of them leave balance and walking to Unitree's controller on PC1 (`--motion` / `rt/arm_sdk`).

## 6. Observations

- **Motor temperatures:** the waist roll / pitch motors reached 75-81 °C just standing (and rising); everything else stayed under 65 °C. The digital twin shows the hottest motor; pause above ~85 °C.
- **G1 elbow at 0 rad = forearm pointing forward**, so in the default standing pose the hands are ~0.85 m high, about at table height. Approach the table with the arms raised.
- **Reach:** from the long side the palms reach only ~18 cm into the 51.8 cm bay (see [SIMULATION.md](SIMULATION.md#findings)).
- PC2 has leftovers from earlier users (`~/g1_event`, `~/NONHUMAN/...`, `~/dev/unitree_rl_lab`, old `~/teleimager` v1.5.0, a `tv` env pointing to a deleted folder). We did not touch them and do not need them.
