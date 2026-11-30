# x2_teleop

PICO 4 Ultra로 AgiBot X2 Ultra 상체를 teleop하고 데이터는 로봇 안에서 바로 기록한다.

- **팔**: side grip을 쥐고 있는 동안 손목이 손의 움직임을 따라간다(clutch + relative motion). MC 모드 `UPPERBODY_REMOTE_SPLIT`에서 `UpperBodyCommandArray`를 publish한다.
- **손**: index trigger로 쥐고 놓는다. end effector(OmniHand 2025 O10 또는 OmniPicker)는 시작할 때 로봇에 물어 자동으로 판별한다.
- **보행**: B 버튼으로 보행 모드에 들어가 stick으로 움직인다(simulation에서만 검증).
- **기록**: GUI에서 고른 topic을 로봇 development unit에서 rosbag2(MCAP)로 기록하고 노트북으로 가져온다.

## 준비물

| 항목 | 비고 |
|---|---|
| 노트북 | Ubuntu 22.04, conda(miniconda). ROS 2 Humble은 conda(RoboStack)로 들어온다(시스템 ROS 불필요) |
| X2 Ultra | firmware v1.1.5, v1.0.0에서 검증. 유선 또는 로봇 Wi-Fi로 연결([로봇 연결](#로봇-연결)) |
| ssh 키 | `ssh-copy-id agi@10.0.1.41`. 메시지 정의와 기록 파일을 가져올 때 쓴다 |
| PICO 4 Ultra | 헤드셋 앱은 레포에 있다([헤드셋 앱](#헤드셋-앱)). 헤드셋과 노트북은 같은 공유기에 붙인다 |
| XRoboToolkit PC Service | 노트북에 시스템 설치(`/opt/apps/roboticsservice`). [GitHub release](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases)에서 받는다. 시스템 설치는 이것뿐이다 |

## 설치

```bash
git clone --recurse-submodules <repo URL> x2_teleop && cd x2_teleop
conda env create -f environment.yml && conda activate x2_teleop   # ROS 2 Humble, PyQt5, MuJoCo/mink (Python 3.11)
ssh-copy-id agi@10.0.1.41    # 로봇을 켜고 유선으로 연결한 상태에서
scripts/setup_env.sh         # 아래 1~4
scripts/test.sh              # unit test (로봇 불필요)
scripts/gui.sh               # GUI 실행
```

`scripts/setup_env.sh`가 하는 일:

1. **aimdk_msgs**: development unit의 `/agibot/software/common/share/aimdk_msgs`에서 interface 파일(.idl)을 ssh로 받아 `ros_ws/`에서 빌드한다. 로봇이 쓰는 정의를 그대로 가져오므로 firmware와 어긋날 일이 없다. 주소가 다르면 `--robot <host>`를 붙인다. 로봇 없이 설치할 때는 로봇의 `share/aimdk_msgs/{msg,srv}`를 묶은 `.tgz`를 `--msgs-archive <tgz>`로 넘긴다.
2. **PICO binding**: submodule `third_party/XRoboToolkit-PC-Service-Pybind`를 conda 환경에 빌드한다(`--no-pybind`로 생략). PC Service와 함께 설치된 client library(`/opt/apps/roboticsservice/SDK`)에 link하고, 없으면 `third_party/pxrea_sdk`의 사본을 쓴다.
3. **IK 모델**: `assets/x2_ultra/`에 들어 있다. 없으면 submodule `third_party/agibot_x2_urdf`에서 `scripts/build_ik_model.py`로 다시 만든다.
4. 이 패키지를 editable로 설치한다.

바탕화면 아이콘은 `scripts/install_desktop_launcher.sh`로 만든다.

## 헤드셋 앱

컨트롤러 데이터를 보내는 XRoboToolkit client apk가 `third_party/pico_app/`에 있다.

```bash
scripts/pico_app.sh info      # 연결된 헤드셋과 설치된 앱 버전
scripts/pico_app.sh install   # 레포의 apk를 헤드셋에 설치
scripts/pico_app.sh pull      # 헤드셋의 앱을 레포로 복사
```

1. 헤드셋 설정에서 개발자 모드와 USB 디버깅을 켜고 USB-C로 노트북에 꽂는다. 헤드셋에 "USB 디버깅 허용"이 뜨면 수락한다. `adb devices`에 보이면 된다(adb는 `sudo apt install adb`).
2. `scripts/pico_app.sh install`
3. 노트북에서 PC Service를 먼저 띄운다(상태는 GUI NETWORK 패널에 나온다). 헤드셋 앱을 열고 목록에 뜬 노트북 주소를 trigger로 고르면 WORKING으로 바뀐다. 주소가 안 뜨면 앱의 Network 항목에 직접 넣는다.

## 로봇 연결

- **유선**: 노트북 유선 포트를 10.0.1.2/24로 잡고 로봇에 꽂는다. development unit 10.0.1.41, motion control PC 10.0.1.40(접속 금지), sensor unit 10.0.1.42.
- **Wi-Fi**: 로봇 `wifi0`가 현장 공유기에서 받은 주소를 GUI의 Robot IP에 넣는다. 로봇 DDS는 유선망에만 열려 있어서 노트북이 10.0.1.0/24를 그 주소로 route해야 한다(GUI "Add route", nmcli 영구 설정). discovery가 느리고 bandwidth도 좁으니 운용은 유선으로 한다.
- 어느 쪽이든 GUI가 Fast DDS unicast discovery profile(`~/.config/x2_teleop/fastdds_robot.xml`)을 만들어 쓴다. domain ID는 0이다.

### 다른 로봇으로 바꿀 때

로봇마다 ssh 키와 Wi-Fi 주소만 다르다. 내부 주소(10.0.1.x)와 topic·service 이름은 X2 Ultra끼리 모두 같다.

1. 새 로봇에 키를 넣는다: `ssh-copy-id agi@10.0.1.41`(Wi-Fi로 붙었으면 그 주소).
2. firmware가 다르면 `scripts/setup_env.sh --robot <주소>`로 메시지 정의를 그 로봇에서 다시 받는다. 어느 로봇에서 받았는지는 `ros_ws/src/aimdk_msgs/SOURCE.txt`에 firmware와 serial number로 남는다.
3. Wi-Fi라면 GUI의 Robot IP를 바꾸고 Add route를 누른다. end effector는 START할 때 로봇에 물어 알아서 맞춘다.

## 사용

GUI(`scripts/gui.sh`) 패널:

| 패널 | 내용 |
|---|---|
| NETWORK | 대상, 주소, route, PC Service·PICO 상태 |
| ROBOT | MC 모드, 자세, 손, control source. Stand/Damping/Passive 버튼 |
| TELEOP | 모드 순서, Record·Walk·Dry-run, START/STOP |
| SETTINGS | 손·팔·보행 배율 |
| DATA RECORD | 로봇 쪽 기록 |
| ROBOT VISION | 카메라 한 대 |

시작 순서:

1. 리모컨으로 로봇을 세운다(또는 STAND_DEFAULT). 비상정지는 리모컨으로 하니 계속 손에 쥐고 있는다.
2. PICO 앱을 켜고 NETWORK 패널의 Probe PICO로 헤드셋과 컨트롤러가 잡히는지 본다.
3. ROBOT 패널에 MC 모드와 팔 상태 주기가 나오는지 확인한다. Control source가 `app_proxy`나 `rc`면 그 앱이나 리모컨 세션부터 끝낸다.
4. START. 노드는 HAL 팔 상태를 받은 뒤 end effector 종류를 묻고 MC 모드를 바꾸고 지금 자세에서 ramp-in한다.
5. STOP(= Ctrl+C). publish를 멈추고 보행 속도는 0으로 보낸다.

터미널에서 바로 돌릴 때:

```bash
source scripts/env_robot.sh
python3 scripts/upper_body_teleop_node.py --set-mode sd+urs --source synth --dry-run --max-seconds 10   # publish 없이 전체 경로 점검
python3 scripts/upper_body_teleop_node.py --set-mode sd+urs --source live --record ~/datasets/xr.npz   # 실제 teleop
```

## 조작

| 입력 | 동작 |
|---|---|
| side grip(중지) | 쥐고 있는 동안 그 팔이 손을 따라간다. 놓으면 그 자리에 서고, 다시 쥐면 지금 위치에서 이어 간다 |
| index trigger | 한 번 당기면 쥐고, 다시 당기면 놓는다(`hand.mode: toggle`). `binary`는 누르고 있는 동안만 쥔다 |
| A(오른쪽) | 전체 hold 켜기/끄기. 켜져 있으면 아무것도 움직이지 않는다 |
| X(왼쪽) | heading 보정. 로봇 정면을 보고 양손을 나란히 든 채 누른다 |
| B(오른쪽) | 팔 teleop ↔ 보행 모드. 보행 모드에서는 왼쪽 stick으로 이동하고 오른쪽 stick으로 돈다 |

XR 데이터가 끊기거나 팔이 명령에서 많이 벗어나면 노드는 hold하거나 지금 자세에 다시 맞춘 뒤 ramp-in한다. 머리에는 어떤 경우에도 명령을 보내지 않는다.

## 데이터 기록

DATA RECORD 패널에서 topic을 고르고 Tag를 적은 뒤 ● REC / ■ STOP을 누른다. "Record with START/STOP"을 켜면 teleop과 같이 돈다.
기록은 development unit에서 `ros2 bag record -s mcap`으로 돌기 때문에 카메라·LiDAR·관절 상태가 publish rate 그대로 남는다. 노트북에서 subscribe하면 큰 topic은 0.3~0.7 Hz로 떨어진다.
멈추면 topic별 메시지 수와 Hz가 나오고, Fetch를 누르면 rsync로 녹화 폴더에 복사된다. 터미널에서는 `scripts/x2_record.py`로 기록하고 가져온 MCAP 요약은 `scripts/bag_info.py`로 본다.

## 안전 장치

- MC가 기대한 모드를 보고할 때만 publish한다. 모드 전환이 거부되면 이유(HDS 경고 코드 등)를 log에 남기고 멈춘다.
- `guard` 설정으로 joint limit, velocity limit, tracking error resync, XR 끊김 hold, 재진입 ramp-in을 건다.
- IK가 팔과 몸통·머리 사이, 양팔 사이의 self-collision을 피한다. 로봇 MC는 self-collision을 검사하지 않는다. 손과 gripper는 collision geometry에 없으니 손목 근처는 사람이 지켜본다.
- 보행 input source priority는 30이라 리모컨(80)과 앱(60)이 항상 이긴다. 속도 한계는 LOW 모드 아래로 묶는다.
- 제조사 수칙: 서 있거나 걷는 중에 ROS 노드를 대량으로 띄우지 말 것, 로봇 시스템·DDS 설정을 바꾸지 말 것, motion control PC에 접속하지 말 것. 이 레포는 노드 1개와 recorder 1개만 띄우고 로봇 시스템·DDS 설정은 건드리지 않는다.
- 손목 pitch(J6) 모터는 torque margin이 작다. 무거운 물체를 든 채 손목을 꺾고 오래 멈춰 있으면 overload 경고로 상체가 잠기고 재부팅해야 풀린다.

## 구조

| 경로 | 내용 |
|---|---|
| `x2_teleop/` | `arm_ik`(mink IK), `upper_body_retarget`(clutch·relative motion), `command_guard`, `hand`, `locomotion`, `mc_node`(ROS I/O), `messages`, `xr_source`·`xr_frames`(PICO), `netcfg`, `recorder`, `gui/` |
| `scripts/` | 실행 `gui.sh`·`teleop_gui.py`·`upper_body_teleop_node.py`·`env_robot*.sh` / 설치 `setup_env.sh`·`fetch_robot_msgs.sh`·`build_ik_model.py`·`pico_app.sh` / 기록 `x2_record.py`·`bag_info.py`·`xr_record.py` / 점검 `hand_probe.py`·`mc_action.py` / `test.sh` |
| `configs/x2_upper_teleop.yaml` | 모든 파라미터(IK, clutch, guard, 손, 보행, 네트워크, 카메라, 기록 topic 목록) |
| `assets/x2_ultra/` | IK 모델(공개 모델에서 생성, convex hull collision geometry, 0.9 MB) |
| `third_party/` | submodule: PICO binding(MIT), AgiBot X2 URDF/MJCF(Mulan PSL v2). `pxrea_sdk/`: PC Service client library 사본(Apache 2.0). `pico_app/`: 헤드셋 앱 apk(34 MB) |
| `ros_ws/` | `aimdk_msgs_pkg/`: 패키지 template. `src/`·`install/`: 설치 때 생성(gitignore) |
| `tests/` | unit test(`scripts/test.sh`) |

GUI 설정은 `~/.config/x2_teleop/`에 있다(`gui.json`, 노드용 `teleop_config.yaml`, DDS profile).

## 출처

- 로봇 interface: [AgiBot AimDK](https://x2-aimdk.agibot.com/en/latest/)
- IK 모델: [agibot_x2_urdf](https://github.com/AgibotTech/agibot_x2_urdf)
- PICO 연결: XR-Robotics XRoboToolkit([PC-Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service), [PC-Service-Pybind](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind), [Unity-Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client))
- IK solver: [mink](https://github.com/kevinzakka/mink)

## 라이선스

x2_teleop 코드는 [Apache-2.0](LICENSE)이다(Copyright 2026 IL). 가져다 쓴 구성 요소는 각자의 라이선스를 따른다.

| 구성 요소 | 위치 | 라이선스 |
|---|---|---|
| XRoboToolkit PC-Service-Pybind | `third_party/XRoboToolkit-PC-Service-Pybind` (submodule) | MIT |
| XRoboToolkit PC Service client library | `third_party/pxrea_sdk/` | Apache-2.0 |
| XRoboToolkit 헤드셋 앱 | `third_party/pico_app/` | MIT. 앱에 들어 있는 PICO Integration SDK는 PICO 라이선스 |
| AgiBot X2 URDF/MJCF | `third_party/agibot_x2_urdf` (submodule), `assets/x2_ultra/` | Mulan PSL v2 |
| mink | pip 의존성 | Apache-2.0 |
| aimdk_msgs | 설치할 때 로봇에서 받는다(레포에 없음) | AgiBot |
