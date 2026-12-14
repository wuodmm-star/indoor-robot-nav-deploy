# Indoor Mobile Robot Navigation — Field Deployment (ROS 2 Humble)

[English](#english) | [日本語](#日本語)

---

## English

### Overview

This repository contains the navigation and mission software I developed while deploying an
**indoor sanitation / trash-patrol mobile robot** at a real customer site in China.
The robot runs **ROS 2 Humble on an NVIDIA Jetson Orin**, uses a **3D LiDAR (RoboSense)** for
LiDAR-inertial odometry and map-based localization, and navigates with **Nav2** on a
**four-wheel-steering (4WS) chassis** that supports differential, omnidirectional ("crab") and
in-place rotation modes.

The work covers the whole path from raw sensor data to an operator-facing web UI:
point-cloud filtering, localization hand-over, costmap tuning, custom Nav2 plugins for the 4WS
chassis, narrow-doorway passing, a patrol / trash-pickup mission manager, and robustness tools
for unattended operation (clock-jump guard, boot sequencing, rate monitoring).

> **Public release notice.** This is a sanitized excerpt of a production codebase.
> Site maps, recorded data, calibration results, credentials, vendor SDKs, teammates' code
> (robot-arm grasping, perception models) and third-party packages are **not included**.
> In several files the **core algorithm implementations have been removed**: the function
> signatures, docstrings and header comments are kept so that the design remains readable
> (see [What is omitted](#what-is-omitted)).

### System architecture

```mermaid
flowchart LR
  subgraph Sensors
    L[3D LiDAR<br/>RoboSense]
    I[IMU]
    C[Front camera]
  end

  subgraph Perception & Localization
    F[cloud_filter_node<br/>body crop / height band /<br/>voxel / outlier removal]
    LIO[FAST-LIO<br/>LiDAR-inertial odometry]
    LOC[Map-based localization<br/>hdl_localization / FASTLIO2 localizer]
    AD[fwmid_loc_adapter<br/>shadow-mode comparison<br/>& hand-over]
  end

  subgraph Navigation [Nav2]
    CM[Costmaps<br/>STVL + motion-aware decay]
    PL[Planners<br/>Smac Lattice / Smac 2D]
    CT[Controllers<br/>MPPI + RotationShim<br/>turn / crab controllers]
    BH[Behaviors<br/>LateralShift / AxisDrive]
    DP[door_prealign<br/>narrow-door detection &<br/>two-stage approach]
    NP[narrow_passage_parallel<br/>narrow-passage supervisor]
  end

  subgraph Mission
    PK[fwmid_trash<br/>patrol / approach / pickup<br/>state machine, PGR approach]
  end

  subgraph Operator
    WEB[fwmid_web<br/>desktop & mobile web UI<br/>rosbridge]
  end

  subgraph Chassis
    BR[fw_mid_bringup<br/>cmd_vel ⇄ CAN bridge,<br/>wheel odometry]
    CH[4WS chassis<br/>CAN]
  end

  L --> F --> CM
  L --> LIO --> LOC --> AD --> PL
  I --> LIO
  C --> PK
  WEB <--> PK
  WEB <--> DP
  DP --> PL
  NP --> CT
  PK --> PL
  PL --> CT --> BR --> CH
  BH --> BR
  CH --> BR
```

Main data flow: LiDAR → filtering → STVL costmap for obstacle marking/clearing;
LiDAR + IMU → FAST-LIO odometry → map-based localization (`map → odom`);
operator goal (web UI) → narrow-door pre-check → Nav2 planner → controller → chassis bridge → CAN.

### Packages

| Package | Type | Description |
|---|---|---|
| `fw_mid_nav` | launch / config | System bring-up, localization (hdl / lidar_localization / FASTLIO2 localizer), mapping, Nav2 parameters and behavior trees |
| `fw_mid_bringup` | C++ / Python | Chassis bridge (`cmd_vel` → CAN control command, feedback → odometry, motion-mode guard) and the LiDAR **cloud filter** node |
| `spatio_temporal_voxel_layer` | C++ (fork) | STVL 2.3.4 with an added **motion-aware voxel decay** (robot-motion based and moving-obstacle based clearing); all additions are off by default. See `FWMID_CHANGES.md` |
| `fwmid_tf_rotation_shim` | C++ Nav2 plugin | Rotation-shim controller adapted to the 4WS chassis and to TF latency |
| `fwmid_turn_controller` | C++ Nav2 plugin | In-place turn controller with chassis dead-band handling |
| `fwmid_crab_controller` | C++ Nav2 plugin | Omnidirectional ("crab") path-following controller |
| `fwmid_behaviors` | C++ Nav2 plugins | `LateralShift` and `AxisDrive` recovery / alignment behaviors |
| `fwmid_tf_cpp` | C++ | Small C++ TF buffer library used from Python via ctypes (reduces CPU load) |
| `fwmid_loc_adapter` | C++ | Adapter for the FASTLIO2 localizer: shadow-mode comparison against the running localizer, then active hand-over of `map → odom` |
| `door_prealign` | Python | Narrow-doorway detection on the global costmap along the planned path, and a two-stage "align, rotate, pass" approach on top of Nav2 |
| `narrow_passage_parallel` | Python | Narrow-passage supervisor / hand-over state machine running in parallel with Nav2 |
| `fwmid_trash` | Python | Patrol and trash-pickup mission manager: zone patrol, target queue, approach (PGR-based), re-observation, recovery |
| `fwmid_web` | Python / HTML / JS | Operator web UI (desktop, mobile, simplified mode): map, goals, zones, patrol control, emergency stop, map management, system monitor |
| `livox_ros_driver2` | msgs only | Message definitions required to build FAST-LIO without the full Livox driver |
| `tools/` | scripts | Boot sequencing, clock-jump guard (RTC-less Jetson), health logger, topic-rate monitor, one-shot start script |

### My contributions

I was responsible for bringing the navigation stack up on the real robot and keeping it running on site:

- **LiDAR point-cloud filtering** – a single-pass C++ filter (body crop, height band, voxel down-sampling,
  hash-grid radius outlier removal, stricter filtering near the body) that replaced a chain of
  `pcl_ros` nodes; CPU usage dropped from ~0.6 to ~0.2 cores with identical output; input fallback
  when the upstream self-filter stops.
- **Costmap / STVL** – switched obstacle handling to STVL and added motion-aware voxel decay so that
  stale obstacles behind the robot and trails of walking people are cleared quickly while low obstacles in
  the LiDAR blind zone are kept.
- **Chassis control** – `cmd_vel` → CAN bridge for the 4WS chassis, command rate and acceleration limits
  tuned from logged runtime data, motion-mode switching, and custom Nav2 controllers/behaviors for
  in-place turns, crab motion and lateral alignment.
- **Narrow doorways** – detection of narrow doors along the planned path and a two-stage approach
  (align in front of the door → rotate → pass straight); porting of my own PGR-based
  (path-generating regulator) controller to the robot.
- **Localization robustness** – shadow-mode evaluation and hand-over to a FAST-LIO based localizer,
  fixes for startup clock jumps on an RTC-less Jetson, boot sequencing of lifecycle nodes.
- **Patrol / pickup mission** – zone-based patrol, target queue, approach and recovery logic.
- **Operator UI** – desktop and mobile web clients used by non-technical staff on site
  (start / pause / stop, zones, map building and switching, manual relocalization, emergency stop).

### Dependencies

- Ubuntu 22.04, ROS 2 Humble, Nav2 (Smac planner, MPPI controller), `pointcloud_to_laserscan`, `slam_toolbox`, `rosbridge_suite`, PCL, Eigen
- Third-party packages (not included; see `dependencies.repos`):
  [FAST_LIO](https://github.com/hku-mars/FAST_LIO) (RoboSense variant),
  [rslidar_sdk](https://github.com/RoboSense-LiDAR/rslidar_sdk),
  [hdl_localization](https://github.com/koide3/hdl_localization),
  [ndt_omp](https://github.com/koide3/ndt_omp),
  [fast_gicp](https://github.com/SMRT-AIST/fast_gicp),
  [lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2),
  FASTLIO2_ROS2 localizer
- Vendor chassis CAN driver and messages (`yhs_can_control`, `yhs_can_msgs`) – **not included** (vendor SDK)

### Build

```bash
mkdir -p ~/robot_ws && cd ~/robot_ws
git clone <this repository> src/indoor-robot-nav-deploy
vcs import src < src/indoor-robot-nav-deploy/dependencies.repos   # optional: public third-party packages
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DBUILD_TESTING=OFF
```

**Build status of this public release** (checked in a clean ROS 2 Humble + Nav2 container, without the third-party packages):

| Result | Packages |
|---|---|
| Builds | `door_prealign`, `fwmid_behaviors`, `fwmid_crab_controller`, `fwmid_tf_cpp`, `fwmid_tf_rotation_shim`, `fwmid_turn_controller`, `fwmid_web`, `fwmid_trash`, `narrow_passage_parallel`, `livox_ros_driver2` |
| Does not build | `fw_mid_bringup` (needs the vendor `yhs_can_msgs`), `fwmid_loc_adapter` (needs the FASTLIO2_ROS2 `interface` package), `spatio_temporal_voxel_layer` (motion-decay implementation omitted), `fw_mid_nav` (depends on the above at run time) |

Python packages build, but modules whose bodies were removed raise `NotImplementedError` when called.

### Running (on the real robot)

```bash
# full stack: LiDAR driver, FAST-LIO, localization, Nav2, chassis bridge, web UI
bash tools/start_all.sh
# or step by step
ros2 launch fw_mid_nav fw_mid.launch.py map_file:=<map.yaml> map_3d:=<map_3d.pcd>
ros2 launch fwmid_web web.launch.py          # web UI on http://<robot-ip>:8090/
# mapping
ros2 launch fw_mid_nav mapping.launch.py out_dir:=~/maps/new_map
```

Maps, IP addresses and device paths in the configuration are placeholders (`192.168.x.x`, `/home/robot/...`).

### Demo

Field videos and maps from the deployment site cannot be published. The behaviour can be followed through:

- the web UI pages in `src/fwmid_web/www/` (open `index.html` / `mobile_full.html` with a rosbridge server),
- the design notes at the top of each source file and `spatio_temporal_voxel_layer/FWMID_CHANGES.md`,
- `door_prealign/README.md` for the narrow-door pipeline.

### What is omitted

| Omitted | Reason |
|---|---|
| Implementations of `cloud_filter_node.cpp`, STVL `motion_decay.cpp`, `door_prealign/core.py`, `narrow_passage_core_v3.py`, and the PGR / approach / grasp-alignment / picker / detector modules in `fwmid_trash` | Core algorithms; signatures and design comments kept |
| Robot-arm grasping, perception service, quadruped pipeline | Teammates' work |
| Vendor chassis SDK, third-party packages | Licensing; available upstream |
| Maps, rosbags, logs, images, calibration, model weights | Site data |

Code comments are mostly in Chinese (the original working language of the project).

---

## 日本語

### 概要

本リポジトリは、中国国内の実際の現場に **屋内清掃・ゴミ巡回ロボット** を導入した際に、私が開発したナビゲーションおよびミッション系ソフトウェアをまとめたものです。
ロボットは **NVIDIA Jetson Orin 上の ROS 2 Humble** で動作し、**3D LiDAR（RoboSense）** による LiDAR 慣性オドメトリと地図ベースの自己位置推定を行い、
差動・全方向（カニ歩き）・その場旋回に対応した **四輪独立操舵（4WS）シャーシ** 上で **Nav2** により走行します。

センサの生データから現場スタッフ向けの Web UI まで、以下を一通り担当しました：
点群フィルタ、自己位置推定の切り替え、コストマップ調整、4WS シャーシ向け Nav2 カスタムプラグイン、狭い扉の通過、
巡回・ゴミ回収ミッション管理、無人運用のための堅牢化ツール（時刻ジャンプ対策、起動シーケンス、周期監視）。

> **公開版についての注意**：本リポジトリは実運用コードから機密情報を除いた抜粋です。
> 現場の地図、計測データ、キャリブレーション結果、認証情報、ベンダー SDK、チームメンバーのコード（ロボットアーム把持・認識モデル）、
> およびサードパーティパッケージは **含まれていません**。
> また一部のファイルでは **中核アルゴリズムの実装を削除** しています。関数シグネチャ、docstring、冒頭の設計コメントは残してあるため、
> 設計内容は読み取れます（[公開していないもの](#公開していないもの) を参照）。

### システム構成

構成図は英語セクションの mermaid 図を参照してください。主なデータの流れ：

- LiDAR → 点群フィルタ → STVL コストマップ（障害物のマーキング／クリア）
- LiDAR + IMU → FAST-LIO オドメトリ → 地図ベース自己位置推定（`map → odom`）
- オペレータの目標（Web UI）→ 狭い扉の事前判定 → Nav2 プランナ → コントローラ → シャーシブリッジ → CAN

### 主なモジュール

| パッケージ | 内容 |
|---|---|
| `fw_mid_nav` | 全体起動、自己位置推定（hdl / lidar_localization / FASTLIO2 localizer）、地図作成、Nav2 パラメータと行動木 |
| `fw_mid_bringup` | シャーシブリッジ（`cmd_vel` → CAN 指令、フィードバック → オドメトリ、走行モード保護）と LiDAR **点群フィルタ** |
| `spatio_temporal_voxel_layer` | STVL 2.3.4 のフォーク。**運動に応じたボクセル減衰**（自車の運動／移動障害物に基づくクリア）を追加。追加機能は既定で無効。`FWMID_CHANGES.md` 参照 |
| `fwmid_tf_rotation_shim` / `fwmid_turn_controller` / `fwmid_crab_controller` | 4WS シャーシ向け Nav2 コントローラ（回転シム、その場旋回、カニ歩き追従） |
| `fwmid_behaviors` | Nav2 ビヘイビア `LateralShift`・`AxisDrive`（横移動・軸方向の位置合わせ） |
| `fwmid_tf_cpp` | Python から ctypes で使う軽量 C++ TF バッファ（CPU 負荷削減） |
| `fwmid_loc_adapter` | FASTLIO2 localizer のアダプタ。稼働中の自己位置推定とのシャドー比較を経て `map → odom` を引き継ぐ |
| `door_prealign` | 計画経路上の狭い扉をグローバルコストマップから検出し、「扉前で正対 → 旋回 → 直進通過」の 2 段階アプローチを Nav2 上で実行 |
| `narrow_passage_parallel` | Nav2 と並行して動く狭路通過の監視・引き継ぎ状態機械 |
| `fwmid_trash` | 巡回・ゴミ回収ミッション管理：エリア巡回、ターゲットキュー、PGR ベースの接近、再観測、リカバリ |
| `fwmid_web` | オペレータ用 Web UI（PC 版・スマホ版・簡易版）：地図、目標指示、エリア設定、巡回操作、非常停止、地図管理、システム監視 |
| `tools/` | 起動シーケンス、時刻ジャンプガード（RTC 非搭載 Jetson 対策）、ヘルスログ、トピック周期監視、一括起動スクリプト |

### 担当した内容

実機へのナビゲーションスタックの立ち上げと、現場での安定稼働を担当しました。

- **LiDAR 点群フィルタ**：車体除去・高さ帯抽出・ボクセル間引き・ハッシュグリッドによる半径外れ値除去・車体近傍の厳格フィルタを 1 パスで行う C++ ノードを実装。
  `pcl_ros` ノードの連結を置き換え、出力を変えずに CPU 使用率を約 0.6 コアから約 0.2 コアに削減。上流の自己フィルタ停止時の入力フォールバックも実装。
- **コストマップ／STVL**：障害物処理を STVL に切り替え、運動に応じたボクセル減衰を追加。自車後方の古い障害物や歩行者の残像を素早く消しつつ、LiDAR 死角の低い障害物は保持。
- **シャーシ制御**：4WS シャーシ用 `cmd_vel` → CAN ブリッジ。実運転ログに基づく指令周期・加速度上限の調整、走行モード切り替え、その場旋回・カニ歩き・横方向位置合わせ用の Nav2 コントローラ／ビヘイビアを実装。
- **狭い扉の通過**：計画経路上の狭い扉の検出と 2 段階アプローチ。自作の PGR（経路生成形レギュレータ）ベースの制御器を実機へ移植。
- **自己位置推定の堅牢化**：FAST-LIO ベース localizer のシャドー評価と切り替え、RTC 非搭載 Jetson の起動時時刻ジャンプ対策、ライフサイクルノードの起動順制御。
- **巡回・回収ミッション**：エリア巡回、ターゲットキュー、接近とリカバリのロジック。
- **オペレータ UI**：現場の非技術スタッフが使う PC／スマホ向け Web クライアント（開始・一時停止・停止、エリア、地図作成と切り替え、手動再位置合わせ、非常停止）。

### 依存関係・ビルド・実行

依存関係、ビルド手順、ビルド状況、実行コマンドは英語セクションと同じです。
公開版では、ベンダー SDK（`yhs_can_msgs`）、FASTLIO2_ROS2 の `interface` パッケージ、削除した実装に依存する
`fw_mid_bringup`・`fwmid_loc_adapter`・`spatio_temporal_voxel_layer`・`fw_mid_nav` は **ビルドできません**。
その他の 10 パッケージはクリーンな ROS 2 Humble + Nav2 環境でビルドできることを確認済みです。
実装を削除した Python モジュールは、呼び出すと `NotImplementedError` を送出します。

### デモについて

現場の映像や地図は公開できません。代わりに以下から挙動を確認できます：

- `src/fwmid_web/www/` の Web UI（rosbridge サーバと組み合わせて `index.html` / `mobile_full.html` を開く）
- 各ソースファイル冒頭の設計コメント、`spatio_temporal_voxel_layer/FWMID_CHANGES.md`
- 狭い扉の処理の流れは `door_prealign/README.md`

### 公開していないもの

| 対象 | 理由 |
|---|---|
| `cloud_filter_node.cpp`、STVL `motion_decay.cpp`、`door_prealign/core.py`、`narrow_passage_core_v3.py`、`fwmid_trash` 内の PGR・接近・把持位置合わせ・ピッカー・検出器モジュールの実装 | 中核アルゴリズム（シグネチャと設計コメントは残す） |
| ロボットアーム把持、認識サービス、四足ロボット用パイプライン | チームメンバーの成果物 |
| ベンダーのシャーシ SDK、サードパーティパッケージ | ライセンスの都合（上流から入手可能） |
| 地図、rosbag、ログ、画像、キャリブレーション、モデル重み | 現場データ |

コード中のコメントは主に中国語です（プロジェクトの作業言語のため）。

---

## License

Apache License 2.0 (see `LICENSE`), except:

- `src/spatio_temporal_voxel_layer/` — fork of [SteveMacenski/spatio_temporal_voxel_layer](https://github.com/SteveMacenski/spatio_temporal_voxel_layer), remains under **LGPL-2.1** (see its `LICENSE`).
- `src/fwmid_tf_rotation_shim/` — derived from the Nav2 rotation shim controller (Apache-2.0, original copyright headers kept).
- `src/livox_ros_driver2/` — message definitions from Livox (MIT).
- `src/fwmid_web/www/roslib.min.js` — roslibjs (BSD).

ライセンスは Apache License 2.0 です（上記の例外を除く）。
