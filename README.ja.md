<a name="readme-top"></a>

[EN](README.md) | [JA](README.ja.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

![sobits_sim_worlds：同じワールドをGazebo・Isaac Sim・MuJoCoで表示](img/sim_worlds_overview.jpg)

# SOBITS Sim Worlds

<!--目次-->
<details>
   <summary>目次</summary>
   <ol>
    <li>
      <a href="#概要">概要</a>
    </li>
    <li>
      <a href="#セットアップ">セットアップ</a>
      <ul>
        <li><a href="#環境条件">環境条件</a></li>
        <li><a href="#インストール方法">インストール方法</a></li>
      </ul>
    </li>
    <li>
    <a href="#実行操作方法">実行・操作方法</a>
      <ul>
        <li><a href="#固定worldを起動">固定Worldを起動</a></li>
        <li><a href="#ロボットのbringupから使う">ロボットのbringupから使う</a></li>
        <li><a href="#ランダムworldを起動">ランダムWorldを起動</a></li>
        <li><a href="#gpsrコマンドのタスクを作る">GPSRコマンドのタスクを作る</a></li>
        <li><a href="#ランタイムでランダムworldをリセット">ランタイムでランダムWorldをリセット</a></li>
      </ul>
    </li>
    <li>
    <a href="#新しいworld作成">新しいWorld作成</a>
      <ul>
        <li><a href="#ワールドのレイアウトを書く">ワールドのレイアウトを書く</a></li>
        <li><a href="#ランダム物体を置く">ランダム物体を置く</a></li>
        <li><a href="#ランダム生成launchを使う">ランダム生成launchを使う</a></li>
      </ul>
    </li>
    <li>
    <a href="#worldと家具モデル">Worldと家具モデル</a>
      <ul>
        <li><a href="#対応家具リスト">対応家具リスト</a></li>
        <li><a href="#新しいglb家具モデルの追加">新しいGLB家具モデルの追加</a></li>
      </ul>
    </li>
    <li><a href="#usdisaac-simmjcfmujocoへのエクスポート">USD（Isaac Sim）・MJCF（MuJoCo）へのエクスポート</a>
      <ul>
        <li><a href="#ツールの実行環境">ツールの実行環境</a></li>
      </ul>
    </li>
    <li><a href="#nvidia-simreadyアセット">NVIDIA SimReadyアセット</a></li>
    <li><a href="#toxsamモデル">ToxSamモデル</a></li>
    <li><a href="#isaac-sim">Isaac Sim</a></li>
    <li><a href="#マイルストーン">マイルストーン</a></li>
    <li><a href="#参考文献">参考文献</a></li>
   </ol>
</details>


<!--レポジトリの概要-->
## 概要

SOBITSロボット用のシミュレーションワールドと家具モデル．一度書いたワールドを3つのシミュレータで使う．
ワールドは**シェル**（`worlds/shells/<shell>.world.xacro`：壁・床・ドア・照明・物理設定）と**レイアウト**
（`config/worlds/<world>.yaml`：そこに置く家具．物体はタスクが持つ）の組で，Gazeboモデル（`models/`）から作る
（[ADR 0006](docs/adr/0006-world-layouts.md)）．各シミュレータは起動時にワールドを合成する．Gazebo Harmonicはシェルを展開して
モデルをincludeし，`scripts/export_sim_formats.py`がシェルとモデルをIsaac Sim用のUSDとMuJoCo用のMJCFに変換して，
そこでも同じ方法でレイアウトを組み立てる．上の画像は1つのアリーナを3つのシミュレータで同じカメラ姿勢から描画したもの．

| シミュレータ | 形式 | 出所 |
| --- | --- | --- |
| Gazebo Harmonic | SDF | 起動時にシェルのxacroを展開し，レイアウトのモデルをinclude（`world.launch.py`） |
| Isaac Sim 6.1 | USD | `export/usd/shells/`＋`export/usd/models/`を起動時に合成（`export_sim_formats.py`＋`postprocess_usd.py`） |
| MuJoCo 3.12 | MJCF | `export/mjcf/shells/`＋`export/mjcf/models/`を起動時に合成し，`mujoco_sim_server`（mujoco_ros2_controlの[TeamSOBITSフォーク](https://github.com/TeamSOBITS/mujoco_ros2_control)，ブランチ`main`）が実行．ロボットはそこへ出現させる |

ロボットのbringup（sobit_home，sobit_light，sobit_pro）は共通のlaunch層[sobits_sim_worlds.sim_launch](sobits_sim_worlds/sim_launch.py)を
使うため，シミュレータの切り替えは引数1つで済み，ワールド・スポーン姿勢・センサフラグの名前は変わらない：

```bash
ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=gz     world_model:=rcw2026_arena   # isaac，mujocoも可
```

どのシミュレータのツールも同じ方法でモデルを探す（`sobits_sim_worlds/assets/sdf_models.py`：`model://`とGazebo FuelのURL）．
`models/`と`export/`はgitに含めず，[team-sobits/sobits_sim_assets](https://huggingface.co/datasets/team-sobits/sobits_sim_assets)に置く
（`scripts/download_models.py`，`scripts/download_sim_assets.py`）．各モデルの出所とライセンスは`config/model_assets.yaml`に記載．

> [!IMPORTANT]
> ROSパッケージ名とリポジトリ名を`sobits_gazebo_worlds`から`sobits_sim_worlds`に変更した（USD・MJCFへのエクスポートも行うため．旧GitHub URLはリダイレクトされる）．
> 既存のワークスペースでは再ビルド前に`build/sobits_gazebo_worlds`と`install/sobits_gazebo_worlds`を削除すること（残すと古いパッケージが
> 見つかり続ける）．`source install/setup.bash`で`models/`が`GZ_SIM_RESOURCE_PATH`に追加されるようになった（環境フック）ため，
> 古い`install.sh`が`~/.bashrc`に追加した`GZ_SIM_RESOURCE_PATH`の行は削除すること．

現在は以下の機能に対応している．

- Gazebo（SDF）・Isaac Sim（USD）・MuJoCo（MJCF）で共通のワールドと，3つ全てに使えるロボットごとの`sim_minimal`
- シェルと，固定家具・動く物体を並べたYAMLレイアウトによるワールド（`extends` / `remove`で派生）．起動時に合成
- ワールドごとのxacro引数（`world_args`．例：rcw2026_hriの各席に座る人）
- 固定の家具レイアウトを持つWorldの起動
- カタログの物体（YCB）を家具面に動的物体としてランダム配置
- タスクの`random:`ブロックによるランダム物体（既定は全家具面，または列挙した面）．リセット・起動ごとに引き直す
- 家具モデルの`model.sdf`からの配置面サイズ・高さ推定
- 棚の`plate1` / `plate2` / `plate3`のような複数面指定
- `categories`による物体カテゴリ制限
- `human_count`による`gz_human_sim`人モデルの自動スポーン
- GPSRコマンド用のタスク（RoboCup@Home CommandGenerator + LLMの計画）
- 生成した物体のタスクとしての保存
- ワールドリセットノード（`simulation_interfaces/srv/ResetSimulation`）によるランダム物体のランタイムリセット

> [!TODO]
> GUIで家具を配置したり色を着せ替えたりしながら家具を配置できるようにする予定．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- セットアップ -->
## セットアップ

ここで，本レポジトリのセットアップ方法について説明します．

### 環境条件

まず，以下の環境を整えてから，次のインストール段階に進んでください．

| System  | Version |
| ------------- | ------------- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS | Jazzy |
| Gazebo | Harmonic |

> [!NOTE]
> `Ubuntu`や`ROS`のインストール方法に関しては，[SOBIT Manual](https://github.com/TeamSOBITS/sobits_manual#%E9%96%8B%E7%99%BA%E7%92%B0%E5%A2%83%E3%81%AB%E3%81%A4%E3%81%84%E3%81%A6)に参照してください．

### インストール方法

1. ROSの`src`フォルダに移動します．
   ```sh
   $ cd ~/colcon_ws/src/
   ```
2. 本レポジトリをcloneします．
   ```sh
   $ git clone -b jazzy-devel https://github.com/TeamSOBITS/sobits_sim_worlds.git
   ```
3. レポジトリの中へ移動します．
   ```sh
   $ cd sobits_sim_worlds/
   ```
4. 依存パッケージをインストールします．Gazebo Harmonicを入れ，本レポジトリの隣にgz_human_sim，tmc_wrs_gz，
   aws_small_house_world，sobits_interfaces，sobits_robot_descriptor（`jazzy-devel`），MuJoCoバックエンドの
   [mujoco_ros2_control](https://github.com/TeamSOBITS/mujoco_ros2_control)（TeamSOBITSフォーク，`main`），Isaac Simランナーの
   [urdf2usd_ros](https://github.com/TeamSOBITS/urdf2usd_ros)（`main`）をcloneし（既存のものはそのまま），rosdepを実行します．
   ```sh
   $ bash install.sh
   ```
5. モデルをダウンロードします（`models/`はgitに含まれない．[エクスポート](#usdisaac-simmjcfmujocoへのエクスポート)を参照）．
   ```sh
   $ python3 scripts/download_models.py   # team-sobitsへのアクセスがない場合は--public-only
   ```
6. パッケージをコンパイルします．
   ```sh
   $ cd ~/colcon_ws/
   $ colcon build --symlink-install
   ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- 実行・操作方法 -->
## 実行・操作方法

### 固定Worldを起動

[world.launch.py](launch/world.launch.py)を`world`引数付きで起動する：[config/worlds](config/worlds/)のレイアウト名（例：`rcw2026_arena`），[worlds/](worlds/)のワールドファイル，`wrs`，`small_house`，または絶対パス．レイアウトの合成（シェル＋モデル．レイアウト自身の`closed:`が`closed:=`より優先），xacroの展開，`GZ_SIM_RESOURCE_PATH`の設定（`~/.bashrc`の行は不要）を行い，ros_gz_simの`gzserver`でワールドを実行する．`gzserver`は[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces)を`/gzserver`以下で提供する（spawn，delete，エンティティ状態，一時停止，リセット；`sobits_sim_worlds.sim_control.SceneClient`を参照）．`headless:=true`でなければGUIは`gz sim -g`で接続する．`paused:=true`で起動後に一時停止する（再開は`ros2 run sobits_sim_worlds sim_state.py play`）．

```sh
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcw2026_arena closed:=true
```

`world_args`でWorldに追加の引数を渡せる（空白区切りの`name:=value`）：シェルのxacro引数（`doors`・`door_<name>`）と
レイアウトの`args:`．rcw2026_hriは席ごとに引数を持つ（`person_sofa`・`person_chair_left`・`person_chair_right`・
`person_sofa_leather_left`・`person_sofa_leather_right`）．値は座る人のモデル名，空席は`none`．既定値はレイアウトに記載．

アリーナの2つの入口ドア（`arena_door_upper`，`arena_door_lower`．rcw2026_arenaと，RoboCup Japan Openアリーナのシェルを使う全ワールド）は
ヒンジ付きで，起動時は閉じている．コマンドで開閉でき，ロボットが押しても開く．

```console
$ gz topic -t /model/arena_door_lower/joint/hinge/0/cmd_pos -m gz.msgs.Double -p 'data: 1.5708'   # 0.0で閉じる
$ gz topic -t /model/arena_door_lower/joint/handle_turn/0/cmd_pos -m gz.msgs.Double -p 'data: 0.6'   # レバーハンドルを押し下げる（0.0で戻る．ドアのラッチはない）
$ ros2 run sobits_sim_worlds door_demo.py --open
```

`world_args:="doors:=open"`（またはレイアウトの`doors:`キー）で開いた状態から始められる．`doors:=none`はドアを置かない（開口のまま，`rcw2026_hri`）．

```sh
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcw2026_hri world_args:="person_sofa:=owada_sitting person_chair_right:=none"
```

### ロボットのbringupから使う

SOBITSのロボット（sobit_home，sobit_light，sobit_pro）の`sim_minimal`，`include/<sim>_minimal`，`real_minimal`は[sobits_sim_worlds.sim_launch](sobits_sim_worlds/sim_launch.py)で構成されており，共通の引数はどのロボットでも同じ名前・デフォルトである．

| 引数 | デフォルト | 説明 |
| --- | --- | --- |
| `simulator` | `gz` | `sim_minimal`のみ：`gz`，`isaac`，`mujoco` |
| `robot_name`，`robot_id` | ロボット名，`0` | モデルと名前空間（idが0以外なら`<robot_name>_<robot_id>`） |
| `world_model` | `rcjo2026_arena` | ワールド名または絶対パス．存在しない名前はエラー |
| `world_task` | （空） | 起動後にワールドへ物体をスポーンするタスク（名前，`<package>/<task>`，またはパス） |
| `world_closed` | `false` | 閉じたアリーナ |
| `world_args` | （空） | Gazeboのみ：Worldへの追加xacro引数（`name:=value ...`） |
| `robot_coords_x/y/z/Y` | `-6.0` / `1.5` / ロボット毎 / `0.0` | 出現位置 |
| `headless` | `false` | GazeboをGUIなしで起動（MuJoCoにはGUIがない） |
| `paused` | `false` | Gazeboのみ：gzserver起動後に一時停止 |
| `asset_root`，`robot_mjcf`，`robot_usd`，`spawn_only`，`wait_timeout` | | Isaac / MuJoCoのアセットとランナー |
| `enable_viz` | （空） | `rerun`，`rviz`，`foxglove` |
| `enable_tf_prefix` | ロボット毎 | TFフレームに`<robot_name>/`を付ける |

モジュール・センサの引数も全ロボットで同じ命名である：`enable_mobile_base`，`enable_head`，`enable_<部位>_cam_<color|depth>`，`enable_lidar`，`enable_imu`，`head_cam_type`，`enable_teleop`，`enable_moveit`．各ロボット固有の引数は`<robot>_bringup/launch/include/robot_arguments.py`で宣言する．

### ランダムWorldを起動

[random_world.launch.py](launch/random_world.launch.py)を用いることで，固定家具の上に物体と人をランダム配置したWorldを起動できる．物体は[config/object_catalog.yaml](config/object_catalog.yaml)から選ばれ，[config/model_surfaces.yaml](config/model_surfaces.yaml)の家具面に置かれる．物体は動的（押せる・把持できる）で，静的なのは家具のみ．置き場所はタスクの`random:`ブロックで決まる（[ランダム物体を置く](#ランダム物体を置く)を参照）．launchはこれを一度引き，物体をタスクとして書き出し，そのタスクでワールドを起動する：Gazeboは`world.launch.py world:=<base_world> task:=<そのタスク>`，MuJoCoとIsaac Simは`sim_world.launch.py simulator:=<simulator> world:=<base_world> world_task:=<そのタスク>`．

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py
```

主な引数は以下の通り．

| Argument | Description |
| --- | --- |
| `simulator` | `gz`（既定），`mujoco`（mujoco_sim_server），`isaac`（ホストで先に起動したIsaac Simランナー） |
| `base_world` | 物体を追加するワールドレイアウト（`config/worlds`の名前）．既定はタスクのワールド，なければ`rcjo2025_arena` |
| `task` | 物体を置く`random:`ブロックを持つタスク（名前，`<package>/<task>`，またはパス）．既定は`<base_world>_random`（あれば），なければワールドの全家具面 |
| `seed` | ランダムシード（同じシードなら同じ物体．起動時と毎回のリセットで有効）．空ならタスクのもの |
| `object_count` | ランダム配置する物体数（起動時と毎回のリセットで有効）．空ならタスクの`count` |
| `human_count` | 空いた床に置く人の数．Gazeboはgz_human_sim，MuJoCoとIsaac Simは起動タスクの静的モデル（起動中のシミュレータに接続するときは置かない） |
| `human_model` | Gazebo：gz_human_simのプリセット（既定`person_standing`）．MuJoCo / Isaac Sim：エクスポート済みモデル（既定`owada_standing`） |
| `save_task` | 起動時に引いた物体をタスクとして保存するかどうか |
| `attach` | `true`ならシミュレータを起動せず，起動中のもの（`simulator`，例：ロボットのbringupのワールド）に対してワールドリセットノードだけを起動する |
| `spawn_on_start` | `attach:=true`のとき，起動時に一度リセットしてランダム物体を置く |
| `headless` | Gazebo：GUIなし |
| `asset_root` | MuJoCo / Isaac Sim：`mjcf/`と`usd/`を含むディレクトリ（空なら`export/`） |
| `output_task_name` | 保存するタスク名：`config/tasks/<name>.yaml` |

例:

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py \
    object_count:=15 \
    human_count:=3 \
    seed:=42
```

生成した物体を保存する例:

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py \
    save_task:=true \
    output_task_name:=rcjo2025_version_1
```

この場合，`config/tasks/rcjo2025_version_1.yaml`に保存される．ベースワールド用のタスクで，各物体は家具の面の上に
立つ（`on_surface`）ので家具に追従する．ワールドとタスクは別ファイルのままで，Gazebo・Isaac Sim・MuJoCoで一緒に起動する．

```sh
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcjo2025_arena task:=rcjo2025_version_1
```

`scripts/generate_random_task.py --world <world> [--task <task>] --object-count 10 --seed 3 --output <file>.yaml`は，
何も起動せずに同じタスクを書き出す．

### GPSRコマンドのタスクを作る

[scripts/generate_gpsr_task.py](scripts/generate_gpsr_task.py)は，GPSRコマンドがベースワールドに必要とするタスクを書き出す．

1. コマンドは[RoboCup@Home CommandGenerator](https://github.com/RoboCupAtHome/CommandGenerator)
   （`pip install --no-deps git+https://github.com/RoboCupAtHome/CommandGenerator`）で生成する．ベースワールドの部屋・家具と，
   `config/object_catalog.yaml`の物体・カテゴリを与える．`--command "..."`で自分の文を渡すこともできる．
2. タスク開始時に存在すべき物体と人をLLMに尋ねる．モデルは問わず，`--llm`と`--llm-model`で指定する．
   `ChatLlmRecognition`アクションサーバ（`groq_ros`の`groq_action`，`ollama_ros`の`ollama_action`など．`--llm`を
   省略すると起動中のサーバを使う），またはOpenAI互換エンドポイントのURL（Ollamaなら
   `http://localhost:11434/v1/chat/completions`．llama.cpp・vLLM・Groq・OpenAIも可．APIキーは`$LLM_API_KEY`から読む）．
   `--plan <file>.json`で回答をファイルから読み，`--print-prompt`で質問文を表示する．
3. 回答をWorldと照合し，物体を指定の家具の面の上に（動的に，`on_surface`），人をその部屋の空いた床に
   （ワールド座標の`static: true`モデルとして）置き，`world: <ベースワールド>`のタスク`config/tasks/<name>.yaml`
   （または`--output`）として書き出す．

```sh
$ python3 scripts/generate_gpsr_task.py --base-world rcjo2025_arena --name gpsr_1 --category objects \
    --llm ollama_action --llm-model qwen3:14b
command: Locate a kitchen item in the living room then take it and bring it to Charlie in the study room
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcjo2025_arena task:=gpsr_1
```

人は静的モデル（`--person-model`）として置かれる（ワールドリセットではGazeboで静的にスポーンし，Isaac SimとMuJoCoでは
アセットのまま）．follow系タスクでは，代わりに
`ros2 launch gz_human_sim spawn_human.launch.py enable_teleop:=true`で操作できる人をスポーンする．

### ランタイムでランダムWorldをリセット

`random_world.launch.py`は，ランダムタスクのワールドリセットノード`world_reset_node.py`
（[randomization/world_reset_node.py](sobits_sim_worlds/randomization/world_reset_node.py)）を起動する．
このノードは`/world_reset_node/reset_simulation`（`simulation_interfaces/srv/ResetSimulation`）を提供し，
シミュレータやロボットを再起動せずにランダムレイアウトを変えられる：

| `scope` | リセットノードの動作 |
| --- | --- |
| `0`（`SCOPE_DEFAULT`）・`2`（`SCOPE_STATE`）・`255`（`SCOPE_ALL`） | タスクのランダム物体を，シミュレータ上の家具の位置に新しく引き直して置く（リセット姿勢が設定されていれば先にロボットをその姿勢にする） |
| `4`（`SCOPE_SPAWNED`） | タスクの物体を削除する |
| `1`（`SCOPE_TIME`）のみ | `RESULT_FEATURE_UNSUPPORTED` |

応答は`RESULT_OK`または`RESULT_OPERATION_FAILED`で，行った内容を`error_message`に入れる．置いた・削除したモデルの名前は
ノードがログに出す．

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py base_world:=rcjo2025_arena object_count:=8
$ ros2 service call /world_reset_node/reset_simulation simulation_interfaces/srv/ResetSimulation "{scope: 2}"  # 新しい物体
$ ros2 service call /world_reset_node/reset_simulation simulation_interfaces/srv/ResetSimulation "{scope: 4}"  # 全て削除
```

動くのはタスクの物体だけで，ロボット本体や固定家具，ベースWorldはそのまま残る．launchの`object_count`と`seed`は
毎回のリセットでも有効である（ノードがリセットするタスクに書き込まれる）．`seed`があれば毎回同じ物体になる．

同じノードはGazebo・Isaac Sim・MuJoCoで任意のタスクをリセットする：`ros2 run sobits_sim_worlds world_reset_node.py
--ros-args -p world_reset.task:=<task> -p use_sim_time:=true`．パラメータは`world_reset.task`（タスク名，
`<package>/<task>`，またはパス），`world_reset.backend`（既定は`auto`：サービスが立っているシミュレータ．または`gz`・`isaac`・`mujoco`），
`world_reset.asset_root`，`world_reset.settle_s`，
`world_reset.max_placement_tries`と，任意のロボット部分（`world_reset.reset_pose.*`・`world_reset.straighten_wheels.*`：
物体を置く前にロボットの関節をリセット姿勢にする．VLAの各段ではsobits_vla_commonの`config/world_reset_<robot>.yaml`が
設定する）である．

> [!IMPORTANT]
> ロボットのbringup（`ros2 launch sobit_home_bringup sim_minimal.launch.py simulator:=gz|mujoco|isaac`）も`ros2 launch sobits_sim_worlds random_world.launch.py`もワールドを起動するため，同じシミュレーションに対して両方を起動しないこと．bringupのワールドにランダム物体を加えるには`attach:=true`を使う（下記）．

> [!NOTE]
> ロボットのbringupのワールドは，リセットノードの使うsimulation_interfacesのサービスを既に提供している（Gazeboの`gzserver`，MuJoCoの`mujoco_sim_server`，Isaac Simのランナー）．そこでは`random_world.launch.py simulator:=<gz|mujoco|isaac> attach:=true spawn_on_start:=true`で，起動中のワールドにリセットノード（とそのランダム物体）だけを追加できる．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- 新しいWorld作成 -->
## 新しいWorld作成

新しいWorldの作り方．

### ワールドのレイアウトを書く

家具はレイアウト`config/worlds/<world>.yaml`，建物はシェル`worlds/shells/<shell>.world.xacro`（壁・床・ドア・照明・
物理設定，および`closed`の天井などxacro引数に依存する部分）に書く．既存の建物での新しい配置はYAMLファイル1つで済む．

```yaml
shell: rcw2026_arena_infra    # worlds/shells/rcw2026_arena_infra.world.xacro
closed: false                 # 任意：シェルのclosed引数を固定（無ければlaunchのclosed:= / world_closed）
doors: {upper: closed}        # 任意：全ドアまたはドアごとにopen / closed / none（ドア無し）（無ければシェルの既定）
args: {guest: none}           # 任意：下のuriの${guest}の既定値（world_args:="guest:=..."で上書き）
static:                       # 家具：ワールド読込時から存在し，動かない
  bedroom_bed: {uri: model://rcw26_bed, pose: {x: 1.174, y: 0.644, z: 0.0, yaw: 0.0}}
articulated:                  # 可動部（扉，トレイ）のある家具：静的にはせず，モデル自身がワールドに固定する
  washing_machine: {uri: model://washing_machine, pose: {x: 1.375, y: -3.62, z: 0.0, yaw: 1.5708}}
```

Worldが持つのは家具だけである．`static`の家具は動かない．`articulated`の家具は関節が動き（洗濯機の扉とトレイ），モデル自身が
本体をワールドに固定する（`world`からのfixed joint）．静的モデルは関節も固まるためである．`dynamic:`キーは受け付けない．
かご・クッション・バッグのような置き物は物体であり，そのWorldの`<world>_objects`タスクに書く．
ロボットが扱う物体はタスク（`config/tasks/<task>.yaml`．物体ごとに`uri`と`pose`）に属し，
ワールドリセットがスポーンする．launchでタスクを指定すると，最初から物体を置いて起動する：

```console
$ ros2 launch sobits_sim_worlds world.launch.py world:=precomp2025_arena task:=precomp2025_arena_objects
$ ros2 launch sobit_home_bringup sim_minimal.launch.py world_model:=rcw2026_arena world_task:=sobits_vla_common/sobit_home_can_on_table
```

タスク（`config/tasks/`の名前，他パッケージの`config/tasks/`なら`<package>/<task>`，またはパス）は，その物体を
その姿勢で追加する（Gazebo・Isaac Sim・MuJoCo共通）．ワールドファイルは家具だけのままで，シミュレータの起動後に
`scripts/world_task.py`がタスクの物体をスポーンする（スポーンされたエンティティなので，リセットで他と同様に移動・削除される）．
ワールドの家具と同じ名前のタスクモデルは，その家具を置き換え（家具は先に削除する），`static: true`でなければ可動になる．
ロボットが押すゴミ箱のように，タスクはこうして家具を可動にでき，別のワールドは要らない．タスクファイルは一つのタスクで，トップレベルのキーは`world`・
`models`・`pool`・`pool_count`・`random`・`reference`である．`presets:`を持つファイルはエラーになる（タスクごとに
一つのファイルに分ける）．`precomp2025_arena_objects`・`rcjo2025_arena_objects`・`doing_laundry_objects`は，
これらのワールドが以前自分で置いていた物体である．

タスクの物体は，ワールド座標の代わりに家具の面の上に置ける．その場合`pose`と`randomize`の範囲は面の中心から測り
（`config/model_surfaces.yaml`．x / yは家具の軸方向，zは面からの高さ），物体は家具に追従する．リセットはその時点の
家具の位置を読む．

```yaml
apple:
  uri: "model://ycb_013_apple"
  on_surface: {model: long_table, surface: top}   # ワールドの家具．surfaceの既定はtop
  pose: {x: 0.3, y: 0.0, z: 0.01}
  randomize: {x: [-0.05, 0.05], y: [-0.05, 0.05]}
```

`on_surface`のないモデルはワールド座標の姿勢のままである．（キーを`on`にしないのは，YAMLが`on`を`true`と読むため．）

派生は別のレイアウトから始める：`extends: rcw2026_arena`，`remove: [bed_cushion]`．書いたモデルは親の同名モデルを置き換えるか
追加される．uriは`model://<name>`（モデルフォルダ，または`config/model_assets.yaml`に登録した名前で指すGazebo Fuelのモデル．`model://fuel_fridge`はそこで`fuel://OpenRobotics/Fridge`を指し，Gazeboがダウンロードする）・`simready://`・`toxsam://`・`real2sim://<name>`（AIRoA yubi-real2simの`cup`・`plate`・`room`．初回使用時に
`scripts/import_real2sim.py`が`$SOBITS_REAL2SIM_ASSETS`から作り，再配布はしない）・`primitive://<name>`（`config/primitive_models.yaml`の
箱・円柱・球．初回使用時に各シミュレータ用に書き出し，アップロードしない）で，（`args`経由で）`none`になるものは
置かない．姿勢はx / y / z［m］とroll / pitch / yaw［rad］．

全レイアウトが4つの共有シェルのどれかを使う．どのシェルも同じgz-simシステム・4 ms物理・太陽光・床
（`worlds/include/world_common.xacro`）を読み込み，合成したワールドはレイアウトの名前になる．

| シェル | 建物 | `closed:=true` | ドア（既定） |
|---|---|---|---|
| `rcjo2025_arena_infra` | RoboCup Japan Open 2025アリーナ，10 x 8.1 m，4部屋（壁0.8 m） | 壁2.5 m・天井・照明 | `upper`・`lower`（closed，ヒンジ付き） |
| `rcw2026_arena_infra` | RoboCup@Home 2026アリーナ，9 x 9 m（壁1.25 m） | 壁2.5 m・天井・照明 | `upper`・`lower`（closed，ヒンジ付き） |
| `empty_infra` | 床のみ（`empty`・`restaurant`） | なし | なし |
| `real2sim_infra` | 壁も照明もない床（`cup_floor`）．real2simの実行時のMuJoCoソルバ・描画設定を持つ | なし | なし |

別パッケージも自分のレイアウトを持てる：`ament_index_register_resource(sobits_sim_worlds_layouts CONTENT "config/worlds")`
でフォルダを登録すると，ワールド名はまずこのパッケージ，次にそこで探される（sobits_vla_commonは非公開のデータ収集用
レイアウトをこうして持つ）．

確認は`ros2 launch sobits_sim_worlds world.launch.py world:=<world>`（Gazebo）．Isaac SimとMuJoCoでは，シェルとモデルを一度
エクスポートする（`export_sim_formats.py --worlds <world>`）．以後レイアウトを編集しても再エクスポートは不要で，launchが合成し直す．

### ランダム物体を置く

ランダム物体はワールドではなくタスクのものである：`config/tasks/<task>.yaml`に`random:`ブロックを書く．
`config/tasks/<world>_random.yaml`はpnp_challenge・rcjo2025_arena・precomp2025_arenaのランダム物体を持ち（以前レイアウトが
`placement_areas`として列挙していた面），`random_world.launch.py`は既定でこれを使う．

例:

```yaml
world: rcjo2025_arena
models: {...}                  # 任意：他のタスクと同じ固定モデル（ランダム物体はこれを避ける）
random:
  count: 15                    # 整数，または毎回引く[lo, hi]
  seed: 3                      # 任意：毎回同じ物体
  categories: [food, fruits]   # 任意：全ての面に共通のconfig/object_catalog.yamlのカテゴリ
  surfaces:                    # 任意．既定はワールドの全家具面
    - {model: "living_room#long_table", edge_margin: 0.08, categories: [food, snacks], weight: 2.0}
    - {model: "study_room#shelf", surface: plate1}
```

`random:`のキーは以下の通り．

| Key | Description |
| --- | --- |
| `count` | 物体数，または毎回引く`[lo, hi]`（既定15） |
| `seed` | 毎回同じ物体にするシード（既定は毎回別の物体） |
| `prefix` | エンティティ名`<prefix>_01`，`<prefix>_02`，...（既定`random`） |
| `categories` | 許可する`config/object_catalog.yaml`のカテゴリ．未指定時は全カテゴリ |
| `edge_margin` | 面の端から除外する安全マージン[m]（既定0.05） |
| `gap` | 物体間に半径に加えて空ける隙間[m]（既定0.01） |
| `max_height` | `surfaces`がないとき，床からこれより高い面[m]を除く（既定1.6） |
| `surfaces` | 使う面（下記）．既定はワールドの全モデルの全ての面 |

`surfaces`の各要素は`model`（ワールドレイアウトのモデル），`surface`（`config/model_surfaces.yaml`にあるそのモデルの面．
既定は`top`，なければ最も高い面），`edge_margin`・`gap`・`categories`（ブロックの値を上書き），`weight`（物体がそこに
置かれる相対的な確率．既定1），`max_objects`を持つ．`surfaces`がないとき，`config/model_surfaces.yaml`で
`objects: false`の印があるモデル（椅子・ソファ・ベッド・ゴミ箱）は除かれる．タスクが`surfaces`で名指しすれば使われる．
未知のキーやカテゴリ，ワールドにないモデル，モデルにない面はエラーになる．

ブロックは，それぞれ面の上に立つ（`on_surface`，面の中心からの姿勢）物体に展開される．launchがタスクを指定したとき
（`world.launch.py task:=`）に一度，ワールドリセットのたびにもう一度引く（`SceneResetter`：リセットごとに別の物体，
`seed`があれば同じ物体．前回のランダム物体は削除または移動し，シミュレータ上の今の家具の位置に置く）．

置ける場所と置ける物体は2つのファイルで定義し，ランダム物体とGPSRタスクで共有する．

- **[config/model_surfaces.yaml](config/model_surfaces.yaml)**：家具モデルごとの面を，モデル座標系の長方形
  （`center`・`size`・`z`，棚板の上の`clearance`）で持つ．`objects: false`は，タスクが名指ししたときだけランダム物体を
  置くモデルの印（手で書く．再スキャンでも残る）．Worldはモデルを置くだけなので，家具を動かしても回しても
  面は追従する．`python3 scripts/measure_models.py surfaces <model> --write`がモデルのコリジョンから
  （平らで上向きの空いた長方形で，ビジュアルでも平らなものを）見つける（`trimesh`，DAEメッシュには`pycollada`が必要）．
  手書きのエントリはなく，面のないモデル（人・植物・TV）は`surfaces: {}`になる．
- **[config/object_catalog.yaml](config/object_catalog.yaml)**：置ける物体の一覧（YCBセットのほか，`model://`・`fuel://`・
  `primitive://`・`simready://`・`toxsam://`の物体も1行ずつ追加できる）．`category`（手で書く．名前から
  推測しない．RoboCup@Homeの物体クラスdrinks・toys・fruits・snacks・dishes・food・cleaning_supplies・fabricsとtools），`radius`，バウンディングボックス`size`を持つ．
  `python3 scripts/measure_models.py objects --write`がradiusとsizeを測り，新しい`ycb_*`モデルをカテゴリ`TODO`で追加する．

2つの物体は，中心間の距離が`radius + radius + gap`以上のとき重ならないとみなす．ワールドリセット
（`SceneResetter`，タスクのモデルの`radius`）と同じ規則である（`sobits_sim_worlds/randomization/clearance.py`）．
タスクのモデルは`radius`を省略でき，その場合はuriのカタログの値を使う（カタログにない物体は0）．
物体は面の内側に収まり，バウンディングボックスが収まる面にのみ，棚板には高さに足りるclearanceがある場合のみ置かれる．
`scripts/check_model_assets.py`は，カテゴリのない物体，カタログにない`ycb_*`モデル，`model_surfaces.yaml`にない
レイアウトの静的モデル，誤った`random:`ブロックや，ワールドにないモデル・モデルにない面を（`on_surface`・`surfaces`で）
指すタスクをエラーにする．

### ランダム生成launchを使う

ベースワールドを指定して起動する．`<world>_random`タスクがあればそれを，`task:=`で別のタスクを使い，どちらもなければ
ワールドの家具の既定の全ての面を使う．

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py \
    base_world:=rcjo2025_arena \
    object_count:=20 \
    human_count:=2
```

人モデルは壁の内側の空いた床から自動サンプリングされ，家具と重ならないように配置される．
GPSRタスクの人モデルも，同様に対象の部屋の周辺で衝突回避しながら配置される．


<!-- Worldと家具モデル -->
## Worldと家具モデル

シェルは[worlds/shells/](worlds/shells/)，レイアウトは[config/worlds/](config/worlds/)，家具モデルは
[models/](models/)に格納されている．レイアウトは直接（固定家具）起動することも，ランダム配置launchのベースWorldとして
渡すこともできる．[worlds/](worlds/)にはシェルとその共通マクロだけを置く（保存したランダム物体はタスクになる）．モデルは2系統に分かれる．

- **レガシー/共有モデル**（接頭辞なし）：`dining_table`・`shelf`・`kachaka_shelf`など，
  および`tmc_wrs_gz_worlds`の`wrc_long_table`・`wrc_tall_table`．従来のアリーナやランダム配置システムで使用．
- **実物家具GLBモデル**（`rcw26_*`）：実寸にスケールした埋め込みテクスチャのGLBメッシュ．
  下記参照．

### 対応家具リスト

レイアウトが置く家具モデルはすべて[config/model_surfaces.yaml](config/model_surfaces.yaml)に，物体を置ける面とともに載っている．例:

- `wrc_long_table`・`wrc_tall_table`・`dining_table`・`rcw26_laundry_desk`・`rcw26_side_table`：`top`
- `shelf`：`plate1`・`plate2`・`plate3`・`top`
- `book_shelf`：`slit1`〜`slit3`（中央の板の裏側は`slit1_2`〜`slit3_2`）・`top`
- `rcw26_shelf`：`level1`〜`level6`・`top`
- `kachaka_shelf`：`level1`・`level2`・`top`

補足:

- 人・植物・ゴミ箱・TVは面なし（`surfaces: {}`）になる．椅子・ソファ・ベッドは座面やマットレスを持つ
- `aws_small_house_world`のソファ・ベッド（`aws_robomaker_residential_SofaB_01`，`aws_robomaker_residential_Bed_01`）や`kachaka_shelf`のような一部mesh家具は，人スポーン用に保守的なfootprintを内部で使用している

### 新しいGLB家具モデルの追加

元のGLBは`real_furniture/`（gitトラック外）にある．追加するには:

1. **Gazebo（ogre2）で描画されるようGLBを修正する．** 元のGLBは3つの問題を抱えており，
   すべて修正が必要（`trimesh`はジオメトリを立方体にリスケールするので使わず，`pygltflib`で
   インプレース編集する）:
   - 頂点**`NORMAL`**を追加 — 法線がないとライティングされず**黒**く表示される．
   - **`metallicFactor = 0`**に設定 — 完全金属＋環境マップなしでは**黒**く表示される．
   - テクスチャ**サンプラー**を追加（`baseColorFactor` / `emissiveFactor` / `alphaMode`を
     除去し`doubleSided=true`に）— サンプラーがないとテクスチャがバインドされず**白**く
     表示される．
2. `models/rcw26_<name>/`として`model.config`・`model.sdf`・`meshes/<name>.glb`で
   パッケージ化する．GLBは**Y-up**かつ単位正規化されているため，`model.sdf`で
   `roll=1.5708`（Y-up→Z-up）と一様な`<scale> = 目標高さ / GLBのY方向寸法`を適用し，
   コリジョン/ビジュアルを`高さ/2`だけ持ち上げて床に接地させる．
3. レイアウトに`uri: model://rcw26_<name>`で置く．

> [!NOTE]
> 床は全シミュレータ共通で，`worlds/include/world_common.xacro`が定義する．ロボットと物体は1枚のコリジョン平面
> （`ground_plane`，見えない）が支える．床の見た目は各シェルが持ち，ビジュアルのみでコリジョンも摩擦も持たない．
> アリーナのシェルは`<xacro:wood_floor/>`（`worlds/include/wood_floor.xacro`）（`floor_plane_*`タイル）を呼び，`empty_infra`は床を表示しない．
> 床の摩擦はそこだけで設定する（`floor_mu`・`floor_mu2`：1.0，全シミュレータ共通）．床との接触の摩擦は，どの
> シミュレータでも床と相手の面の小さい方になる（Gazeboはもともとこの規則，Isaac Simは床のマテリアルの結合モード
> `min`，MuJoCoは接触の優先度：床1，床より摩擦の小さいコライダ2）．両コンバータとも摩擦の上限は1.0．摩擦を持たない
> コライダはどのシミュレータでも1.0になる（Isaac Simはランナーが物理シーンに既定マテリアルを付ける）．
> 床のメッシュやタイルにコリジョンを付けないこと．タイルのマテリアルには`<diffuse>`項が必要である
> （素の`<plane>`＋`albedo_map`は黒く表示される）．

> [!NOTE]
> 空の色も1つの値である．`world_common.xacro`の`sky`（`0.3 0.55 0.85`，澄んだ青）がSDFの`<scene><background>`になり，
> Gazeboは背景として描画し，エクスポートがMuJoCo（単色のskybox）とIsaac Sim（空のドームライトの色）に写す．
> 照明は各シェルが持つ：`<xacro:sun/>`（`worlds/include/sun.xacro`）と，closedのアリーナの天井ライト．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- マイルストーン -->
## USD（Isaac Sim）・MJCF（MuJoCo）へのエクスポート

[scripts/export_sim_formats.py](scripts/export_sim_formats.py)は各レイアウトのシェル
（`closed:=false|true`）をSDFに展開し，本パッケージの`models/`，`tmc_wrs_gz_worlds/models`，
`gz_human_sim/models`をリソースパスとして，シェルとレイアウトが置く全モデルに`sdf2usd`（[gz-usd](https://github.com/TeamSOBITS/gz-usd/tree/feat/sobits-export)，ブランチ`feat/sobits-export`）と
`sdf2mjcf`（[gz-mujoco](https://github.com/TeamSOBITS/gz-mujoco)）を実行して，ワールドを合成する．レイアウトが置くFuelモデルはFuelキャッシュから`fuel_<name>`として変換する（`config/model_assets.yaml`に
`source: fuel`と`uri`で登録）．失敗しても処理は継続し，最後にサマリ表を表示する．失敗があれば終了コードは非ゼロ．

```bash
USD_PATH=/opt/openusd-25.05 SDF2USD_BIN=<path>/gz-usd/build-2505/bin/sdf2usd \
SDF2MJCF_BIN=~/venvs/sdf2mjcf/bin/sdf2mjcf \
python3 scripts/export_sim_formats.py --closed both --models --out export
```

変換器のバイナリがそのリポジトリの最新ソースコミットより古いと警告を出す．古いgz-usdビルドは物理マテリアルを
摩擦1・反発係数1で書き出す（Isaac Simで物体が跳ね続ける）．現行版はSDFのODE `mu`（上限0.5）と`<bounce>`を使う．

`--dry-run`ではxacro展開と変換コマンドの表示のみ行う（詳細は`--help`）．対象は次で絞れる．

```bash
... export_sim_formats.py --formats usd                   # USDのみ（--formats mjcfも可）
... export_sim_formats.py --worlds rcw2026_arena          # 1つのWorldのみ
... export_sim_formats.py --no-worlds --models rcw26_shelf rcw26_door   # 2モデルのみ
```

`--models`のみ指定で全モデル．存在しない名前はエラー．
変換は並列実行（`--jobs N`，既定は最大4）．ただしワールドのUSDは全て共有の`usd/materials/`に書き込むため，1つずつ実行する．

```
export/layouts/<world>.yaml                 ワールドのレイアウト（extendsを解決した平坦な形）
export/sdf/shells/<shell>[_closed].sdf      展開済みシェルSDF
export/usd/shells/<shell>[_closed].usda     （+ shells/materials/ テクスチャ）
export/mjcf/shells/<shell>[_closed]/<shell>[_closed].xml   （+ assets/）
export/usd/models/<m>/<m>.usda, export/mjcf/models/<m>/<m>.xml   （レイアウトが置くモデルと--models）
export/sdf/<world>[_closed].sdf             合成したワールド（worldgen/compose.py．launchも合成する）
export/usd/<world>[_closed].usda
export/mjcf/<world>[_closed]/<world>.xml
```

このレイアウト（とデータセットID）は`sobits_sim_worlds/assets/layout.py`（標準ライブラリのみ）に一元化されており，export・import・
publish・downloadの各スクリプトが共有する．

変換後，`pxr`が使える環境では`scripts/postprocess_usd.py`が今回書き出したUSDに自動適用される（`import_robot_assets.py`も
取り込んだロボットに適用する．使えない場合はIsaacLab venvで手動実行）．全articulation root（ドア）に`physxArticulation:sleepThreshold = 0`を書き込む．PhysX 110.3／Isaac Sim 6.1は
tensor APIのview（ros2_control，IMU，Isaac Lab）がある状態でarticulationがスリープするとGPUソルバが停止する
（`urdf2usd_ros/docs/isaac_gpu_articulation_sleep_stall.md`）．未設定のrootは`validate_usd.py`が失敗にする．

検証は`scripts/validate_usd.py export/usd`（IsaacLab venv．pxr，任意でNewton読込）と
`scripts/validate_mjcf.py export/mjcf`（MuJoCo読込・ステップ実行・レンダリング）で行う．

**アセットの共有** `export/`はgit管理外（`.gitignore`）．再生成せず公開済みアセットをダウンロードして使い，
再生成後は再度公開する．

```bash
python3 scripts/download_sim_assets.py --formats usd --worlds rcw2026_arena --models rcw26_shelf
python3 scripts/publish_sim_assets.py --tag v1      # HF_TOKENまたは`hf auth login`が必要．--dry-runで一覧のみ
```

どちらも既定のデータセットは`team-sobits/sobits_sim_assets`（`--repo-id`）．ワールドはレイアウト（ADR 0006）で，公開されるのは
git管理下の各レイアウト（`export/layouts/<world>.yaml`）とそのシェル・置かれるモデル，`config/model_assets.yaml`でpublicの
モデル，`export/robots/<robot>.json`のあるロボットのみ（合成済みワールド，バックアップ，`scene_*.xml`は対象外）．
データセットにまだ無いファイルはNEWと表示され，`--allow-new`が必要．`--prune`はエクスポートしなくなったファイルを
データセットから削除する．ダウンロードはレイアウト，次にそのシェルとモデルを取得し，`export/`（上記のパス）にワールドを合成する．
`rcw2026_hri`と`restaurant`は公開しない（`UNPUBLISHED_WORLDS`）．
公開時はデータセットカード[docs/hf_dataset_card.md](docs/hf_dataset_card.md)を
`export/README.md`にコピーし，
`export/MANIFEST.json`（日付・gitのSHA・実行コマンド・個数・サイズ）を書き出し，`_renders/`とログは除外する．
ダウンロードは`--formats usd,mjcf,sdf`，`--worlds`，`--models`で絞り込め，`--revision`（ブランチ/タグ）と
`--force`も指定できる．公開リポジトリならトークン不要．
データ収集用ワールド（`rcjo2026_data_collection`．`sobits_sim_worlds/assets/layout.py`の
`PRIVATE_WORLDS`）は非公開データセット専用で，`publish_sim_assets.py --private-worlds`がそのレイアウト・シェル・非公開モデルを
`team-sobits/sobits_sim_assets_private`にアップロードする．

**モデル**　モデルフォルダ（`models/<model>/`：SDF・config・メッシュ・テクスチャ）はgitに置かず
Hugging Faceに置く．`config/model_assets.yaml`に従い，公開モデルは`team-sobits/sobits_sim_assets`，
非公開モデル（人物スキャン，ライセンス不明のもの）は`team-sobits/sobits_sim_assets_private`に入る．
Worldとそのxacroマクロ（`worlds/include/`）はgitに残す．clone後，`colcon build`の前に実行する．

```bash
python3 scripts/download_models.py          # 非公開モデルはteam-sobitsへのアクセスが必要（hf auth login）
python3 scripts/download_models.py --public-only   # team-sobitsへのアクセスがない場合
```

アクセスがない場合，非公開モデルは警告を出してスキップされる（終了ステータス0）．それらを含むのは`rcw2026_hri`と
`restaurant`のみで，Gazeboは欠けた人物・椅子なしでこれらのワールドを読み込む．

モデルを追加・変更したら`config/model_assets.yaml`の項目（source・author・license・第三者モデルは
url/title・visibility）を追加・更新し，`python3 scripts/check_model_assets.py --publishable`で確認してから
`python3 scripts/publish_models.py`を実行する（先に`--dry-run`）．各リポジトリには
マニフェストから生成した`models_attribution.md`が置かれる．

**ロボットアセット** データセットにはロボットごとのアセットも含まれる．ロボット記述リポジトリから
[urdf2usd_ros](https://github.com/TeamSOBITS/urdf2usd_ros)（USD）と`scripts/usd2mjcf.py`（MJCF）で生成したものを，
`import_robot_assets.py`が`export/usd/robots/<robot>/`（USDの`ROS2_Control`グラフが読む`<robot>_ros2_control.yaml`を含む）・`export/mjcf/robots/<robot>/`にコピーし，
`export/robots/<robot>.json`（記述リポジトリのcommit，descriptorのsha256，urdf2usd_rosのcommit，Isaac Simバージョン，日付）を書き出す．
公開時は`MANIFEST.json`の`robots`に追加され，`--robots`で公開・ダウンロードを絞り込める．

```bash
python3 scripts/import_robot_assets.py --robot sobit_home     # urdf2usd_ros/output -> export/ + robots/<robot>.json
python3 scripts/publish_sim_assets.py --dry-run --robots sobit_home --formats usd,mjcf
python3 scripts/download_sim_assets.py --formats usd,mjcf --robots sobit_home
```

**既知の制限**
- MuJoCo：衝突メッシュはCoACDで凸分解される（既定．`--no-convex-decomposition`で単一凸包，`--coacd-threshold F`で調整）．各凸包は最大64頂点
  （`--max-hull-vertices N`，0で無制限．頂点の多い凸包にはMuJoCoで物体が沈み込む）．プラグインは
  破棄されるためドア（`JointPositionController`）は駆動されない．テクスチャは拡散色のみ．
- Isaac Sim：Gazebo相当の明るさにするためライトを×1000／×30000にスケールする．
  metalness 0.5は未設定として扱う．

**慣性の警告** 変換前に，`<mass>`があるのに`<inertia>`がない非静的リンクごとに
`WARNING: <model> link <link>: mass without <inertia>; identity tensor assumed`を表示する
（sdformatは各軸1 kg m^2の単位テンソルを使うため，Gazebo・Isaac・MuJoCoいずれでも非現実的な
挙動になる）．`<inertial>`自体がないリンクにも同様に警告する．`scripts/check_model_assets.py`は
`models/`のそのようなリンク（と物理的にありえない慣性）をエラーにし，慣性や重心が衝突形状から大きく
外れる場合は警告する（静的モデルとworldに固定されたリンクは対象外）．対処は
`scripts/fix_model_inertia.py <model>... --backup <models/外のディレクトリ>`で，リンクの質量で
衝突形状から求めた重心と慣性を`model.sdf`に書く（または`--static`）．その後
`config/model_assets.yaml`の`changes`に記録して再公開する．メッシュの衝突形状は`trimesh`
（`.dae`は`pycollada`）で読む（例：SimReady venv）．

### ツールの実行環境

エクスポート用ツールはワールドの実行には不要で，4つのPython環境と2つの変換器を使い分ける．pipパッケージは
[requirements-tools.txt](requirements-tools.txt)にまとめてある．

| 環境 | スクリプト | 必要なもの |
| ------------- | ------------- | ------------- |
| ROSのpython | `export_sim_formats.py`，`download_sim_assets.py`，`publish_sim_assets.py` | ROS Jazzy + `xacro`．download/publishには`huggingface_hub` |
| IsaacLab venv | `postprocess_usd.py`，`validate_usd.py`，`import_robot_assets.py`（およびurdf2usd_rosのIsaacランナー） | `pxr`（Isaac Sim 6.1）．任意で`newton`，`warp-lang` |
| MuJoCoを入れた任意のvenv | `validate_mjcf.py` | `mujoco`，`numpy`，`imageio` |
| 変換器 | `export_sim_formats.py` | `sdf2usd`（gz-usd，`SDF2USD_BIN`），`sdf2mjcf`（CoACD付きgz-mujoco，`SDF2MJCF_BIN`） |
| SimReady venv | `import_simready.py`（初回使用時に`SceneClient` / MuJoCoのワールド合成からも実行），`import_toxsam.py`（`toxsam://`の初回使用時にも実行．`trimesh`，`coacd`も必要．`SOBITS_TOXSAM_PYTHON`，変換器`sdf2usd` / `sdf2mjcf`） | `usd-core`，`numpy`，`scipy`，`mujoco`，`huggingface_hub`．`SOBITS_SIMREADY_PYTHON`（既定`~/venvs/simready/bin/python`）．変換器`usd2sdf`（gz-usd，`USD2SDF_BIN`，`USD_PATH`）と`sdf2mjcf`（`SDF2MJCF_BIN`） |

## NVIDIA SimReadyアセット

[nvidia/simready-assets](https://huggingface.co/datasets/nvidia/simready-assets)（CC-BY-4.0）の家庭用品は，
シーンや`SceneClient.spawn`のuriに`simready://<asset>`（別リビジョンは`simready://<asset>@<revision>`）と書けば
3つのシミュレータすべてで使える（[ADR 0004](docs/adr/0004-simready-assets.md)）．初回使用時に固定リビジョンで
`export/simready/`（`SOBITS_SIMREADY_ROOT`）にダウンロード・変換され，このディレクトリは公開されない．

| シミュレータ | ファイル | 方法 |
| ------------- | ------------- | ------------- |
| Isaac Sim | `<asset>/<asset>.usda` | PhysXバリアントを有効にしてパッケージを参照 |
| Gazebo | `<asset>/model.sdf` | リンク1つ．gz-usdの`usd2sdf`で変換し，ファイルからスポーン |
| MuJoCo | `<asset>/<asset>.xml` | 自由剛体1つ．`model.sdf`から`sdf2mjcf`で変換．`mujoco_sim_server`で出現させる（`SceneClient`） |

アセットの姿勢はどのシミュレータでも剛体フレーム（アセットによっては底面から数cm上：`<asset>/simready.json`の
`body_offset`）．質量と摩擦はパッケージの値．重心と慣性は衝突形状から求めた値と照合し，`config/simready_assets.yaml`
で固定した値（`inertia:`），またはパッケージの値が物理的にありえない・大きく外れる場合は衝突形状の値を3つの
シミュレータすべてに使う（マグ・ボウル・マスタードボトルはありえない値を持つ．照合結果は`simready.json`の
`inertia`）．Gazeboは凸分解の衝突形状
（`physics:approximation`），MuJoCoは`sdf2mjcf --convex-decomposition`のCoACD凸包．`usd2sdf`は剛体修正入りのgz-usd
（`feat/usd2sdf-rigid-bodies`を含むブランチ`feat/sobits-export`）が必要．変換器がない・失敗した場合，そのシミュレータでは失敗として記録する．

```sh
# 変換用venv（ROSコンテナ内で1回）
$ python3 -m venv ~/venvs/simready && ~/venvs/simready/bin/pip install usd-core numpy scipy mujoco huggingface_hub
# 変換器（SceneClient / MuJoCoのワールド合成が初回使用時に変換する場合も必要）
$ export USD_PATH=/opt/openusd-25.05 USD2SDF_BIN=<colcon_ws>/src/gz-usd/build-2505/bin/usd2sdf \
         SDF2MJCF_BIN=~/venvs/sdf2mjcf/bin/sdf2mjcf
# 事前取得（任意．オフライン環境向け）
$ ~/venvs/simready/bin/python scripts/import_simready.py dishware_mug_a01 kitchenware_tray_a01
```

`config/tasks/simready_demo.yaml`は`rcw2026_arena`のランドリーデスクに5つを置く．シーンで使うアセットには
`config/simready_assets.yaml`にクレジットが必要（`check_model_assets.py`が確認）．変換できないシミュレータがある
アセットは`simulators`を減らして載せる（理由は`simready.json`）．

## ToxSamモデル

[ToxSam/open-source-3D-assets](https://github.com/ToxSam/open-source-3D-assets)は約1000個のCC0のGLB小物（Polygonal
Mind）の索引です．SimReadyアセットと同じく使用時に取得し，私たちのHugging Faceデータセットにはアップロードしません
（[ADR 0005](docs/adr/0005-toxsam-importer.md)）．シーンや`SceneClient.spawn`では`toxsam://<name>`と書きます．
`<name>`は`config/toxsam_assets.yaml`のレシピです（固定したコミットのToxSamコレクションとアセット，実寸，質量，
クレジット）．初回使用時に[scripts/import_toxsam.py](scripts/import_toxsam.py)が`<asset root>/toxsam/<name>/`に作ります．

| シミュレータ | ファイル | 作り方 |
|---|---|---|
| Gazebo | `model.sdf`（+ `meshes/`） | インポーター：GLBはそのまま（拡大縮小のみ），原点は底面中央，CoACDの凸衝突パーツ（最大16個，各64頂点まで，法線付き），慣性はそのパーツから |
| Isaac Sim | `<name>.usda` | `model.sdf`から`sdf2usd`（`SDF2USD_BIN`，`USD_PATH`） |
| MuJoCo | `<name>.xml` | `model.sdf`から`sdf2mjcf`（`SDF2MJCF_BIN`）．`mujoco_sim_server`で出現させる（`SceneClient`） |

`toxsam.json`にレシピとシミュレータごとの状態を記録します．レシピが変わると作り直します．

```sh
# SimReady venv（numpy，scipy，trimesh，coacd，mujoco）で実行
$ ~/venvs/simready/bin/python scripts/import_toxsam.py --list avatar-show
# レシピを追加（アセットの種類に対して大きさを確認．確認するまでconfirmed: false）
$ ~/venvs/simready/bin/python scripts/import_toxsam.py --add avatar-show CoffeeMug --name toxsam_coffee_mug \
      --height 0.095 --mass 0.3
# 事前に作る（任意．SceneClientとMuJoCoのワールド合成は初回使用時に作る）
$ ~/venvs/simready/bin/python scripts/import_toxsam.py toxsam_coffee_mug
```

`check_model_assets.py`はレシピを確認し，シーンが確認済みのレシピのない`toxsam://`名を使うと失敗します．
`config/tasks/toxsam_demo.yaml`は確認済みの5つ（`toxsam_coffee_mug`，`toxsam_jar`，`toxsam_book`，
`toxsam_paper_ball`，`toxsam_desk_bin`）を`rcw2026_arena`のランドリーデスクに置きます．

## Isaac Sim

Isaac Sim 6.1はROSコンテナ内ではなくホスト上で動作する．コンテナは`isaacsim.ros2.sim_control`拡張が提供する
`simulation_interfaces`のサービス経由で操作する．コンテナにIsaac関連のものはインストールしない．

### ホストの前提条件

- IsaacLabのuv venv `~/Documents/IsaacLab/.venv`にpipでIsaac Sim 6.1をインストールし，`uv`に`PATH`を通す．
- 初回のみ，Isaacが同梱しないJazzy用の位置/速度コントローラプラグインを`~/.cache/urdf2usd_ros/ros2_jazzy_extra`に入れる
  （`<src>`はワークスペースの`src`ディレクトリ）．
  ```sh
  $ cd ~/Documents/IsaacLab && uv run --no-sync python <src>/urdf2usd_ros/scripts/fetch_ros2_controllers.py
  ```
- コンテナが送るアセットパス（`~/colcon_ws/src/sobits_sim_worlds/export/...`）をホストでも解決できるようにリンクを張る．
  ```sh
  $ ln -s ~/docker_containers/jazzy_sobit_home_2_moveit_ws ~/colcon_ws
  ```
  代わりに，launchへ`asset_root:=<ホスト上のexportのパス>`を渡してもよい．
- アセットは`scripts/download_sim_assets.py`（Isaac向けにはv0.4.0以降）またはローカルの`export`を使う．

### ランナーの起動

ランナーは[urdf2usd_ros](https://github.com/TeamSOBITS/urdf2usd_ros)にある（`scripts/isaac_sim.sh`，READMEの「Isaac Simランナー」の節を参照）．ROS 2コンテナではなくホストのIsaac SimのPythonで動き，urdf2usd_rosのエクスポート用コードを共有するため，本パッケージではなくそちらに置かれている．ホストで起動し，そのまま起動したままにする．

```sh
$ <src>/urdf2usd_ros/scripts/isaac_sim.sh --headless
```

### サービス一覧

コンテナ内で`ros2 run sobits_sim_worlds isaac_sim_control.py <コマンド>`として実行する．
終了コードは0が成功，1がサービスエラー，2がサービス利用不可．すべてのコマンドが`--timeout S`を受け付ける．

| コマンド | 説明 |
| --- | --- |
| `wait` | シミュレータが応答するまで待つ． |
| `state {play,pause,stop}` | シミュレーションの状態を設定する． |
| `load-world URI [--if-different]` | USD worldを読み込む（先にシミュレーションを停止する）．`--if-different`は同じworldが既に読み込まれていればスキップする． |
| `spawn NAME URI [--pose X Y Z YAW] [--namespace NS] [--allow-renaming] [--replace [--stop]]` | USDエンティティを`/NAME`のprimとして生成する．`--replace`は既存の`NAME`を先に削除する（`--stop`：その前にシミュレーションを停止）． |
| `delete NAME [--ignore-missing] [--stop]` | `/NAME`のエンティティを削除する（`--stop`：先にシミュレーションを停止）． |
| `graphs-off [PATTERN ...]` | 以後生成するロボットで無効化するセンサグラフ（`ROS2_Lidar_lidar_back`）またはヘルパノード（`ROS2_Camera_head_camera/HelperDepth`）．引数なしで全て有効に戻す．`sim_minimal.launch.py simulator:=isaac`は`enable_*`から決める． |
| `bringup NAME URI [--pose X Y Z YAW] [--namespace NS] [--allow-renaming] [--world URI] [--graphs-off PATTERN ...] [--wait-timeout S] [--no-spawn]` | ロボットの起動を1プロセスで行う：`wait`，`load-world`（`--world`なしは`state stop`），`graphs-off`，`spawn`（`--no-spawn`では行わない．フローティングリグのようにロボットのlaunchが自分でスポーンする場合），`state play`．エラー時は失敗した手順を示す．`sim_minimal.launch.py simulator:=isaac`はこれを実行し，手順ごとに1回呼ぶ場合よりプロセスとDDSの起動時間を約4秒節約する． |
| `reset` | サービスで生成したエンティティのみ削除する． |
| `entities [--filter REGEX]` | エンティティのprimパスを一覧表示する．`--filter`はprimパスに対する正規表現． |

`delete`と`reset`ではロボットを完全には片付けられない．センサのwriterとプロセス内のcontroller_managerがprimより長生きしてprimを書き戻すため，同名での再生成は失敗する．代わりにワールドを読み直す（`sim_minimal.launch.py simulator:=isaac`はそうしている）．

ロボットの起動コマンドは，sobit_homeのREADMEの[Run on Isaac Sim](https://github.com/TeamSOBITS/sobit_home/tree/jazzy-devel#run-on-isaac-sim)を参照すること．

## マイルストーン

- [x] 固定家具をベースにしたランダムYCB配置
- [x] `gz_human_sim`による人モデルスポーン
- [x] Gazebo・Isaac Sim・MuJoCoで共通のワールド，simulation_interfacesによる実行時のシーン操作
- [x] シェルとYAMLレイアウトによるワールド，起動時に合成（ADR 0006）
- [ ] GUIベースの家具配置編集

現時点のバグや新規機能の依頼を確認するために[Issueページ][issues-url] をご覧ください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- 参考文献 -->
## 参考文献

* [ROS Jazzy](https://docs.ros.org/en/jazzy/)
* [WRS Gazebo (tmc_wrs_gz)](https://github.com/TeamSOBITS/tmc_wrs_gz)
* [AWS Small House World](https://github.com/TeamSOBITS/aws_small_house_world)


[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[license-url]: LICENSE
