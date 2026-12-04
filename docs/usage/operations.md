# 日常操作と確認

## 起動状態を確認する

```bash
ros2 node list
ros2 topic list
ros2 topic hz /scan_raw
ros2 topic hz /scan
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

Mid-360 + IMUでは追加で確認します。

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /imu/mid360
ros2 topic hz /wheel/odom
```

## Dockerでコマンドを実行する

```bash
docker compose exec ros2 \
  /ros_entrypoint.sh ros2 topic list
docker compose exec ros2 \
  /ros_entrypoint.sh bash
```

補助スクリプトから対話シェルを開くこともできます。コンテナが停止していれば自動的に
起動します。

```bash
bash tools/enter-shell.sh
```

## tmuxで作業する

SSHで機体につないで作業する場合は、tmuxの中でlaunchを起動してください。SSHが切れても
ノードは動き続け、つなぎ直して`attach`すれば同じ画面に戻れます。ターミナルを何枚も
開かなくても、launch・遠隔操作・状態確認を1つの接続で切り替えられます。

`tools/image/`で作ったSDカードにはtmuxが入っています。入っていない場合は導入します。

```bash
sudo apt install -y tmux
```

セッションの操作には次のコマンドを使います。

```bash
tmux new-session -s nav      # 新しいセッションを作る
tmux ls                      # セッションの一覧
tmux attach -t nav           # つなぎ直す
tmux kill-session -t nav     # セッションごと終了する（中のノードも止まる）
```

セッション内では、`Ctrl-b`を押して離してから次のキーを押します。

| キー | 動作 |
|---|---|
| `Ctrl-b` `c` | 窓を新しく開く |
| `Ctrl-b` `0`〜`9` | 番号で窓を切り替える |
| `Ctrl-b` `n` / `p` | 次／前の窓へ移動する |
| `Ctrl-b` `d` | デタッチする（ノードは動いたまま） |
| `Ctrl-b` `[` | 画面をさかのぼる（`q`で戻る） |

デタッチしてもノードは動き続けます。作業を終えるときはゴールを取り消し、モーター電源を切ってから launch を終了します。
`control.sh stop` は一度だけゼロ指令を送るため、ゴールが残っていると走行が再開する場合があります。

地図作成と自律移動それぞれの窓構成は、[地図作成](mapping.md#tmuxで一式を起動する)と
[自律移動](navigation.md#tmuxで一式を起動する)にまとめています。

## control.shで操作する

`tools/control.sh`は、モーター電源、遠隔操作、状態確認をまとめたスクリプト
です。こちらもコンテナを自動起動します。

```bash
bash tools/control.sh help
```

| サブコマンド | 動作 |
|---|---|
| `motor on` | モーター電源を入れる |
| `motor off` | `CMD_VEL_TOPIC`へ停止指令を送ってからモーター電源を切る |
| `stop` | `CMD_VEL_TOPIC`へ停止指令を1回送る |
| `teleop keyboard` | キーボードで操作する（Ctrl-Cで終了） |
| `teleop joystick` | `teleop_twist_joy`で操作する（Ctrl-Cで終了）。`joy:=true`（既定）と併用しない（下記） |
| `status` | コンテナ、ROSノード、モーターサービスを確認する |
| `nodes` / `topics` / `services` | それぞれの一覧を表示する |
| `ros ARGS...` | 任意の`ros2`コマンドを実行する |
| `logs [ARGS...]` | コンテナのログを表示する（例: `logs -f`） |

動作は環境変数で変更できます。

| 環境変数 | 既定値 | 用途 |
|---|---|---|
| `CONTROL_SERVICE` | `ros2` | Composeサービス名 |
| `MOTOR_SERVICE` | `/motor_power` | モーター電源サービス |
| `CMD_VEL_TOPIC` | `/cmd_vel_teleop` | 速度指令トピック。仲裁（`twist_mux`）の手動側の入口で、**手動100、自律10で手動が優先**。最後の手動指令から0.5秒で自律側へ譲るため、再開を防ぐにはゴールを取り消す。`twist_mux:=false`で起動したなら`/cmd_vel_smooth` |
| `ROS_TIMEOUT` | `10` | ROS操作のタイムアウト秒数 |
| `TELEOP_LINEAR_SPEED` | `0.2` | キーボード操作の並進速度 m/s |
| `TELEOP_ANGULAR_SPEED` | `1.0` | キーボード操作の旋回速度 rad/s |
| `JOYSTICK_ID` | `0` | joyデバイスID |
| `JOYSTICK_CONFIG` | `xbox` | `teleop_twist_joy`の設定名 |

たとえば、遠隔操作の速度を落とすには次のように実行します。

```bash
TELEOP_LINEAR_SPEED=0.1 bash tools/control.sh teleop keyboard
```

`motor off`は停止指令を送ってから電源を切ります。停止指令の送信に失敗した場合も、
警告を出したうえで電源を切ります。作業を終えるときは`motor off`を実行してください。

同じことは**ゲームパッドのBACKを2秒長押しする**操作でもできます
（[ゲームパッドで操作する](joystick.md#backでモータ電源を切る)）。端末に戻れない場所で
止めたいときはゲームパッドを使います。標準の自前実装（`driver:=original`）は電源の実状態を
`/motor_power_state`へ出すので、`control.sh`で切り替えても`joy_teleop`に反映されます。
**公式実装（`driver:=raspimouse`）はこれを出さない**ので、そのときだけ`joy_teleop`は
自分が投げた要求を数えることになり、外から変えると入/切が1回ぶんずれます。

`teleop joystick`は`teleop_twist_joy`のlaunchを別に立てるもので、自前の`joy_node`を
持ちます。`robot.launch.py`の`joy:=true`（既定）と重ねると`joy_node`が2つ、
`/joy`と`/cmd_vel_teleop`のpublisherも2つになります。パッドで走らせるなら
[ゲームパッドで操作する](joystick.md)のほうを使ってください。

## 設定変更を反映する

`docker/raspberrypi/` のイメージは `shell.nix` で定義した依存とツールチェーンを含みます。ワークスペースの
ソースはイメージに含めず、composeがリポジトリ全体をマウントして渡します。ビルドは`up`のたびに
コンテナの中の`colcon build`が行います。変更したものによって、どこからやり直すかが3通りに
分かれます。

CMake・Python・Rust は1回の `colcon build` で依存順にビルドします。
Rust だけを後段へ飛ばすと、それに依存する launch の `package.sh` が欠けるためです。
実機では計測用の `vi_bench` をビルドしません。`vi_lib` は `vi_planner` の依存として Cargo がビルドします。

| 変更したもの | やること |
|---|---|
| `src/daifuku_{bringup,robot,perception,localization,navigation,mapping,maps}`配下のlaunch、地図、順路、RViz設定、Python | 何もしない。`--symlink-install`なのでノードを再起動するだけで反映される。**`config_sentinel`は気づきません**（見張るのは設定だけ）。機体側なら`docker compose restart raspicat`で自分で立て直す |
| `src/daifuku_config/`の`navigation/`・`localization/`・`perception/`・`mapping/`と`sites/<場所>/`の**値** | 同じく再ビルドは不要。ただし**走らせたまま直すと、それを見張っている`config_sentinel`がそのlaunchを終了します**（下） |
| `src/daifuku_config/robot/`（EKF・ドライバ・`MID360_config.json`）の**値** | 再ビルドは不要だが、読むのは常駐している`raspicat`サービスなので立て直しが要る。**`config_sentinel`が変化に気づいて自分で上がり直します**（機体が止まっていて、その設定でも立つときだけ。`config_watch:=warn`で止められる）。コメントだけの変更には反応しません |
| `src/daifuku_config/sites/`に**場所を新しく足した** | 一度ビルドを通す（`install/`のsymlinkはビルド時にしか張られない）。公開の`navigation.<場所>.launch.py`も要るので、コードの変更として扱う |
| `src/daifuku_config/site`（次に立てる場所の記録） | `tools/site.sh <名前>`で書き、表示された起動コマンドを使う。走っているlaunchにも機体にも影響しません |
| `src/raspicat_driver`のPython | 何もしない。ただし`setup.py`の`entry_points`を増やしたときはビルドが要る |
| C++やRustのコード、`CMakeLists.txt`、外部パッケージのソース | `docker compose up`で差分ビルドする |
| `shell.nix` の依存、`Dockerfile`、イメージへコピーする `docker/` 配下のスクリプト | `docker compose build` からやり直す |

開発コンテナでは、上の差分ビルドに当たる操作をコンテナ内の`build-autonomous`へ
読み替えます。イメージの変更は`docker/dev/tools/linux/up.sh`または
`docker/dev/tools/windows/up.ps1`で再ビルドし、コンテナを作り直します。

パッケージを外部依存に追加する場合は、`package.xml` と `shell.nix` を確認します。
イメージ側の依存とワークスペースのビルドは分けており、`up` のたびに `rosdep` を実行する構成ではありません。
イメージを変更した場合は次を実行します。

```bash
docker compose down
docker compose build
docker compose up -d
```

`daifuku_autonomous.repos`だけは、この3通りのどれにもきれいには収まりません。外部パッケージの取得は`up`のときの
`vcs import`（ネットワークに繋がっているときだけ）なので、リポジトリを新しく足しただけなら`up`で入り、
中のパッケージも名前を書かずにビルドします。ただし `shell.nix` に新しい依存を追加する場合や、Pi でビルドできない
パッケージを`build-workspace.sh`の`SKIP_PACKAGES`へ足す場合は`build`からやり直してください。
Livox はタグ、その他はコミットハッシュで固定しています。固定値の変更は次の `up` で
反映されます。ブランチ名に戻した場合は `vcs import` だけでは上流へ進まないため、
`src/` 側で直接チェックアウトを合わせます
（[Docker環境](../setup/docker.md#外部ソースと再起動)に詳しくあります）。

ゲームパッド用の `joy` は、SDL初期化の競合を修正したフォークを `.repos` で固定しています。
初回はネットワークに接続してイメージとワークスペースの両方をビルドしてください。
起動後にコンテナ内の `ros2 pkg prefix joy` が `/opt/ros_ws/install` を返せば、実機用コンテナはフォーク版を使います。

表の1行目のように再起動だけで反映できるのは、既存ファイルを編集した場合です。
launchやconfigでも、新しいファイルを追加したときは`docker compose up`が要ります。
`install/`のsymlinkはビルド時に張られるためです。

`workspace-build` と開発用の `build-autonomous` は差分ビルドだけをします。
古い生成物は自動では消しません。次の変更をしたときは、`build/` と `install/` を
手で消してから建て直します。

- パッケージの追加・削除・移動・改名
- ファイルの削除・移動・改名（古い `install/` の symlink が残るため）
- `CMakeLists.txt` などのビルド定義、ROS 環境（`shell.nix` やイメージ）の変更

```bash
docker compose down
rm -rf build install
docker compose up -d
```

`build/.cargo` は Rust の取得キャッシュです。上のように丸ごと消すと、次のビルドで
クレートを取り直します。既存ファイルの値やコードだけの編集なら、消す必要はありません。

名前付きボリュームは使用しません。生成物はホストのリポジトリ直下の
`build/`・`install/`・`log/` に保存されます。旧ボリュームは参照しなくなりますが、
自動削除や中身の移行はしません。実機用と開発用で同じ作業ツリーを使い回す場合も、
コンテナ内のパスが変わるため初回は再ビルドします。

### 走らせたまま設定を直したとき

top-levelのlaunchはそれぞれ`config_sentinel`を1つ起動します。**起動時に読んだ
設定が変わると、`config_sentinel`は変更をログに出してから、そのlaunchを終了します。**
自動で再起動するかどうかは、launchの起動方法によって異なります。

- **機体**（`raspicat`サービス）は`restart: unless-stopped`なので、そのまま新しい設定で
  上がり直します。上の表の`src/daifuku_config/robot/`の行がこれです
- **navigationとmappingは手動で起動しているため、自動では再起動しません。**
  とくにmappingでは、**そこまで作った地図が消えます**（SLAM Toolboxは終了時に
  保存しません）

見張る範囲はlaunchごとに決まっています。

| launch | 見張る設定 |
| --- | --- |
| `robot.launch.py` | `robot/`だけ |
| `navigation.<場所>.launch.py` | その場所のnavigation・localization・perceptionの設定と、使用中プロファイルが明示したファイル |
| `mapping.launch.py` | `mapping/`と`perception/`、重ねた`overrides`の該当部分 |

**値を正規化してから指紋を取るので、コメントや並び順の変更には反応しません。**
固定された場所の設定が変われば、設定どおり静止を待ってから終了します。
`src/daifuku_config/site`の書き換えのような、走っている場所と関係しない選択では終了しません。

設定が変わってもlaunchを終了させたくないときは、そのlaunchへ`config_watch:=warn`
（ログに記録するだけ）か`off`（監視を起動しない）を渡します。長時間の地図作成など、
途中で終了すると影響が大きいときはこれらを使ってください。

```bash
ros2 launch daifuku_bringup mapping.launch.py config_watch:=warn
```

なお`config_watch:=shutdown`（既定）でも、落ちるのは**その設定でも立つことを確かめ、
機体が止まっている**ときだけです。**走行中は落としません。** 上がり直した先で
`prepare_mid360_imu`がジャイロのバイアスを測れず（静止区間が要る）、補正なしのまま
走り出すためです。

## 走らせる場所を切り替える

navigationでは**launchの名前**で地図と場所別の調整を選びます。
自己位置推定はどの場所でもEMCL3Dが既定です。

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py
ros2 launch daifuku_bringup navigation.tsudanuma.launch.py
ros2 launch daifuku_bringup navigation.tsukuba2025.launch.py map_pcd:=/path/to/aligned.pcd
ros2 launch daifuku_bringup navigation.tsukuba2026.launch.py
```

それぞれ`src/daifuku_config/sites/<場所>/overrides.yaml`とその場所の地図を必ず使い、
`OVERRIDES`環境変数や`src/daifuku_config/site`では変わりません。地図はoverridesが`site:`節で
宣言します（`site: map:`の下に`navigation:`と`localization:`の2行。`daifuku_maps`の`maps/`からの
相対パス。[自律移動](navigation.md#計画用地図と自己位置推定用地図)）。

場所を変えるには、走っているnavigationを止めて別の場所のlaunchを立てます。
**機体は立て直しません。** 機体には場所ごとに変わる設定がありません。
mappingは`ros2 launch daifuku_bringup mapping.launch.py overrides:=<場所>`で場所の調整を
重ねます（既定は`none`）。navigationとmappingは同時に立てません。

`src/daifuku_config/site`は**次に立てる場所**を任意で記録するだけのファイルです。
`tools/site.sh`はそこへ書き、対応する起動コマンドを表示します。走っているlaunchを
止めたり立て直したりはしません。

```bash
tools/site.sh                    # 今の値と、選べる名前
tools/site.sh tsudanuma          # 次の場所を選び、起動コマンドを表示する
```

`map:=` / `map_loc:=`を明示することもできますが、`overrides`の`site: map:`と別のファイルを
指していると**起動時にエラーで止まります**（役ごとに見ます）。地図だけ差し替えて調整を置き忘れると、
別の場所の帯と`emcl2`のリセット閾値を載せたまま走ることになるためです。

## ログを見る

```bash
docker compose logs
docker compose logs -f ros2
bash tools/control.sh logs -f
```

コンテナは`HOME=/tmp`で動くため、ROS 2のログファイルは`/tmp/ros/log`に出力されます。
コンテナを作り直すと消えるので、残したいログはホストへ取り出してください。

```bash
docker compose exec ros2 ls /tmp/ros/log
docker compose cp ros2:/tmp/ros/log ./ros_log
```

走行が破綻した原因を後から追うなら、ログだけでなくトピックごと録っておきます
（[走行を記録して再生する](recording.md)）。

## 終了する

走行を伴う作業のあとは、コンテナを止める前にモーター電源を切ります。

```bash
bash tools/control.sh motor off
docker compose down
```

ネイティブ環境ではlaunchを実行したターミナルで`Ctrl+C`を押します。停止後も機体側ドライバが動いている場合があるため、必要に応じて機体側も安全に停止してください。
