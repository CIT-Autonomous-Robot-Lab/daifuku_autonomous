# E2E テスト

公開入口 `navigation.vtc.launch.py` を実際に起動し、偽ロボットを走らせて自律移動を確かめます。
ビルド済みのワークスペース（`install/`）をそのまま使い、テストのためにパッケージを作り直しません。

## テストの層

このリポジトリのテストは 4 つの層に分かれます。E2E は 3 層目です。

| 層 | 確かめること | 場所 | CI |
| --- | --- | --- | --- |
| 単体・構成 | 関数、launch の組み立て、設定の合成 | `src/*/test/`、`tools/maps/tests/`、`simulator/tests/` | ROS 2、Map tools、Simulator |
| ノード起動 | インストールしたノードが起動して応答する | `src/*/test/test_*_launch.py` | ROS 2 |
| E2E | 公開入口から起動した全体が、ゴールまで機体を動かす | `tests/e2e/` | Docker |
| シミュレータ | 物理と実センサに近い入力でコースを走る | `simulator/` | 手動 |

E2E は自前パッケージだけでなく、VI・emcl2・Nav2 の部品もつないで動かします。
そのため、外部リポジトリまで含めてビルドしたワークスペースが必要です。
物理やセンサの細かな再現はシミュレータに任せます。E2E は短時間で毎回回せることを優先します。

## 仕組み

偽ロボット `fake_robot.py` が、機体と LiDAR の代わりをします。
実機と同じく `/cmd_vel_smooth` を twist_mux が仲裁し、その出力 `/cmd_vel_mux` を差動二輪の運動学で積分し、`odom→base_footprint` の TF を出します。
合成した地図に光線を飛ばして `/scan_raw` を作ります。
真の姿勢は `/e2e/ground_truth` に出し、合否はこの真値で判定します。
推定器の出力で判定すると、推定と制御が同時にずれたときに見逃すためです。

ナビゲーション側は `lidar:=2d` と `scan_filter_enabled:=false` で起動します。
`/scan_raw` は relay で `/scan` へ渡り、その先の emcl2、VI、停止ゾーン、velocity smoother は実物が動きます。
角度フィルタは実機後方のコネクタを消すためのもので、偽ロボットには不要です（既知の問題も参照）。
地図はテストごとに一時ディレクトリへ生成し、`map:=` と `map_loc:=` に明示します。
VTC の入口は `overrides:=none` を要求するので、場所別の調整は混ざりません。

実機やほかの試験とトピックが混ざらないよう、DDS は `ROS_LOCALHOST_ONLY=1` と
既定の `ROS_DOMAIN_ID=77` を使います。並行して実行する場合は別の `ROS_DOMAIN_ID` を指定します。

## テスト項目

合否は真値と ROS の応答で判定します。固定の待ち時間は使わず、条件が成り立つまで期限付きで待ちます。

| ID | 確かめること | 合格条件 | 状態 |
| --- | --- | --- | --- |
| E2E-01 | 公開入口から全体が起動する | 60 秒以内に `/map` を受信し、`navigate_to_pose` と `follow_waypoints` が応答し、`map→base_footprint` が引ける | 実装 |
| E2E-02 | 自己位置推定が収束する | 初期姿勢を与えた後、推定と真値の差が 0.25 m、10 度以内 | 実装 |
| E2E-03 | 単発ゴールへ到達する | 送信から 120 秒以内に `NavigateToPose` が成功し、真値がゴールから 0.6 m 以内。真値の走行距離が 15 m 未満で、到達後 3 秒以内に止まり 1 秒止まり続ける | 実装 |
| E2E-04 | 走行中の取り消しで止まる | 走行中に取り消すと結果が `CANCELED` になり、3 秒以内に真値の速度が 0 になって 1 秒止まり続ける | 実装 |
| E2E-05 | パネル切断後も順路を B で再開する | `/waypoint/ready` を受けて開始。順路送信元の切断後、停止点の 0.6 m 以内で 1 秒静止し、B だけで最後の点に到着する。取り消した順路は B で動かない | 実装 |
| E2E-06 | 地図にない障害物を避ける | スキャンだけにある円柱と機体外形の間隔を 0.2 m 以上保ってゴールに着く | 実装 |
| E2E-07 | 停止ゾーンで止まる | ゲートがゼロ指令を出す。機体中心が停止帯内で 1 秒止まり、`/waypoint/resume` で同じゴールに着く | 実装 |
| E2E-08 | 設定変更で起動全体が終了する | 起動後に監視中の設定を更新すると、`config_sentinel` が `42` を返し、公開 launch と全子プロセスが終了する | 実装 |

どの走行でも、真値の姿勢で機体の外形が壁に掛かったら失敗にします。
停止保持は、1 秒以上をまたぐ新着の真値サンプルで確認します。真値の配信が止まれば失敗です。
偽ロボットには衝突判定が無く、壁をすり抜けてもゴールに着けるからです。
外形は `world.py` の `FOOTPRINT` で、raspicat の URDF の衝突形状を囲む長方形です。
終了後には、偽ロボットを含む全プロセスの終了コードを確かめます。
`use_respawn` は既定 false なので、走行中に落ちたノードもここで分かります。

走行距離の上限 15 m は、仕切りの上端を回る最短経路（約 10 m）に余裕を足した値です。
走行距離で迂回を検出し、到着時間の上限で進行が止まったままになる退行を検出します。

到達半径 0.6 m は、VI の `goal_margin_radius`（0.5 m）に 0.1 m の余裕を足した値です。
VI の調整に合わせてこの値を広げないでください。到達判定の退行を見逃します。

### 運用項目の試験条件

- E2E-05: 順路を送るパネル役は開始直後に ROS ノードごと破棄する。停止と `/waypoint/next` を
  確認したら、`/waypoint/resume` を直接送らず、`/joy` から実際の `joy_teleop` を通す。
- E2E-06: 偽ロボットのレーザー計算だけに障害物を足す。配信地図と自己位置推定の地図は変えず、
  障害物と機体外形の間隔を真値で測る。
- E2E-07: 地図と同じ座標系の PGM を生成し、公開入口の `stop_zone_mask:=` で渡す。
  マスクに入るまでは止めない実装なので、ゾーンには減速距離を含める。帯の手前での静止と、
  最後の静止サンプルだけが残って真値が途絶えた場合を、停止保持の負例として検査する。
  ゲートだけの停止位置を確かめるため、合成オドメトリには試験用の無雑音 AMCL を使う。
  `E2E_STOP_ZONE_EMCL2=1` を指定すると、スキャン時刻と最新オドメトリの差で見かけの位置が
  先行する従来の emcl2 条件を、同じ停止判定で再現できる。
- E2E-08: 通常走行とは別に公開 launch を起動し、一時設定を起動後に差し替える。
  既存の `test_config_sentinel_launch.py` と違い、起動時は正しい指紋を使う。
  試験コードは `src/daifuku_config/test/` に置き、偽ロボット版の `run.sh` が実行する。
- 停止マスク有効時にオドメトリを失うと停止する。位置復帰後に VI が再び指令を出しても、
  mux 出力はゼロのままで、新しい B 入力で初めて元のゴールへの走行を再開する。
- 自律ゴールが有効な間、手動の中立入力が自律指令に勝つ。手動解除後は同じゴールを追従するが、
  スキャンが途絶えたままなら、手動の優先期間が過ぎても発進しない。
- 地図拡張を有効にしても、計画地図の拡張セルをゴールにはできない。計画地図と模擬スキャン源を
  分け、物理モデルでは空いている場所を使って確かめる。

## 故障注入

E2E-04 の後、走行中に故障を入れて、真値で機体が止まるかゴールに着くかを見ます。
センサ・通信・駆動の故障は、偽ロボットのパラメータ `fault_*` を走行中に切り替えて入れます。
ノードのハングアップは SIGSTOP で入れます。止めるのはこのテストが立てたプロセスだけです。
どの故障もテストの終わりに元へ戻します。

| テスト | 入れる故障 | 合格条件 |
| --- | --- | --- |
| test_05 | スキャンを止める | 2 秒以内に止まり、止まり続ける。戻すとゴールに着く |
| test_06 | スキャンの stamp を 1.0 秒古くする | 2 秒以内に止まる。戻すとゴールに着く |
| test_07 | スキャンの配信を 0〜0.08 秒の範囲でばらつかせる | 0.04 秒以上遅れたスキャンを受信し、そのままゴールに着く |
| test_08 | オドメトリと odom→base_footprint を止める | 2 秒以内に止まる。戻すとゴールに着く |
| test_09 | 指令が車輪に効くまで 0.2 秒遅らせる | そのままゴールに着く |
| test_10 | オドメトリの移動量を 1.1 倍にする | そのままゴールに着く |
| test_11 | `vi_planner` を止める | 2 秒以内に止まる。再開するとゴールに着く |
| test_12 | スキャンの 3 割を落とす | そのままゴールに着く |
| test_13 | `velocity_smoother` を止める | ドライバの指令断タイムアウトにより 2 秒以内に止まる。再開するとゴールに着く |
| test_14 | オドメトリに出さず機体を 0.6 m ずらす | emcl2 が膨張リセットし、自己位置が再収束してから、安全にゴールに着く |
| test_15 | 推定位置だけを地図上の柱の中に飛ばす | 推定が占有セルから抜けて再収束し、安全にゴールに着く |
| test_16 | スキャンを止めたままゲームパッド入力を送る | `joy_teleop` と `twist_mux` を経由して機体が旋回し、スティックを離すと停止する |

停止の上限 2 秒は、emcl2 の姿勢の鮮度上限（0.5 秒）、smoother の `velocity_timeout`（1.0 秒）、
ドライバの `cmd_vel_timeout`（1.0 秒）に余裕を足した値です。偽ロボットはドライバ設定からこの値を読みます。
落とすスキャンは種を固定した乱数で決め、毎回同じにします。
emcl2 はスキャンを処理するときに最新のオドメトリを使うため、スキャンの古さに応じて走行中の自己位置がずれます。
この地図では 0.2 秒で壁への接触が再現したため、継続走行の試験は短い配信遅延に限ります。

## 実行

ビルド済みのワークスペースを `--workspace` で指定します。省略すると、このリポジトリの `install/` を使います。

```bash
nix-shell --run 'tests/e2e/run.sh --workspace ../daifuku_autonomous/install'
```

Docker では実機用イメージで実行します。

```bash
docker run --rm --network none \
  -e ROS_DOMAIN_ID=77 -e ROS_LOCALHOST_ONLY=1 \
  -v "$PWD:/opt/ros_ws" daifuku-autonomous:humble tests/e2e/run.sh
```

指定したワークスペースに入っているのは、そのワークスペースでビルドしたコードです。
変更した自前パッケージを試すときは、先にそのワークスペースを建て直してください。
ROS のログは `run.sh` が表示する一時ディレクトリに残ります。
E2E-05〜08 だけを試すには、次のように実行します。

```bash
nix-shell --run 'tests/e2e/run.sh -k "navigation_operations_e2e or navigation_obstacle_e2e or navigation_stop_zone_e2e or e2e08" -rA'
```

## CI

Docker の `workspace-build` が、ワークスペース全体をビルドした直後に E2E を実行します。
PR では `src/**` か `tests/e2e/**` が変わったときにこのジョブが回ります。
このとき arm64 GPU イメージのビルドは回しません。Docker の入力が変わったときだけ回します。
項目ごとの結果は、ジョブのサマリーに出ます。
失敗したときは、pytest の全出力と ROS のログが artifact `e2e-logs` に残ります。
`tests/e2e/` の Python は ROS 2 の lint（著作権表示と flake8）にも含めます。

## Gazebo で実行する

`gazebo.sh` は `simulator/` の usim を使い、偽ロボットを Gazebo の機体と 2D LiDAR に置き換えます。
Gazebo は同じ地図の開けた区間で E2E-01〜04 とプロセス終了を確認します。仕切りの迂回と
故障注入は偽ロボット版で確認します。Gazebo の到着までの走行距離は 5 m 未満とします。
ROS 側はシミュレーション時刻を使い、指令は `twist_mux` を通します。
Gazebo のワールド基準オドメトリを地図座標に変換し、真値として判定に使います。
機体が壁に掛かれば失敗です。停止時の微小な揺れは、並進 0.01 m/s 未満かつ旋回 0.02 rad/s 未満まで許容します。

ビルド済みの ROS ワークスペース、Docker、uv、Python 3.12 を用意します。
固定した usim から `usim-gazebo:local` をビルドし、試験を実行します。

```bash
uv sync --project simulator --locked
usim_root=$(uv run --project simulator --locked python -c \
  'from daifuku_sim.vtc.assets import default_usim_root; print(default_usim_root())')
docker build -f "$usim_root/docker/Dockerfile.gazebo" -t usim-gazebo:local "$usim_root"
nix-shell --run 'tests/e2e/gazebo.sh --workspace ../daifuku_autonomous/install -rA'
```

画面のある環境で GUI を開くには `E2E_GAZEBO_GUI=1` を指定します。
Gazebo は ROS 側と UDP で通信するため、偽ロボット版とは別の DDS ドメイン（既定 78）を使います。
ROS・Gazebo のログの場所は実行時に表示します。

GitHub Actions の `E2E (Gazebo)` は、毎日 03:00 JST または手動実行時だけに回します。
PR では従来どおり偽ロボット版だけを実行します。Gazebo 版の失敗時ログは `e2e-gazebo-logs` に残ります。

## 未解決挙動の再現試験

`repro_*.py` は個別に指定して走らせます。通常のE2Eは従来の合格条件を維持します。
再現試験も条件を満たさなければ失敗で終了し、`xfail` やリトライで合格にはしません。
以下はビルド済みの `install/` を使う例です。

```bash
tests/e2e/run.sh -o 'python_files=repro_*.py' -k repro_navigation_turn_clearance -rA
tests/e2e/run.sh -o 'python_files=repro_*.py' -k repro_navigation_extension_exit -rA
tests/e2e/run.sh -o 'python_files=repro_*.py' -k repro_navigation_blocked -rA
E2E_SITE=tsudanuma tests/e2e/run.sh -o 'python_files=repro_*.py' -k repro_navigation_site -rA
E2E_SITE=tsukuba2026 tests/e2e/run.sh -o 'python_files=repro_*.py' -k repro_navigation_site -rA
E2E_GAZEBO_BARRIER=1 tests/e2e/gazebo.sh -o 'python_files=repro_*.py' \
  -k repro_navigation_blocked -rA
```

- **旋回クリアランス:** 出発時は離れている円柱に、車体後端の振り出しで接近する配置。
  既存 E2E-06 と同じ `0.20 m` 以上を要求し、最接近時の姿勢と速度を失敗時に表示する。
- **地図拡張からの脱出:** 計画上の拡張帯にいる機体が、真値の地図では障害物のない方向へ発進できるかを、
  拡張帯内ゴールの拒否とは独立に検査する。
- **固定サイト:** 津田沼の WP30→31 とつくば2026の WP0 進入。公開サイト入口、実地図、サイト設定、
  順路上のゴールを使う。センサーは自己位置推定用地図から作る2Dスキャンで、推定器は emcl2 を使う。
  Mid-360・EMCL3D・実機の狭路通過を確認する試験ではない。
- **閉塞:** 迂回できない通路で、新着真値がある状態で偽ロボットは3秒、Gazeboは2分静止することを
  確認する。静止を満たしたら障害物を除去し、元のゴールのまま到着を確認する。
  現行の閉塞試験は静止要件を満たさないため、夜間の定期ジョブにはまだ追加しない。

## 既知の問題

nix の `laser_filters` 2.0.9 は、どのプラグインも生成できません。
`scan_to_scan_filter_chain` が `no factory exists` で落ち、`/scan` が出なくなります。
実機の `lidar:=mid360` は角度フィルタを使わないので影響しません。
`lidar:=2d` で角度フィルタを有効にする構成（VTC など）は、この問題が直るまで `/scan` を出せません。
直ったら E2E の `scan_filter_enabled:=false` を外し、角度フィルタも通してください。
