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

DDS は `ROS_DOMAIN_ID=77`、`ROS_LOCALHOST_ONLY=1` に固定します。
実機やほかの試験とトピックが混ざらないようにするためです。

## テスト項目

合否は真値と ROS の応答で判定します。固定の待ち時間は使わず、条件が成り立つまで期限付きで待ちます。

| ID | 確かめること | 合格条件 | 状態 |
| --- | --- | --- | --- |
| E2E-01 | 公開入口から全体が起動する | 60 秒以内に `/map` を受信し、`navigate_to_pose` と `follow_waypoints` が応答し、`map→base_footprint` が引ける | 実装 |
| E2E-02 | 自己位置推定が収束する | 初期姿勢を与えた後、推定と真値の差が 0.25 m、10 度以内 | 実装 |
| E2E-03 | 単発ゴールへ到達する | `NavigateToPose` が成功し、真値がゴールから 0.6 m 以内。真値の走行距離が 15 m 未満で、到達後 3 秒以内に止まり 1 秒止まり続ける | 実装 |
| E2E-04 | 走行中の取り消しで止まる | 走行中に取り消すと結果が `CANCELED` になり、3 秒以内に真値の速度が 0 になって 1 秒止まり続ける | 実装 |
| E2E-05 | 順路を停止点で区切り、再開する | `waypoint_runner` が停止点で止まり、`waypoint/resume` で最後まで進む | 予定 |
| E2E-06 | 地図にない障害物を避ける | スキャンだけにある障害物へ 0.2 m 以内に近づかずにゴールへ着く | 予定 |
| E2E-07 | 停止ゾーンで止まる | 停止ゾーンへ入る前に指令が 0 になる | 予定 |
| E2E-08 | 設定変更で起動全体が終了する | 監視対象の設定を書き換えると、`config_sentinel` が非ゼロで終了する | 予定 |

どの走行でも、真値の姿勢で機体の外形が壁に掛かったら失敗にします。
偽ロボットには衝突判定が無く、壁をすり抜けてもゴールに着けるからです。
外形は `world.py` の `FOOTPRINT` で、raspicat の URDF の衝突形状を囲む長方形です。
終了後には、偽ロボットを含む全プロセスの終了コードを確かめます。
`use_respawn` は既定 false なので、走行中に落ちたノードもここで分かります。

走行距離の上限 15 m は、仕切りの上端を回る最短経路（約 10 m）に余裕を足した値です。
所要時間は CPU 負荷で大きく変わるので、時間ではなく距離で迂回を捕まえます。

到達半径 0.6 m は、VI の `goal_margin_radius`（0.5 m）に 0.1 m の余裕を足した値です。
VI の調整に合わせてこの値を広げないでください。到達判定の退行を見逃します。

## 故障注入

E2E-04 の後、走行中に故障を入れて、真値で機体が止まるかゴールに着くかを見ます。
センサ・通信・駆動の故障は、偽ロボットのパラメータ `fault_*` を走行中に切り替えて入れます。
ノードのハングアップは SIGSTOP で入れます。止めるのはこのテストが立てたプロセスだけです。
どの故障もテストの終わりに元へ戻します。

| テスト | 入れる故障 | 合格条件 |
| --- | --- | --- |
| test_05 | スキャンを止める | 2 秒以内に止まり、止まり続ける。戻すとゴールに着く |
| test_06 | スキャンの stamp を 1.0 秒古くする | 2 秒以内に止まる。戻すとゴールに着く |
| test_07 | スキャンの stamp を 0.2 秒古くする | そのままゴールに着く |
| test_08 | オドメトリと odom→base_footprint を止める | 2 秒以内に止まる。戻すとゴールに着く |
| test_09 | 指令が車輪に効くまで 0.2 秒遅らせる | そのままゴールに着く |
| test_10 | オドメトリの移動量を 1.1 倍にする | そのままゴールに着く |
| test_11 | `vi_planner` を止める | 2 秒以内に止まる。再開するとゴールに着く |
| test_12 | スキャンの 3 割を落とす | そのままゴールに着く |

停止の上限 2 秒は、emcl2 の姿勢の鮮度上限（0.5 秒）と smoother の `velocity_timeout`（1.0 秒）に
減速の余裕を足した値です。手元の実測は 0.7〜1.1 秒でした。
落とすスキャンは種を固定した乱数で決め、毎回同じにします。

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

## CI

Docker の `workspace-build` が、ワークスペース全体をビルドした直後に E2E を実行します。
PR では `src/**` か `tests/e2e/**` が変わったときにこのジョブが回ります。
このとき arm64 GPU イメージのビルドは回しません。Docker の入力が変わったときだけ回します。
項目ごとの結果は、ジョブのサマリーに出ます。
失敗したときは、pytest の全出力と ROS のログが artifact `e2e-logs` に残ります。
`tests/e2e/` の Python は ROS 2 の lint（著作権表示と flake8）にも含めます。

## Gazebo で実行する

`gazebo.sh` は `simulator/` の usim を使い、偽ロボットを Gazebo の機体と 2D LiDAR に置き換えます。
Gazebo では手前の柱を除いた同じ地図で、仕切りの迂回、E2E-01〜04、プロセス終了を確認し、
偽ロボットに依存する故障注入は実行しません。ROS 側はシミュレーション時刻を使い、指令は `twist_mux` を通します。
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

## 既知の問題

nix の `laser_filters` 2.0.9 は、どのプラグインも生成できません。
`scan_to_scan_filter_chain` が `no factory exists` で落ち、`/scan` が出なくなります。
実機の `lidar:=mid360` は角度フィルタを使わないので影響しません。
`lidar:=2d` で角度フィルタを有効にする構成（VTC など）は、この問題が直るまで `/scan` を出せません。
直ったら E2E の `scan_filter_enabled:=false` を外し、角度フィルタも通してください。
