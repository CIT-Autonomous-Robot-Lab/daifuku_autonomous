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
差動二輪の運動学で `/cmd_vel_smooth` を積分し、`odom→base_footprint` の TF を出します。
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
| E2E-03 | 単発ゴールへ到達する | `NavigateToPose` が成功し、真値がゴールから 0.6 m 以内で、到達後に機体が止まる | 実装 |
| E2E-04 | 走行中の取り消しで止まる | 走行中に取り消すと、3 秒以内に真値の速度が 0 になる | 実装 |
| E2E-05 | 順路を停止点で区切り、再開する | `waypoint_runner` が停止点で止まり、`waypoint/resume` で最後まで進む | 予定 |
| E2E-06 | 地図にない障害物を避ける | スキャンだけにある障害物へ 0.2 m 以内に近づかずにゴールへ着く | 予定 |
| E2E-07 | 停止ゾーンで止まる | 停止ゾーンへ入る前に指令が 0 になる | 予定 |
| E2E-08 | 設定変更で起動全体が終了する | 監視対象の設定を書き換えると、`config_sentinel` が非ゼロで終了する | 予定 |

到達半径 0.6 m は、VI の `goal_margin_radius`（0.5 m）に 0.1 m の余裕を足した値です。
VI の調整に合わせてこの値を広げないでください。到達判定の退行を見逃します。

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
`tests/e2e/` の Python は ROS 2 の lint（著作権表示と flake8）にも含めます。

## 既知の問題

nix の `laser_filters` 2.0.9 は、どのプラグインも生成できません。
`scan_to_scan_filter_chain` が `no factory exists` で落ち、`/scan` が出なくなります。
実機の `lidar:=mid360` は角度フィルタを使わないので影響しません。
`lidar:=2d` で角度フィルタを有効にする構成（VTC など）は、この問題が直るまで `/scan` を出せません。
直ったら E2E の `scan_filter_enabled:=false` を外し、角度フィルタも通してください。
