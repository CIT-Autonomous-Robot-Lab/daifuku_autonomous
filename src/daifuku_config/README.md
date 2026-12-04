# 設定

`daifuku_config` は機能別設定、場所別調整、合成と監視の Python API を持ちます。
機能パッケージを import しない共有の葉です。
起動・停止・再ビルドの判断は[日常操作](../../docs/usage/operations.md#設定変更を反映する)、
自律移動の手順は[自律移動](../../docs/usage/navigation.md)を参照してください。

## 読む側と変更の単位

| 設定 | 読む側 |
| --- | --- |
| `robot/robot/` | 駆動ドライバ、twist_mux、ゲームパッド |
| `robot/sensors/` | LiDAR ドライバ、IMU 前処理、EKF |
| `perception/` | navigation/mapping のスキャン生成 |
| `localization/` | 選択した自己位置推定器 |
| `navigation/nav2/` と `navigation/vi_planner.yaml` | 自律移動 |
| `navigation/lifecycle_bond.yaml` | navigation/localization の lifecycle 管理 |
| `mapping/` | SLAM Toolbox |
| `sites/<場所>/overrides.yaml` | 場所ごとの地図と機能別調整 |
| `sites/<場所>/{navigation_scan,localization_scan}.yaml` | 明示した場所のスキャン構成 |
| `site` | 次回起動用の任意の場所選択 |

再利用する launch の `overrides` は `none` が既定です。
`OVERRIDES` や `site` ファイルから場所を暗黙に取り込みません。
場所別の入口だけが固定した場所とスキャン構成を指定します。
任意の `site.map.stop_zones` は、既定の全白マスクを場所別の停止マスクに差し替えます。
形式と運用は[停止領域で B ボタンを待つ](../../docs/usage/navigation.md#停止領域で-b-ボタンを待つ)
を参照してください。

見張りは top-level composition に一つだけ置きます。機体は robot、
navigation は perception/localization/navigation、mapping は perception/mapping を
監視し、対応する override の部分木と site メタデータだけを見ます。
明示したスキャン構成、独自 params、extra_params_file も指紋と起動前検査へ含めます。
`watch_site=False` は場所告知を無視する指定で、固定した override の変更検出は止めません。
`config_watch:=shutdown` は静止と起動前検査を満たしたとき非ゼロの専用終了コードで
launch を終了します。`warn` は通知だけ、`off` は監視を立てません。

自律移動は standalone `vi_planner` が担います。`nav2/` にあるのは共通部品の設定で、
Nav2 の velocity smoother・lifecycle 管理と、選択時の AMCL は引き続き使います。
巡回の失敗時動作は VI の `stop_on_failure`、再試行上限は `goal_retry_limit` で設定します。
`waypoint_pause_sec` は廃止済みで、点と点のあいだに人工的な待ち時間は入れません。

## つくば2025の計画用スキャン

計画用は機体周囲の障害物を読むため、高さの上限を1 mとします。
自己位置推定用の5.5 mの帯を共有すると、樹冠などの頭上反射が地上の順路を塞ぎます。
生点群と自己位置推定用の帯は維持し、計画用の投影だけを分けます。
下限0.275 mと仰角下限4.5度の組では、実測で最初の6.11度リングの有効距離は約6.8 mです。
これは追従窓の前方3 mより広い範囲です。

高さの変更は投影ノードの再起動で反映します。実行中の`ros2 param set`が成功しても、
既に読み込まれた高さ帯が変わった証拠にはなりません。VTCイメージへコピーした設定は、
イメージを再ビルドしてからスキャンの実出力で確認します。

自己位置推定用の仰角は`elevation_frame: localization_gravity`で判定します。
センサー座標のまま判定すると、機体の傾斜によって地面の反射が上向きの観測として残ります。
取得時刻のTFの回転だけを使い、センサー原点からの角度と距離を保ちます。
出力点群の座標・フレーム・取得時刻は変えず、後段の投影で一度だけ座標変換します。
TFを待つ間は最新の点群一つだけを保持し、古い観測を後から流しません。

このシミュレーションのGazeboオドメトリは、車輪積分ではなくワールド姿勢から生成します。
EMCLの運動ノイズはこの生成方式に合わせて小さくし、少数の遠方ビームだけが残る区間で
地図の局所的な誤差へ粒子が流れるのを抑えます。実機の車輪オドメトリへこの値を流用しません。
自己位置推定のシードを走行中に真値で更新せず、実位置誤差による停止基準も維持します。

greedyの行動は1手を1秒としているため、指令の有効期限も1秒にします。
共有ロック待ちで次の指令が遅れても、前の行動を延長しません。

## 合成と上書き

`navigation/nav2/*.yaml` をファイル名順に読み、`navigation/vi_planner.yaml` と合わせて
`params_file` を作ります。断片はノード単位で分け、同じノード名を 2 ファイルに
置きません。キーが重ならなくても起動時に止まります。断片間の深いマージはしません。
VI の断片を合成から外すと値が渡らず、override の行き先も失われます。

上書きの優先順位は次の順で、後勝ちです。

1. 各 launch の土台。navigation は上記の合成結果、`params_file:=` 指定時はそのファイル。
2. `overrides:=<名前>`。カンマ区切りで複数指定でき、列挙順に重ねます。
3. `extra_params_file:=<パス>`。一時的な上書き用です。

override はパッケージ名、ノード名、`ros__parameters` の形で書き、
同じノードを持つ設定へ深くマージします。

```yaml
site:
  map:
    navigation: 19f/map_19f.yaml
    localization: 19f/map_19f.yaml

daifuku_perception:
  elevation_filter:
    ros__parameters:
      min_elevation_deg: 0.0
daifuku_navigation:
  vi_planner:
    ros__parameters:
      waypoint_prefetch: false
```

- 各機能は `daifuku_robot:` / `daifuku_perception:` / `daifuku_localization:` /
  `daifuku_navigation:` / `daifuku_mapping:` の自分の部分木だけを読みます。
  知らないパッケージ名と、そのパッケージの設定に存在しないノード名は起動エラーです。
  既知だがその launch が使わないノードの節は適用されません
  （mapping 構成に渡した `daifuku_localization:` の節など）。
- `params_file:=` で土台を替えても、上書き先として認めるノード名は断片から決まります。
- `MID360_config.json` は ROS パラメータ形式ではないため上書き対象外です。
- 場所別 override は共通設定と異なる値だけを指定します。
  共通設定やノード既定と同じ値は再指定しません。
- `SetParameter` / `SetParametersFromFile` よりノード個別の `parameters=` が後勝ちです。
  このため override はファイルそのものをマージします。`lifecycle_bond.yaml` の注入を
  効かせるには、各断片へ同じ `bond_timeout` を追加しません。

起動ログの `params:` は土台・上書き先・生成した一時ファイルを示します。
効かないときはこのログ、ノード名、`ros__parameters` の段、ノードが宣言しているキーかを
確認します。未宣言のキーは ROS 2 が黙って無視し得ます。

## 場所と地図

任意の `site_manager` は次回起動用の場所選択を検査・保存・告知します。
機体からは自動起動せず、明示して起動した構成を切り替えません。
実行中の場所を変える場合は、対応する場所別入口を選び直して起動してください。

`overrides:=` は場所の既定を置き換えます。上書き無しは空文字ではなく
`overrides:=none` です。このとき、または `site.map` が無いときは `map:=` が必須で、
既定の場所の地図へは落としません。VTC の生成地図も `overrides:=none` を明示します。

`site.map` のパスは `daifuku_maps` の `maps/` からの相対パスか絶対パスです。

| 役 | launch 引数 | 用途 |
| --- | --- | --- |
| `navigation` | `map` | `/map`。VI の計画用。進入禁止区域を塗った地図を使える |
| `localization` | `map_loc` | `/map_loc`。実測のままの自己位置推定用 |
| `pointcloud`（任意） | `map_pcd` | `localization:=emcl3d` の PCD 地図 |
| `costmap`（任意） | — | VI の静的コスト地図 YAML。`maps/` からの相対パスのみ |

`site.map` を書くなら 2D の 2 役は同じ地図でも両方明記します。
明示した `map:=` / `map_loc:=` は、その役の宣言と同じファイルでなければ起動できません。
場所別宣言が無く `map:=` だけを渡した場合、`map_loc` はその地図を使います。
emcl2 系は別々の 2D 地図を使えます。AMCL と VI 内蔵推定は同一地図に限られます。

場所別 launch の通常起動では `vq_map_server` が trinary モードの地図を読み込み、
従来と同じ `OccupancyGrid` 型で `/map` と `/map_loc` を配信します。地図の差し替えには
launch の再起動が必要です。VTC と `autostart:=false` では従来の Nav2 map server を使います。
地図のパスは launch が直接渡すため、`map_server_loc` の設定節は追加しません。

場所別 launch の既定の自己位置推定器は EMCL3D です。仰角フィルタ後の点群を 3D 地図と照合し、
`/map_loc` は読みません。自己位置推定用の 2D 地図が決まっている場合は、RViz で実環境と
見比べられるように `/map_loc` を配信します。

既定の `emcl3d_map_source:=vq` では、launch が PCD のパスと `map_voxel_size` を
`vq_map_server_3d` に渡します。EMCL3D は圧縮地図の占有ビットを直接照会するため、
地図を点群に展開せず、点ごとの距離インデックスも作りません。距離の計算に使うのは
占有セルの中心です。`emcl3d_map_source:=pcd` で従来の方式に戻すと、セル内の点の重心を
使います。

どちらの方式でも、自己位置推定用の PCD が決まらなければ起動時にエラーになります。
同梱・配布された PCD がない場合は、計画地図と座標を合わせた PCD を `map_pcd:=` で渡します。

emcl3d の粒子の拡散は移動量に比例するので、既定のままでは静止中に粒子が散らず、
自己位置がほとんど補正されません。`min_noise_scale` で倍率に下限を設け、静止中も補正を続けます。
大きくすると静止中の推定値が揺れやすくなります。

`tsudanuma` の計画地図は順路から生成した 8.5 m の回廊です。順路を変えたら、
同じ場所の `navigation/tsudanuma-challenge_nav.yaml`（`tsudanuma-challenge_nav3_9.pgm`）を元に
`tools/maps/corridor_map.py` で再生成します。順路の座標はこの地図の原点・解像度に合わせてあり、
別の地図と共用できません。
全点の自由セル・連結性・上下方向を検算してください。点が自由セルでも回廊が壁で
分断されることがあり、この順路の半径下限は 8.0 m です。PGM の行 0 は y 最大側です。
既知の壁内 waypoint や地図閾値は
[地図の説明](../daifuku_maps/maps/tsudanuma/README.md)と
`tools/maps/verify_{map_thresholds,corridor_orientation,waypoints}.py` で確認します。

### VI の静的コスト地図（任意）

固定サイトで使う場合だけ、その場所の `overrides.yaml` の `site.map` に
`costmap: <場所>/costs.yaml` を追加します。`navigation` と `localization` の指定は
そのまま残します。VTC や既存サイトで暗黙に有効にはならず、
`extra_params_file` からも有効化できません。

`daifuku_maps/maps/<場所>/costs.yaml` は次の 3 キーだけを持ちます。

```yaml
image: costs.png
resolution: 0.05
origin: [-10.0, -5.0, 0.0]
```

`image` の相対パスはこの YAML があるディレクトリを基準にします。
画像は透過なしの符号なし 8 bit グレースケール PNG、または `maxval=255` の PGM
（P2 / P5）です。閾値処理・白黒反転・拡縮は行いません。上下の行順だけを反転し、
地図原点側から行優先で `0–255` を送ります。`0` は追加コストなし、`1–254` は
追加コスト、`255` は進入不可です。通常の占有地図の白（自由空間）とは意味が異なります。

配信側と VI は同じ名前空間で相対トピック `vi_costmap` を使います。
配信は起動時の 1 回で、Reliable / Transient Local / 深さ 1 のため後から参加した
購読者も取得できます。単独入力に対応した `vi_planner` は `/map` を読まず、
`vi_costmap` を計画地図として使います。壁や進入禁止領域はすべて `255` にしてください。
原点は `map` フレームで指定し、`yaw=0` にします。サイト起動の占有地図の配信や、
外部の自己位置推定が使う地図は変更しません。
初期版の `vi_planner` は `/map` と `vi_costmap` の両方を要求します。単独入力には
対応版の `value_iteration3` を同じ colcon ワークスペースでビルドするか、
先にビルドして underlay として読み込みます。
未対応の `vi_planner` では、コスト地図を指定した起動を拒否します。
重みだけを変える場合は `daifuku_navigation.vi_planner.ros__parameters.costmap_multiplier`
を上書きします（既定 `1.0`、有限の非負数、浮動小数点で指定）。
`map_clear_from_scan` は無効、`dwa_lethal_penalty` は `0.0` のままにします。
この設定は `map_penalty` を変更しません。地図 YAML や画像を更新したら launch を立て直します。

`tsudanuma_exp` は、この入力を使う津田沼の実験サイトです。通常の `tsudanuma` とは
別の起動入口を使います。狭い通路・停止ゾーン・蛇行区間と再生成方法は
[津田沼の実験用地図](../daifuku_maps/maps/tsudanuma_exp/README.md)を参照してください。

## コメントと設定の所有者

キー右に `# 既定 <値>: <説明>` を 1 行で書き、既定から変える理由を添えます。
「既定」はノード実装の宣言時の値、「断片」は override の重ね先の値です。
上流のサンプル設定をノード既定とは呼びません。出典は各 YAML の冒頭に置き、
値を変えたらコメントと要約も更新します。未設定キーの一覧も同じ書式で残します。

`follow`、`standalone`、`publish_tf` は launch が渡すため YAML には書きません。
`localization:=vi` は内蔵の `localizer`、それ以外は `localizer: external` と組にします。
内蔵推定では `pose_topic` が手動シードとなるため、launch が `initialpose` へ向けます。
外部推定の `mcl_pose` を入れ続けると毎回初期化されます。
名前空間を使う場合は RViz の `/initialpose` と相対名のシード入力が一致するかも確認します。
内蔵推定の `active_reloc` は密ソルバ専用で、外部推定用の場所別設定へ戻しません。

## 駆動と停止の理由

- 標準の自前ドライバは車輪径 0.200 m、トレッド 0.350 m、
  `pulses_per_revolution: 1073`（odom）と `steps_per_revolution: 447`（速度指令）を
  分けています。基板の指令とエンコーダは別単位で、径を歪めて補うと旋回を壊します。
  odom の較正は巡航帯に合わせており、全速度に一致する値ではありません。
  詳細と配線の未検証点は[ドライバ](../raspicat_driver/README.md)を参照してください。
- 自前実装の `odom_hz: 50` は I2C 負荷を抑える値です。カウンタが連続失敗すると
  `cmd_vel` 積分へ落ちるため、モータ OFF の回転指令で `/wheel/odom` が動かないか確認します。
  `publish_tf` は EKF 使用の有無から launch が決めます。
- `buzzer_pwm_channel: -1` は意図的です。GPIO19 と右モータが PWM チャネルを共有するため、
  ハード PWM にするとブザー操作で車輪が回り得ます。Pi 4 の競合指定も拒否します。
- 公式ドライバの `use_pulse_counters: false` はカウンタ I2C の固着でノードが D 状態に
  なり、再起動以外で復旧できない個体への回避です。代償は指令積分の幻の odom です。
  走行終了時に必ずゼロ指令を届けます。「Testing counters」のログは read 成功の証拠ではありません。
  公式実装は指令換算の 400 が固定なので、正しい径でも指令速度と実速度は一致しません。
- `robot/robot/raspicat.yaml` は上流設定の完全コピーです。include の外から差分を
  注入してもノード個別パラメータに負けるため、この形を取っています。

### `twist_mux.yaml` の配線と優先度

速度指令は VI → `/cmd_vel_nav` → velocity smoother → `/cmd_vel_smooth` →
twist_mux → `/cmd_vel_mux` → ドライバです。smoother 無効時は VI が `/cmd_vel_smooth` へ直接出します。
手動は `/cmd_vel_teleop` で、優先度は自律 10、手動 100、両入力の有効期限は 0.5 秒です。
両方が配信していれば手動が優先され、最後の手動指令から 0.5 秒で自律側へ譲ります。
`control.sh stop` のゼロ指令も優先されますが、ゴールは取り消さないため自律走行は再開し得ます。
ゲームパッドの teleop もゴールを取り消さず、teleop を切ると自律走行が再開します。
途中で介入してからそのまま続きを走らせるためです。やめるときはパネルで取り消します。
確実に止めるにはモータ電源を切ります。

twist_mux や発行側が止まっても、自前ドライバは最後の指令を最大 60 秒保持します。
teleop 終了時はゼロを送ってください。仲裁を外すとドライバは `/cmd_vel_smooth` を直接購読するので、
手動出力もそこに合わせます。配信元の無い `locks` は期限切れで閉じ続けるため追加しません。

## スキャン・IMU・自己位置推定

- Mid-360 のジャイロバイアスは EKF が推定しないため、起動時に静止して測ります。
  `imu_throttle` は Python 前処理の受信負荷を抑えます。`bias_samples` の時間長は
  間引き後レートで決まります。前処理・throttle が止まると、EKF は IMU 無しでも回り得ます。
- 仰角フィルタの下限は `lidar_z + 距離 × tan(min_elevation_deg)` です。
  `max_height` と `range_max` を組で確認します。仰角 5 度なら 70 m 先の下限は約 6.4 m で、
  上限がそれより低いと帯が消えます。仰角 0 度は搭載高の水平帯で、坂の床を除けません。
- `emcl2.open_space_threshold` は未宣言で効きません。`laser_min_range` /
  `laser_max_range` は毎スキャンの範囲で上書きされるため、`mid360_scan.yaml` を変更します。
  ROS 2 の EKF は `odom0_nodelay` / `imu0_nodelay` を使いません。
  `sensor_reset: false` はノード宣言値に合わせたもので、上流 README の表とは異なります。
- emcl2 の `odom_freq: 20` は TF の更新頻度も兼ねます。10 Hz のスキャンを
  同じ観測の重複チェック無しで 2 回処理するため、周期を変えると重み付けも変わります。
- emcl2 の運動モデルを小さくしすぎると粒子の多様性が失われ、ずれから戻れません。
  現在の調整値は実機未検証です。カウンタ、粒子群、`ALPHA` / `RESET`、TF 遅延を確認します。
  リサンプリング後の重み保持と観測・odom の時刻差は外部実装の問題で、設定だけでは直りません。
- `laser_likelihood_max_dist: 1.0` は地図の小さなずれを許す一方、貫通検知も鈍らせます。
  幅 2 m 未満の通路では零尤度セルが無くなり、`ALPHA: 1.000` に張り付いて
  検知が止まり得ます。その場合は幅を狭めて再確認します。
  場所別の `alpha_threshold` と `expansion_radius_orientation` も対症療法なので、
  地図を取り直したら既定へ戻して評価します。広げた尤度幅も含め、走行性能は未検証です。
- `bond_timeout: 60.0` は Pi 4 高負荷時の形成待ちを許容するためで、
  心拍停止の検知も遅くなります。非コンポジション起動も discovery/bond の失敗を避ける選択です。

## VI の行動と追従

`action_names`、`action_forward_m`、`action_rotation_deg` は同じ長さにします。
`action_costs_s` を指定する場合も同じ長さにします。共通設定では指定せず、
場所別に行動数を変えても既定の各 1 秒が行動数に合わせて使われます。
前進量と回転量は 1 手の変位であると同時に、速度指令の値です。
1 手のコストは距離に依存しないので、同じ前進速度の直進と旋回前進を揃え、
据え切りを対応する旋回前進より安くしないよう角度を揃えます。
`follow_controller: greedy` を使ってください。DWA/MPPI は速度・角速度の組を保たず、
意図した旋回半径より小さい指令を選び得ます。

行動を変えるときは次も確認します。

- velocity smoother の上限で黙ってクリップされないこと。土台の前進上限は 0.4 m/s で、
  VI の前進 0.5 を下回ります。場所別 override が上限を変えるので、実効値で確認します。
  前進と回転が別々にクリップされると旋回半径も変わります。
- 加減速の上限で基板が飽和しないこと。指令への遅れや直進の曲がりは実機で確認が必要です。
- 着地セルだけを見る遷移では 1 手より薄い壁を跳び越え得ること。
  膨張だけで安全が保証されるわけではありません。
- ゴール半径と 1 手の距離の釣合い。0.3 m 半径に 0.5 m の手では直径との差は 0.1 m です。
  ゴール半径の拡大は実距離の許容差を緩める変更です。
- 追従パッチ内に遷移が収まること。起動時の `action_forward_m is too large` を無視しません。

### ゴール到達とキャッシュ

到達判定は価値関数のゴール領域を使い、位置は `goal_margin_radius` [m]、
向きは `goal_margin_theta` [deg] で指定します。`goal_tolerance_xy` と
`goal_tolerance_deg` は廃止済みで、別の到達許容差は設定しません。

価値関数キャッシュと先読みの照合は `(x, y, 整数度の向き)` の完全一致です。
向きは 0 以上 360 未満へ正規化して整数度へ切り捨てます。同じセルやゴール領域に
収まっていても座標が異なれば別ゴールです。一致すれば solve を省き、
スキャン由来の `local_penalty` も保持します。

### 地図ごとの解像度とメモリ

| 場所 | 元の解像度 | `map_scale` | 内部解像度 | ソルバ | 場 1 本の目安 |
| --- | --- | --- | --- | --- | --- |
| `19f` | 0.05 m | 2 | 0.10 m | 密 | 約 655 MB |
| `tsudanuma` / `tsudanuma_exp` | 0.10 m | 2 | 0.20 m | compact | sink 約 679 MiB |
| `tsukuba2026` | 0.20 m | 1 | 0.20 m | compact | sink 約 5,342 MiB |

メモリ値は場の目安で、プロセス全体のピークではありません。
`map_scale` は VI 内部だけに効き、配信地図や外部推定器の解像度は変えません。
大きくすれば状態数は減りますが、1 手が跨ぐセル数も減って反復が増えるため、
solve の高速化は保証されません。計画用の自由空間を絞るほうが効く場合があります。

津田沼の2サイトは保守的に縮小します。3サイトとも従来の移動量と6°刻みの姿勢を使います。
未観測の少ない地図では `unknown_as_obstacle` は進入範囲の制限になりません。

compact の `compact_ram_limit_mb: 4096` は sink を RAM に置く閾値で、プロセス全体の上限では
ありません。`compact_sink_dir` を指定するとそちらが優先されます。自動退避先の `/tmp` は
コンテナの SD 書き込み層なので、追従周期に響きます。4 GB 機では閾値を 2048 以下へ見直すか、
速い実ディスクを明示します。密はディスク退避せず `MemAvailable` で起動可否を判定します。

`waypoint_prefetch` は EMCL3D と同時に動かすときの CPU・メモリ負荷を抑えるため、
共通設定では無効にしています。有効にする場所では場が 2 本になるため、
**4 GB 機では無効にしてください**。メモリ判定は 1 本単位で、合計 OOM は防げません。
無効化のために `overrides:=none` を使うと必要な自己位置調整まで失うので、
その場所のキーを `false` にします。一致するキャッシュがなければ 1 点目は solve を待ち、
次点も先読みが解き終わっていなければ待ちます。

`tsudanuma`、`tsudanuma_exp`、`tsukuba2026` は先読みをせず、全域の計算を終えてから追従を始めます。
`value_publish_interval_ms: -1` で計算中の全域描画を省くため、RViz に値関数や局所窓は表示されません。
つくば2026の `compact_ram_limit_mb: 5500` は値関数を RAM に置くための値です。8 GB の Pi 5 と
zram を使って確認した設定なので、走行前にホストの空きメモリを確認してください。4 GB 機ではこの設定を使わないでください。

`early_start` は compact の値バンドが地図全体を覆うと短縮になりません。
打ち切り場から外れると再 solve の間は停止します。`cut short` / `truncated` と
`dropped the truncated value function` を確認します。

### 境界帯からの脱出

共通設定の `boundary_recovery_radius_m: 2.0` は、外部自己位置で通常方策を選べないときに、
通行可能な領域へ戻る候補を探す範囲です。境界帯の脱出方策を起動時に作り、ゴールが変わっても再利用します。
2 m は移動距離の保証ではありません。通常経路や `map_penalty` は変えず、障害物・未観測セル・
静的コスト地図の進入禁止は開けません。共通設定では脱出許可マスクを配信しません。

現在のゴールへつながる出口があり、新しい `base_footprint` のスキャンで軌跡を確認できる場合だけ
低速で脱出します。機体後方のフィルターが隠す全幅 80° は未観測として扱います。
安全を確認できないときは停止します。自己位置の補正やゴールのスキップは行いません。

計画用 `/map` では占有扱いでも、現地で通行可能と確認したセルだけは、公開 launch の
`boundary_recovery_mask:=/path/to/reviewed-mask.yaml` で脱出に使えます。
`/map` と同じ原点・解像度・縦横の白黒 PGM を使い、許可セルだけを黒（値100）、それ以外を
白（値0）にします。YAML は計画地図と同じ座標情報で、`mode: trinary`、`negate: 0` とします。
通常の計画用地図や経路は変わりません。芝生・段差など通行可否が未確認の場所は許可しません。
無指定なら従来どおりで、サイト地図からマスクを自動生成しません。

### 追従窓と全域伝播

窓は capsule です。共通設定の半径は、局所計算の負荷を抑えるため前後 2.0 m・左右 1.5 m です。
共通設定では前後の伸縮を無効にしています。
楕円では前縁の横被覆が落ちるため capsule を選んでいます。形は凸を保ちます。

`scan_penalty_radius` はスキャンのヒットセル周囲へ塗る局所ペナルティの正方形の半幅 [m] です。
ノード既定は `0.1`。内部解像度でセル数へ切り上げ、`0` はヒットセルだけに塗ります。
セル数ではなくメートルで指定するため、`map_scale` を変えると塗るセル数も変わります。
`scan_penalty` はその強度で、ノード既定は `10000`、`0` はヒット由来のペナルティ注入を無効にします。
地図由来の帯は `map_penalty_radius`（既定 `0.2` m）と `map_penalty`（既定 `10000`）で別に指定します。

- `tsukuba2026`、`tsudanuma`、`tsudanuma_exp` は `map_penalty_radius: 0.0` とし、
  計画用地図の障害物セルは通行不可のまま、周囲に追加の帯を作りません。
  スキャン由来の半幅は共通設定の `0.4` m を維持します。
- 津田沼は 1 tick の移動量が変形の不感帯以下で、窓が静止形のままになり得ます。
- compact の追従パッチは伸縮上限込みの外接半径で決まり、面積に比例して増えます。
  起動ログの `follow patch` で実寸を確認します。

#### CPU 配分と更新周期

共通設定では、局所反復の CPU 配分は `local_cpu_share: 1.5`、
全域伝播の配分は `global_cpu_share: 0.2` です。
局所は有限の `local_cpu_share > 0`、広域は有限の `0 < global_cpu_share <= 1` を指定します。
局所は 1 を超えると補助スレッドで並列計算し、配分を切り上げたスレッド数を要求します。
ホストの利用可能コア数では制限せず、作業の分割数が少なければ使用スレッド数も減ります。
補助スレッドの CPU 時間も局所の配分に含みます。単位は CPU スレッド数換算の
CPU 秒/実時間秒で、`0.6` は 1 スレッドの 60%、`4.0` は 4 スレッド相当です。
全域伝播は単一スレッドで動き、`0.2` はそのスレッドの 20% です。
マシン全体の使用率ではありません。配分は独立しており、複数コアでは合計が 1 を超えても構いません。
全域伝播の有効・無効は配分ではなく、独立した `global_sweep` で切り替えます。

局所反復は有効な追従窓がある間、全域伝播は有効なゴールがあり
`global_sweep: true` の間、それぞれ制御 tick から独立して動き続けます。
収束後も再確認を続け、スレッドの実 CPU 時間を測って休止量を決めます。
初回 solve、先読み、自己位置推定、制御処理のコストはこの配分に含めません。
`control_frequency` は指令と入力処理の周期であり、局所計算の頻度や計算量を決めません。
計算本体は core の Mutex の外で実行し、作業状態の取り出しと結果の反映だけを短いロックで行います。

#### 効いているか確かめる

`global_sweep` はスキャンが変えたコストを全域へ伝播します。密はセル、compact は
タイル単位の能動集合で、変化が及ぶ範囲を更新します。無効化すると広域計画が
塞がった通路を指し続けます。実機の収束時間は未測定で、
2秒ごとの`global check (..., settled=...)`のログで確認します。

配分を変えるときは、伝播の収束時間だけでなく、実 CPU 使用量と走行中の
`/cmd_vel_mux` の周期も確認します。配分は推定器や制御処理の CPU を予約するものではありません。
`value_publish_interval_ms` は正なら定期配信、0 なら収束時のみ、負なら表示を無効化します。
全域描画は行ごとにロックを解放しますが、コピー・配信にもCPUを使うため、
周期的な停止では表示の配信を減らして切り分けます。
`cost_drawing_threshold` は全域と窓で共通の色スケールで、経路には影響しません。

窓外の `local_penalty` はそのゴールの間残ります。通れない場所を覚える反面、
スキャンの誤検知も残ります。同一ゴールの再送では消えず、異なるゴールへ切り替えると破棄されます。
通路の一部だけを塞いでも迂回できれば遠方の値はほぼ変わりません。
表示が変わらないだけで伝播の故障と判断しないでください。
