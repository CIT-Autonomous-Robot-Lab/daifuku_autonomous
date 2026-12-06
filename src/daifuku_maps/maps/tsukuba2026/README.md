# tsukuba2026

`20261122.zip` の0.05 m原図を [source/tsukuba2026](../../source/tsukuba2026/) に置く。
`tsukuba2026_localization_005m.*` は未編集、`tsukuba2026_navigation_005m.*` は編集済みの原図。
原図は地図の生成用で、ROSパッケージにはインストールしない。
それぞれ4×4セルの最小画素値で0.20 mへ縮小し、障害物を残す。実寸と原点は保つ。
比較用の0.30 m版は、編集済みの0.05 m原図から直接、6×6セルの最小画素値で縮小する。
縮小倍率で割り切れない端は白（255）で補ってから縮小した。
XCFは編集用なので配置しない。
PGMはGit LFSで管理する。取得時はGit LFSを導入して`git lfs pull`を実行する。

| 用途 | ファイル |
| --- | --- |
| 計画用 `/map`（車道側、0.15 m、v1.3） | `tsukuba2026_navigation_roadway_side_only_015m_v1.3.yaml` / `.pgm` |
| 旧0.15 m計画地図（v1.2） | `tsukuba2026_navigation_roadway_side_only_015m_v1.2.yaml` / `.pgm` |
| 旧0.15 m計画地図（v1.1） | `tsukuba2026_navigation_roadway_side_only_015m_v1.1.yaml` / `.pgm` |
| 旧0.15 m計画地図（v1.0、ファイル名は従来どおり） | `tsukuba2026_navigation_roadway_side_only_015m.yaml` / `.pgm` |
| 従来の計画地図（0.20 m） | `tsukuba2026_navigation_020m.yaml` / `.pgm` |
| 2D自己位置推定用 `/map_loc`（0.20 m） | `tsukuba2026_localization_020m.yaml` / `.pgm` |
| 比較用の計画地図（0.30 m） | `tsukuba2026_navigation_030m.yaml` / `.pgm` |
| 車道側の計画用地図（0.30 m） | `tsukuba2026_navigation_roadway_side_only_030m.yaml` / `.pgm` |
| 経路線に沿うコスト地図（0.30 m） | `tsukuba2026_path_costmap_030m.yaml` / `.png` |
| 車道側の原図・経路線（0.05 m） | `tsukuba2026_navigation_roadway_side_only_005m.pgm` / `tsukuba2026_path_centerline_005m.pgm` |
| EMCL3D自己位置推定用 | `tsukuba2026.pcd` |
| 試験用順路（v1.3、2026-12-05） | `../../waypoints/waypoints_tsukuba2026_v1.3.yaml` |
| 一時停止帯（0.15 m、v1.3） | `tsukuba2026_stop_bands_015m_v1.3.pgm` |
| 従来の順路 | `../../waypoints/waypoints_tsukuba2026_v1.1.yaml`（旧版は`_v1.0`） |

0.20 m版は3617 × 2151セル、0.30 m版は2411 × 1434セル。原点は共通で`[-239.888, -81.802, 0.0]`。
Pi 5のセンサー再生試験では、従来の0.20 m計画地図でv1.1の隣接14区間すべてで経路を計算できた。
従来の順路のv1.0は以前に提供された24点、v1.1は`20261122.zip`の`waypoints.yaml`の
15点（うち停止点12点）で、どちらも提供されたまま配置する。
以前のGLIM地図・市役所参照経路とは座標が異なるため共用しない。

0.15 mのv1.3は、12月6日に受領した `map_20261205_01.pgm` から3×3画素の最小値で縮小した。
同名の旧候補とは内容が異なる。原図のSHA-256は `b8b01e804fb7f6bfa39a5a2ad089ff21873499b9b94e52eebd5fc1707dc3dedd`。
v1.2は `map_20261205_04.pgm` を同じ方法で縮小した。
v1.1は `map_20261205_03.pgm`、v1.0は `map_20261205_02.pgm` を同じ方法で縮小した。このv1.0の原図は
`20261204.zip` の `tsukuba2026_navigation_車道側のみ.pgm` と同一で、
SHA-256は `698bd1670ebaea916ccb176154960fd60d48e6266223b5e39e0b1c7f1cdaa1d7`。
リポジトリ内の `tsukuba2026_navigation_roadway_side_only_005m.pgm` とは別の原図。
試験地図は4,822 × 2,868セルで、元の原点と閾値を保つ。VIは `map_scale: 1` で使う。
別添の経路線・停止帯はこの地図に混ぜていない。

12月5日提供の3点は座標・姿勢を変えずに収録し、試験地図では3点とも自由セルに入る。
v1.0では、既定値と現地調整値の両方で静止計画を試し、WP0→WP1 は成功、WP1→WP2 は `NoAction` だった。
全区間の走行や停止帯での停止は未検証のため、走行用としては使用しない。

### 一時停止帯

v1.3は `stop_bands_fix_WIP.pgm` から、5〜85の5刻みの番号だけを抽出して同じ原点・範囲の
0.15 mに縮小した。0と中間色は停止番号にせず、白（255）として扱う。
旧版のv1.2は `stop_bands_inverse.pgm` を各3×3画素の最小値で縮小し、白を除いて全帯に5を加えた。
17個の帯の値は5、10、…、85で、複数の番号が同じセルに重なる箇所はない。
計画地図や自己位置推定用地図には混ぜない。

固定サイト起動では `site.map.stop_zones` からこのマスクを読み込む。
つくば2026では `max_stop_step: 5` を使う。ゲートは最初の正の番号で停止し、
以後は最後に停止した番号より大きく、差が5以下の帯だけで停止する。
比較経路は番号が前後するため、
参考経路のように `45 → 40 → 50` と通ると40では停止しない。
実走行に使う前に、採用する経路で停止帯を通る順番と停止姿勢を確認する。

### 既存の比較地図

車道側の地図も同じ原点を使い、0.05 m 原図を 6×6 セルの最小画素値で 0.30 m に縮小した。
`tsukuba2026_path_centerline_005m.pgm` は白地に描かれた経路線で、占有地図やウェイポイントではない。
コストは、原図から抽出した中心線の最寄りセルまでの直線距離を 0.30 m 単位で切り捨てて決める。
距離 0〜5 セルのコストは順に `0, 0, 6, 21, 42, 60` とする。
5 セル以遠は `60` のままとし、車道側地図で通行不可のセルは `255` とする。
倍率 1.0 の VI では、追加コスト 1 は 1 秒相当であり、実際に待機する時間ではない。
車道側の0.30 m地図では v1.1 の `waypoint_9` が障害物セルに入り、`waypoint_6`、
`waypoint_10`、`waypoint_11` は主経路と別の自由領域にあるため、0.30 m地図とコスト地図はこの起動では使わない。
両地図の再生成はリポジトリのルートで `uv run tools/maps/tsukuba2026_path_costmap.py` を実行する。

PCDは`C:\Users\nop\Downloads\tsukuba2026.pcd`から取得し、このディレクトリへ
`tsukuba2026.pcd`として配置する。PCDはGitに含めない。
SHA256は`7f9c38e7a16efedd7fea258b886cc0086e46a5b9e90bf85f9d949c34d2740cb1`。
2D地図とPCDの座標整合と、機体での走行は未確認。

地図を配置した後、UbuntuまたはDockerで`daifuku_maps`を再ビルドする。

```bash
ros2 launch daifuku_bringup navigation.tsukuba2026.launch.py
```

自己位置推定の既定はEMCL3D。元の2D地図でEMCL2を使う場合は
`localization:=emcl2`を指定する。
順路を確認するときは `daifuku_maps` の `waypoints/waypoints_tsukuba2026_v1.3.yaml` を明示して読み込む。
