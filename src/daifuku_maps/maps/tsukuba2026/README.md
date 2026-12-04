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
| 計画用 `/map`（0.20 m） | `tsukuba2026_navigation_020m.yaml` / `.pgm` |
| 2D自己位置推定用 `/map_loc`（0.20 m） | `tsukuba2026_localization_020m.yaml` / `.pgm` |
| 比較用の計画地図（0.30 m） | `tsukuba2026_navigation_030m.yaml` / `.pgm` |
| 車道側の計画用地図（0.30 m） | `tsukuba2026_navigation_roadway_side_only_030m.yaml` / `.pgm` |
| 経路線に沿うコスト地図（0.30 m） | `tsukuba2026_path_costmap_030m.yaml` / `.png` |
| 車道側の原図・経路線（0.05 m） | `tsukuba2026_navigation_roadway_side_only_005m.pgm` / `tsukuba2026_path_centerline_005m.pgm` |
| EMCL3D自己位置推定用 | `tsukuba2026.pcd` |
| 順路 | `../../waypoints/waypoints_tsukuba2026_v1.1.yaml`（旧版は`_v1.0`） |

0.20 m版は3617 × 2151セル、0.30 m版は2411 × 1434セル。原点は共通で`[-239.888, -81.802, 0.0]`。
VIは`map_scale: 1`で0.20 mをそのまま使う。Pi 5のセンサー再生試験ではv1.1の隣接14区間すべてで経路を計算できた。
順路は2版ある。v1.0は以前に提供された24点、v1.1は`20261122.zip`の`waypoints.yaml`の
15点（うち停止点12点）で、どちらも提供されたまま配置する。
以前のGLIM地図・市役所参照経路とは座標が異なるため共用しない。

車道側の地図も同じ原点を使い、0.05 m 原図を 6×6 セルの最小画素値で 0.30 m に縮小した。
`tsukuba2026_path_centerline_005m.pgm` は白地に描かれた経路線で、占有地図やウェイポイントではない。
コストは、原図から抽出した中心線の最寄りセルまでの直線距離を 0.30 m 単位で切り捨てて決める。
距離 0〜5 セルのコストは順に `0, 0, 6, 21, 42, 60` とする。
5 セル以遠は `60` のままとし、車道側地図で通行不可のセルは `255` とする。
倍率 1.0 の VI では、追加コスト 1 は 1 秒相当であり、実際に待機する時間ではない。
車道側の地図では v1.1 の `waypoint_9` が障害物セルに入り、`waypoint_6`、
`waypoint_10`、`waypoint_11` は主経路と別の自由領域にあるため、どちらも通常起動にはまだ使わない。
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
順路ファイルは`daifuku_maps`の`waypoints/waypoints_tsukuba2026_v1.1.yaml`を明示して読み込む。
