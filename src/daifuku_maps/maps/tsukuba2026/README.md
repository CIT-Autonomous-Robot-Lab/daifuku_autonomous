# tsukuba2026

2026-11-22に提供された0.05 mの地図（`20261122.zip`）を使う。
元画像・編集画像を4×4セルの最小画素値で0.2 mへ縮小し、障害物を残す。実寸と原点は保つ。
計画用は編集済みの0.05 m原図から直接、6×6セルの最小画素値で0.30 mへ縮小する。
縮小倍率で割り切れない端は白（255）で補ってから縮小した。
XCFは編集用なので配置しない。
PGMはGit LFSで管理する。取得時はGit LFSを導入して`git lfs pull`を実行する。

| 用途 | ファイル |
| --- | --- |
| 計画用 `/map` | `tsukuba2026_modified_030m.yaml` / `tsukuba2026_modified_030m.pgm` |
| 編集地図の0.20 m版（参照用） | `tsukuba2026_modified.yaml` / `tsukuba2026_modified.pgm` |
| 2D自己位置推定用 `/map_loc` | `tsukuba2026.yaml` / `tsukuba2026.pgm` |
| EMCL3D自己位置推定用 | `tsukuba2026.pcd` |
| 順路 | `../../waypoints/waypoints_tsukuba2026_v1.1.yaml`（旧版は`_v1.0`） |

0.20 m版は3617 × 2151セル、0.30 m版は2411 × 1434セル。原点は共通で`[-239.888, -81.802, 0.0]`。
VIは`map_scale: 1`で0.30 mをそのまま使う。Piの隔離試験ではv1.1の15点中13点で経路が出た。
`waypoint_6 → waypoint_7` と `waypoint_7 → waypoint_8` は `LoopDetected` で経路が出ていない。
順路は2版ある。v1.0は以前に提供された24点、v1.1は`20261122.zip`の`waypoints.yaml`の
15点（うち停止点12点）で、どちらも提供されたまま配置する。
以前のGLIM地図・市役所参照経路とは座標が異なるため共用しない。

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
