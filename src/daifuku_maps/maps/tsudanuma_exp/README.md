# 津田沼の蛇行コスト地図

```bash
ros2 launch daifuku_bringup navigation.tsudanuma_exp.launch.py
```

VIP は `/vi_costmap` だけで計画します。表示用の `/map` と自己位置推定用の地図・PCDは
[通常の津田沼](../tsudanuma/README.md)と同じです。既存の地図とウェイポイントは変更しません。

コスト地図は既存の計画用回廊と同じ原点・解像度です。元の `free_thresh` で
自由と判定されたセルだけに画素値 `0–20` を割り当て、残りは進入不可の `255` を維持します。
VIP では `costmap_multiplier: 3.0` により `0–60` になります。

蛇行は既存順路 v1.2 の `waypoint_1`–`waypoint_2` の中ほど 60 m にだけ入れています。
幅 0.70 m の谷底をコスト `0` とし、基線から振幅 0.90 m、6 m 周期で 10 回振ります。
谷の中心から左右 1.55 m で `60` になるよう、谷底の外側を二次曲線で補間します。
区間両端の 3 m では通常のコスト `3` に戻します。旧試験区間には蛇行を入れません。

リポジトリのルートから画像を再生成できます。

```bash
uv run tools/maps/tsudanuma_exp_costmap.py
```
