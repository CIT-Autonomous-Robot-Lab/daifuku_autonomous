# 津田沼の蛇行コスト地図

```bash
ros2 launch daifuku_bringup navigation.tsudanuma_exp.launch.py
```

VIP は `/vi_costmap` だけで計画します。表示用の `/map` と自己位置推定用の地図・PCDは
[通常の津田沼](../tsudanuma/README.md)と同じです。既存の地図とウェイポイントは変更しません。

コスト地図は既存の計画用回廊と同じ原点・解像度です。元の `free_thresh` で
自由と判定されたセルだけを `1–254` とし、残りは進入不可の `255` にします。
VIP の `costmap_multiplier` は `1.0` です。

既存順路 v1.2 の WP2 と WP3 の間で、地図座標の y=−38〜22 m に蛇行を入れています。
幅 0.70 m の低コスト帯は WP2–WP3 を結ぶ線から最大 0.90 m 横に振れ、
6 m 周期で 10 回往復します。帯から横に離れるほどコストを上げ、
両端の 3 m で通常のコスト `1` に戻します。WP9–WP10 には蛇行を入れていません。

リポジトリのルートから画像を再生成できます。

```bash
uv run tools/maps/tsudanuma_exp_costmap.py
```
