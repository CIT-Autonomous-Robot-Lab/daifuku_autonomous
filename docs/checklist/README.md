# 実機走行チェックリスト

Raspberry Pi Cat の自律走行に使う A4 縦 2 ページのチェックリストです。1 ページ目は機体の点検から順路の確認まで、
2 ページ目は走行開始から終了までの手順です。付録では新規 PC の初回設定、操作基板の LED、ブザー音を確認できます。
詳しい手順は[自律移動](../usage/navigation.md)、[日常操作と確認](../usage/operations.md)、
[ゲームパッド](../usage/joystick.md)、[走行記録](../usage/recording.md)を参照してください。
3.3 で実機と PC の時刻が合わない場合は、[時刻ずれの対処](../usage/troubleshooting.md#raspberry-pi-と-pc-の時刻がずれる)を参照してください。
3.4 の `~/run.sh` は機体側で用意するスクリプトです。ない場合は[自律移動の手順](../usage/navigation.md#tmuxで一式を起動する)で起動してください。

ビルドには LuaLaTeX、日本語組版用の LuaTeX-ja（`ltjsarticle`）と原ノ味フォント、`geometry`、`xcolor` が必要です。
リポジトリルートで次を実行すると、PDF を生成して開きます。

```sh
make -C docs/checklist
xdg-open docs/checklist/checklist.pdf
```
