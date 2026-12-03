# 実機走行チェックリスト

Raspberry Pi Cat の自律走行に使う A4縦2ページのチェックリストです。1ページ目は機体の点検から順路の確認まで、2ページ目は走行開始から終了までと付録（新規PCの初回設定、操作基板のLED）です。
詳しい手順は[自律移動](../usage/navigation.md)、[日常操作と確認](../usage/operations.md)、
[ゲームパッド](../usage/joystick.md)、[走行記録](../usage/recording.md)を参照してください。

ビルドには LuaLaTeX、日本語組版用の LuaTeX-ja（`ltjsarticle`）と原ノ味フォント、`geometry`、`xcolor` が必要です。
リポジトリルートで次を実行すると、PDF を生成して開きます。

```sh
make -C docs/checklist
xdg-open docs/checklist/checklist.pdf
```
