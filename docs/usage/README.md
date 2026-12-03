# 利用ガイド

セットアップ済みの Raspberry Pi Cat で、目的に合う手順を選んでください。

- 保存済みの地図で走る: [自律移動](navigation.md)
- 新しい地図を作る: [地図作成](mapping.md)
- 実機を走らせる前に手順を確認する: [実機走行チェックリスト](../checklist/README.md)
- 起動状態を確認する、または作業を終える: [日常操作と確認](operations.md)

操作方法や設定、仕組みを確認するためのページです。

- [操作パネル（rqt）](control-panel.md)
- [ゲームパッドで操作する](joystick.md)
- [設定リファレンス](configuration.md)
- [構成とパッケージ](architecture.md)
- [走行を記録して再生する](recording.md)
- [トラブルシューティング](troubleshooting.md)

## 起動前の安全確認

- 周囲に人や障害物がなく、走行区域を確保している
- 緊急停止スイッチをすぐ操作できる
- 速度指令（遠隔操作は`/cmd_vel_teleop`）の並進・旋回方向が機体と一致する
- オドメトリとTFに大きな飛びや遅延がない
- 別の PC から操作する場合は [PC と Raspberry Pi の時刻](troubleshooting.md#raspberry-pi-と-pc-の時刻がずれる)が合っている
- LiDARの障害物が正しい位置に表示される
- 地図と実環境が一致する

## コマンドの読み替え

各ページでは、コンテナ内で実行する`ros2 ...`を基本形として記載します。
軽量Docker環境のホスト側から実行するときは、次の形に読み替えます。
`use_rviz`の既定は`false`でRVizは起動しないため、追加の指定は要りません。

```bash
docker compose exec ros2 \
  /ros_entrypoint.sh ros2 ...
```

**`docker compose`は必ずリポジトリルートで実行します。** 使用するComposeファイルは
リポジトリルートの`.env`（`COMPOSE_FILE`）で指定するため、別のディレクトリで実行すると
`no configuration file provided`で止まります。`.env`が無ければ`.env.example`から
作ってください（[Docker環境](../setup/docker.md#ビルドと起動)）。

コマンドが長くなる場合は、先にコンテナのシェルへ入ったほうが扱いやすくなります。

```bash
bash tools/enter-shell.sh
```

モーター電源、遠隔操作、状態確認は`tools/control.sh`にまとめています。

```bash
bash tools/control.sh status
bash tools/control.sh teleop keyboard
```

一覧は[日常操作と確認](operations.md#controlshで操作する)を参照してください。
