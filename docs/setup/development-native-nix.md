# Nixで開発環境を用意する

NixOSの開発PCで、Dockerを使わずに`daifuku_autonomous`をビルドし、ROS 2やRVizを使う手順です。
機体側はこれまでどおり起動し、PCからROS 2ネットワークに接続します。

## Nixシェルを開く

Nixを使えるPCで、このリポジトリのルートから実行します。

```bash
nix-shell
```

`shell.nix`がROS 2 Humble、RViz、colcon、Rustのツールチェーン、Livox SDK2を用意します。
別のROS環境を読み込んでいないターミナルで開いてください。`/opt/ros/humble/setup.bash`は読み込みません。
Nixシェルは起動時に`install/local_setup.bash`があれば自動で読み込みます。

direnvを設定済みなら、同梱の`.envrc`を確認してからリポジトリのルートで`direnv allow`を実行すると、
以降はディレクトリに入るときにNix環境を読み込みます。環境の不一致を切り分けるときは
`nix-shell`を開き直して確認してください。

## 外部パッケージを取得する

初回はNixシェル内で、リポジトリのルートから次を実行します。
`daifuku_autonomous.repos`に書かれた取得先はルートからの相対パスなので、`vcs import`の引数は`.`です。

```bash
vcs import . < daifuku_autonomous.repos
```

LivoxドライバはROS 2用のマニフェストとlaunchファイルを別名で同梱しています。
初回と、ドライバの取得版を切り替えたあとに、ROS 2用のファイルを配置します。

```bash
cp --remove-destination src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml
mkdir -p src/livox_ros_driver2/launch
cp src/livox_ros_driver2/launch_ROS2/* src/livox_ros_driver2/launch/
```

## ビルドする

CMake、Python、Rustのパッケージを1回の`colcon build`で依存順にビルドします。
次の一覧に`vi_planner`がなければ、外部パッケージの取得結果を確認してください。

```bash
colcon list --base-paths src
colcon build --base-paths src --symlink-install \
  --cargo-args --profile release \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
```

`install/local_setup.bash`は、いま開いているNix環境にビルド結果だけを重ねます。
`shell.nix`を変えたり、DockerとNixで同じ作業ツリーを使い回したりすると、以前の環境のパスが
`build/`や`install/`に残ります。その場合は古い生成物を整理してから、Nixシェルを開き直して
ビルドしてください。再ビルドが必要な変更は[日常操作](../usage/operations.md#設定変更を反映する)を参照してください。

## 機体との接続とRVizを確認する

`shell.nix`の既定は`ROS_DOMAIN_ID=90`、`ROS_LOCALHOST_ONLY=0`です。
機体側で別のドメインを使っている場合は、Nixシェルを開いたあとでPCの`ROS_DOMAIN_ID`をそろえてください。
機体側のノードを起動した状態で、PCからトピックが見えるか確認します。

```bash
ros2 topic list --no-daemon
```

機体が見えない場合は[ROS 2ネットワーク](network.md)を参照してください。
RVizは開発PCのデスクトップ上のターミナルから、同じNix環境で起動します。

```bash
rviz2 -d src/daifuku_bringup/rviz/navigation.rviz
```

パネルが見つからない場合は、ビルド結果を読み込んだ状態で
`ros2 pkg prefix daifuku_waypoint_manager`が作業ツリー内の`install/`を指すか確認します。
自律移動や地図作成の起動手順は[利用ガイド](../usage/README.md)を参照してください。
