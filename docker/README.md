# Docker環境

用途の違う2つのDocker環境と、その共通部分を置いています。

| ディレクトリ | 用途 | 詳細 |
|---|---|---|
| [`raspberrypi/`](raspberrypi) | 実機Raspberry Pi（`arm64`）とPC（`amd64`）で動く実機向けヘッドレス環境。RVizは含まない | [README](raspberrypi/README.md) / [Docker環境](../docs/setup/docker.md) |
| [`dev/`](dev) | PC側の開発環境。ROS 2 HumbleとGUI（RViz・rqt） | [README](dev/README.md) / [GUI付き開発コンテナ](../docs/setup/development-container.md) |
| `common/` | 両方が使う共通部分（後述） | — |

2つは排他ではありません。実機で`raspberrypi/`を動かし、同じLAN上のPCで`dev/`から
RVizで見る、というのが通常の使い方です。`ROS_DOMAIN_ID`の既定はどちらも`90`です。

依存はルートの`shell.nix`でホストと共有します。Docker内でNix環境を実現し、
最終イメージにはその依存だけを取り出します。ホストにNixを入れる必要はありません。
実機用はRViz・rqtを追加しないプロファイル、開発用はそれらを加えたプロファイルです。
依存を追加するときは`shell.nix`を編集し、イメージを作り直します。

ワークスペースをコンテナ内でビルドする入口は維持しています。
サイズよりビルド時間を優先し、Rust・LLVM/Clang・Mesa・PCL・SuiteSparseは
固定版の既定パッケージを使います。設定の上書きによる再コンパイルを避け、
公開バイナリキャッシュを再利用します。
Humbleのpytest互換修正は、この環境へ載せるlaunch_testingだけに限定します。
ROS全体の依存を差し替えてキャッシュを無効にしないためです。

取得・コンパイル済みのNixストアとDBは、ベースイメージとCPUアーキテクチャごとの
ビルドキャッシュに一緒に保持します。同時更新はロックで防ぎます。
このキャッシュは最終イメージへ入れず、実現した依存だけをコピーします。
同じ内容のファイルはhardlinkで共有し、コピー先でも出力間の共有を保ちます。
取得通信はHTTP/1.1に固定します。未取得の依存を一括取得するときに起きる
接続エラーは、Dockerの既定ネットワークでは解消を確認できていません。

## CI用のamd64イメージの再利用

Docker CIでは、Dockerfileに渡す全ファイルのハッシュでGHCRのCI用イメージを選びます。
取得できない場合は従来どおりビルドします。どちらの場合も、現在のコミットで
ワークスペースの全体ビルドと偽ロボットE2Eを実行します。
未登録のイメージをGHCRに登録するのは、これらの検証が成功した`main`のpushだけです。
CI用のパッケージは実機用のARM64イメージとは別です。

## Raspberry Pi用イメージの公開

通常CIがすべて成功すると、`main`更新時にGitHub Actionsのarm64ランナーで
実機用のCPU版とVulkan版をビルドし、GHCRへ公開します。QEMUでの代行ビルドは使いません。
各イメージで`build-workspace`が成功してからpushします。Vulkan版ではEMCL3Dを
Vulkan有効でビルドし、Vulkanローダーにリンクされていることも確認します。

公開先は`ghcr.io/cit-autonomous-robot-lab/daifuku_autonomous`です。

| 構成 | `main`用タグ | コミット固定タグ |
|---|---|---|
| CPU版 | `arm64` | `sha-<40桁のコミットSHA>-arm64` |
| Pi 5 Vulkan版 | `arm64-vulkan` | `sha-<40桁のコミットSHA>-arm64-vulkan` |

PR実行では公開せず、手動公開は次の入口を使います。

```bash
gh workflow run ci.yml --ref main -f publish_arm64=true
```

`--ref`で別のブランチを選ぶ場合はSHAタグだけを公開し、`main`用タグを更新しません。
イメージは依存環境です。実機では従来どおりソースをマウントしてビルドします。
GHCRのパッケージが非公開の場合は、取得側で`read:packages`権限の認証が必要です。

Pi 5でVulkan用のCompose構成を使っている場合は、Vulkan版を取得して既存のローカルタグに付けます。

```bash
docker pull ghcr.io/cit-autonomous-robot-lab/daifuku_autonomous:arm64-vulkan
docker tag ghcr.io/cit-autonomous-robot-lab/daifuku_autonomous:arm64-vulkan daifuku-autonomous:humble-vulkan
```

## common/

| ファイル | 使う側 | 内容 |
|---|---|---|
| `entrypoint.sh` | 両イメージ | `/ros_entrypoint.sh`として入る。ROS 2と、存在するオーバーレイを読み、**前回の`docker exec`の残骸を止めてから**コマンドを実行する |
| `build-nix-environment.sh` | 両イメージのビルド | 固定したNix依存を取り出し、ビルド用のダウンロード・中間生成物を最終イメージから分離する |
| `lib/compose.sh` | ホスト側のbashスクリプト | Docker CLIへの到達手段の決定とCompose呼び出し。dot-sourceして使う |

ワークスペースは`install/local_setup.bash`でNix環境へ重ねます。
過去の`setup.bash`が記録した古いROS環境へ戻らないようにするためです。
初回ビルド前は存在しないオーバーレイを飛ばし、ビルドコマンドでは旧installを読みません。

`lib/compose.sh`への相対パスは呼び出し元の深さによって変わるので、各スクリプトが
`BASH_SOURCE`から組み立てます。

### 前回の残骸を止める

`docker compose exec`で立てたlaunchは、**クライアントがSIGINTを届けないまま死ぬと
走り続けます**。tmuxのペインを閉じた、sshが切れた、端末ごと落とした場合で、
コンテナのPID 1に引き取られたまま残ります。ROSは同じ名前のノードを何個でも
立てられるので、気づかないまま`navigation`や`mapping`が二重三重に走り、
**エラーも警告も出ないままCPUだけが減ります**（2026-08-05の実機で3組が重なり
load 12。3つの`elevation_filter`が同じ`/livox/lidar`を読んで1コア半を食っていた）。

そこで`entrypoint.sh`は、コマンドを実行する前に残骸を止めます。見分けは`PPid`で
つきます — `exec`の木はそれぞれ独立したセッションで、リーダの`PPid`は0
（親がPID名前空間の外）。`exec`が死ぬと1へ付け替わるので、**`PPid`が1のものが
残骸**です。コンテナ自身のcommandはセッション1なので外れ、`ros2`デーモンだけは
自分で`setsid`するため名指しで除いてあります。止めるのはプロセスグループ単位
（`kill -- -<pgid>`）なので、リーダが先に死んでいても木ごと落ちます。

止めたものは必ずログに出ます。`docker exec -d`で意図的に離した木を残したい場合は
`DAIFUKU_NO_REAP=1`を渡してください（`-d`のプロセスは`PPid`が0のままなので、
通常はこの指定は要りません）。

あわせて`ros2`と`raspicat`は`init: true`（PID 1をtiniにする）です。`sleep infinity`も
`ros2 launch`も引き取った孤児を`wait`しないので、これが無いと**ゾンビが永久に
溜まります**。tiniは回収するだけで、生きたまま残る木のほうは上の仕組みが止めます。

Windows側（`dev/tools/windows/`）はPodman固有の処理が主で`raspberrypi/`側に対応物が
ないため、共通化せず`dev/tools/windows/common.ps1`にまとめています。

## Composeプロジェクト名

どのComposeファイルも`name:`を明示し、ディレクトリを動かしても同じ
プロジェクトとして扱います。実機用・開発用とも、リポジトリ全体を1つの
bind mount で渡します。名前付きボリュームは使わず、生成物はホストの
リポジトリ直下の `build/`・`install/`・`log/` に保存します。

| Composeファイル | プロジェクト名 |
|---|---|
| `raspberrypi/compose.original.yaml` | `daifuku-autonomous` |
| `raspberrypi/compose.rt.yaml` | `daifuku-autonomous` |
| `dev/compose.yaml` | `daifuku-raspicat-dev` |

`raspberrypi/`の2つは本体ドライバ違いの断片で、共通部分（`compose.common.yaml`）
と**2つ重ねて**使います（`COMPOSE_FILE`にコロン区切りで並べる。commonが先）。
ドライバを替えても同じプロジェクトとホストの成果物を使います。

かつては入口側が`compose.common.yaml`を`include:`していましたが、Compose 2.40は
includeした側のサービスの上書きを`services.raspicat conflicts with imported
resource`で拒みます（2026-09-02にPi 5 + compose 2.40.3で判明）。**戻さないこと。**
