# BeltConveyorController

[English](README.md) | **日本語**

[![CI](https://github.com/Yukinari-Shibusawa/BeltConveyorController/actions/workflows/ci.yml/badge.svg)](https://github.com/Yukinari-Shibusawa/BeltConveyorController/actions/workflows/ci.yml) [![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)

## デモ

[![デモ: 3Dプリンター転用自動給水機](https://img.youtube.com/vi/6bAElQh5MVo/hqdefault.jpg)](https://www.youtube.com/watch?v=6bAElQh5MVo)

これらのライブラリで制作した、3Dプリンター転用の自動給水機の試作です（[YouTubeで見る](https://www.youtube.com/watch?v=6bAElQh5MVo)）。

## 概要

複数のベルトコンベアを登録し、ASM風の動作手順を検証・実行するC++17アプリケーションです。
既定の実行はドライランです。実機動作には`--live`と明示的な確認が必要です。

## 主な機能

- コンベアの定義ファイル登録と対話CLIでの管理
- ASM手順ファイルによる単軸移動、補間付き複数軸移動、XY/XZ円弧、待機、FOR反復、IF条件分岐
- 汎用ASMエンジン[EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage)と
  モーションAPI[MarlinController](https://github.com/Yukinari-Shibusawa/MarlinController)の利用


## 必要環境

- CMake 3.16以降
- C++17対応コンパイラ
- インターネット接続（初回のCMake設定時に、依存する
  [MarlinController](https://github.com/Yukinari-Shibusawa/MarlinController)と
  [EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage)をGitHubから自動で取得します）
- LinuxでMarlin実機を操作する場合はUSBシリアル接続

## ビルドとテスト

```sh
make build
make test
```

依存プロジェクトは自動で取得されるため、事前に手動でcloneする必要はありません。
手元のcheckoutを使う場合は、CMakeの`MARLIN_CONTROLLER_SOURCE_DIR`と
`EASY_MACHINE_LANGUAGE_SOURCE_DIR`にそのパスを指定してください。取得するバージョンを
固定する場合は`MARLIN_CONTROLLER_GIT_TAG`と`EASY_MACHINE_LANGUAGE_GIT_TAG`に
ブランチ・タグ・コミットを指定します（既定は`main`）。

## クイックスタート

次の例は実機へ接続せず、定義・手順をドライランで実行します。

```sh
./build/belt_conveyor_controller --run examples/sequence.asm --config belts.conf
```

実機運転の前に、利用ガイドに記載されたポート・軸・移動範囲・エンドストップ・非常停止を
確認してください。

## 詳細ドキュメント

- [利用ガイド](docs/USAGE.md) — 定義/手順ファイル、ASM構文、曲線、CLI、実機運転
- [開発ガイド](docs/DEVELOPMENT.md) — プロジェクト分担、ビルド、テスト、軌道計画

## 関連プロジェクト

以下のライブラリは単独でも、組み合わせても使えます。

| リポジトリ | 役割 |
|---|---|
| [ArduinoController](https://github.com/Yukinari-Shibusawa/ArduinoController) | USBシリアル経由のArduino Uno GPIO出力（デジタル・PWM・サーボ） |
| [MarlinController](https://github.com/Yukinari-Shibusawa/MarlinController) | MarlinファームウェアのG-codeによるXYZ移動 |
| **BeltConveyorController** （このリポジトリ） | ベルトコンベアの登録と動作シーケンス |
| [EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage) | 機械プログラム用のFOR/IF制御言語 |
| [MachineCoordinator](https://github.com/Yukinari-Shibusawa/MachineCoordinator) | 上記ライブラリを組み合わせて1台の機械として動かす |

## ライセンスと免責事項

[MIT License](LICENSE)で公開しています。コピー、改変、再配布、商用利用は自由です。

本ソフトウェアは現状有姿（AS IS）で提供され、動作・安全性・特定目的への適合性を含め、
いかなる保証もありません。利用は**すべて利用者自身の責任**で行ってください。
作者は、本ソフトウェアの利用または利用不能によって生じたいかなる損害（機器の破損、
けが、火災、データの損失、第三者への損害などを含む）についても責任を負いません。

モーターやポンプなどの実機を動かす場合は、可動範囲、配線、電源、非常停止を利用者自身で確認し、
人や物に危害が及ばない環境で、低速・小さな動作から試してください。
