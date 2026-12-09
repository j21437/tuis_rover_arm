# tuis_rover_arm

アーム開発用リポジトリです。

## フォルダ構成

現在の主なフォルダ構成です。CADデータやSTLファイルは多数あるため、以下ではフォルダと代表的なファイルを示しています。

```text
tuis_rover_arm/
├── README.md
├── Git操作.md
├── アーム要件一覧.md
├── Robot_arm_stl/
│   ├── 印刷済み/
│   ├── tuis_rover_arm_prototype_v9/
│   │   └── 印刷済み/
│   └── tuis_rover_arm_prototype_v10/
├── docs/
│   ├── cycloidal_reducer_specification.md
│   ├── memo.md
│   ├── アーム打ち合わせ資料_1118.md
│   ├── アーム構成たたき台_v2.md
│   ├── アーム構成たたき台_v3.md
│   └── 部品リスト.md
├── prototype/
│   ├── arm_J2J3_order_package_rev6/
│   │   ├── README.md
│   │   ├── arm_J2J3_BOM_MISUMI_meviy.xlsx
│   │   └── meviy_STEP/
│   ├── arm_v12/
│   │   ├── meviy_STEP/
│   │   ├── J2_adapter_update_2026-12-09/
│   │   │   ├── meviy_STEP/
│   │   │   └── print_STL/
│   │   └── arm_print_prototype_2026-12-09/
│   │       └── arm_print_prototype/
│   │           └── STL_print_orient/
│   ├── tuis_rover_arm_prototype_v9/
│   ├── tuis_rover_arm_prototype_v10/
│   │   ├── GEAKB2.5-20-20-A-20N_STEP/
│   │   └── GEAKB2.5-40-20-A-20N_STEP/
│   └── アーム構成たたき台_v9/
└── test/
    ├── nema23_test/
    │   └── main/
    └── rs_controller/
        └── rs04_ctrl/
            ├── firmware/
            └── pc/
                ├── logs/
                ├── static/
                └── tests/
```

- `Robot_arm_stl/`：3Dプリント用STLデータを、印刷済みデータやプロトタイプのバージョンごとに保存します。
- `docs/`：設計メモ、打ち合わせ資料、部品リストなどのMarkdown資料をまとめます。
- `prototype/`：試作機ごとのCADデータや発注用データをまとめます。`arm_v12/` には加工用データや印刷向けデータがあります。
- `test/`：モーター・コントローラーなどの動作確認用プログラム、ファームウェア、ログを保存します。
- ルート直下：リポジトリの説明、Git操作ガイド、アーム要件一覧を配置しています。
- Pythonの仮想環境など、ローカルで生成される環境ファイルはリポジトリに含めません。

## はじめに

### 必要なもの

- Git
- Visual Studio Code
- VS Code の拡張機能「GitHub Pull Requests」

リポジトリを初めて使う場合は、ターミナルで次のコマンドを実行します。

```bash
git clone https://github.com/j21437/tuis_rover_arm.git
cd tuis_rover_arm
code .
```

すでにリポジトリをクローンしている場合は、VS Code でリポジトリフォルダーを開きます。

### URL一覧

- [Jira プロジェクト管理](https://tuis-trc-urc.atlassian.net/jira/software/projects/TRCURC/list?jql=project+%3D+TRCURC+ORDER+BY+cf%5B10019%5D+ASC&atlOrigin=eyJpIjoiYTkwYWJhOWUyZTM5NDY4OTgyZTYzMmRiMTk1NTMwN2IiLCJwIjoiaiJ9)
- [fusion　アーム用プロジェクト](https://myedu39157.autodesk360.com/g/projects/202611081166885351/data/dXJuOmFkc2sud2lwcHJvZDpmcy5mb2xkZXI6Y28uakUwUlVrby1SUWl0R3QwNjR2OVdyQQ)



