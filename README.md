# tuis_rover_arm

アーム開発用リポジトリです。

# ロボットアーム開発スケジュール

## 開発目標

- 2026年12月末：J1～J3機構検証、J4・Gripper設計完了
- 2027年1月15日：ハードウェア開発完了
- 2027年1月末：基本制御システム完成
- 2027年2月末：ROS 2統合・遠隔操作・性能評価
- 2027年3月末：競技タスク・自律制御・実用化

## ガントチャート

```mermaid
%%{init: {"gantt": {"topAxis": true}}}%%
gantt
    title ロボットアーム開発スケジュール
    dateFormat YYYY-MM-DD
    axisFormat %m/%d

    section J1-J3 試作
    J2機構印刷           :j21, 2026-12-10, 4d
    J3機構印刷           :j31, 2026-12-10, 6d
    J2組み立て           :j22, after j21, 2d
    J2機構検証           :j23, after j22, 1d
    J2単体実験 2.5kg目標 :j24, after j23, 2d
    J3組み立て           :j32, after j31, 3d
    J3機構検証           :j33, after j32, 1d
    J3単体実験 2.5kg目標 :j34, after j33, 2d
    J1組み立て・検証     :2026-12-18, 6d
    設計修正・再試験     :2026-12-21, 5d
    J1-J3統合動作検証    :2026-12-26, 6d

    section J4・Gripper
    J4機構検討           :2026-12-10, 10d
    J4 CAD設計           :2026-12-20, 12d
    Gripper機構検討      :2026-12-10, 10d
    Gripper CAD設計      :2026-12-20, 12d
    J4部品製作           :2027-01-01, 4d
    J4組み立て           :2027-01-05, 2d
    J4単体実験           :2027-01-07, 2d
    Gripper部品製作      :2027-01-01, 5d
    Gripper組み立て      :2027-01-06, 2d
    Gripper単体実験      :2027-01-08, 2d

    section 金属化
    金属部品選定・強度計算 :2026-12-10, 10d
    金属部品発注・調達     :2026-12-20, 15d
    J2金属部品交換         :2027-01-04, 3d
    J3金属部品交換         :2027-01-04, 3d
    J2単体荷重実験         :2027-01-07, 4d
    J3単体荷重実験         :2027-01-07, 4d

    section PCB・電子回路
    要求仕様整理         :2026-12-10, 4d
    回路図設計           :2026-12-14, 5d
    PCBレイアウト設計    :2026-12-19, 4d
    設計レビュー         :2026-12-23, 2d
    PCB発注・調達        :2026-12-25, 10d
    PCB実装・動作検証    :2027-01-04, 6d
    PCB移行・配線整理    :2027-01-10, 3d

    section 安全機構
    ブレーキ機構検討・設計 :2026-12-10, 15d
    部品製作・調達         :2026-12-25, 13d
    取り付け・動作確認     :2027-01-07, 5d

    section ハードウェア統合
    アーム全体組み立て   :crit, 2027-01-12, 2d
    全体機構検証         :crit, 2027-01-14, 1d
    修正・最終確認       :crit, 2027-01-15, 1d
    ハードウェア完成     :milestone, 2027-01-15, 0d

    section 基本制御
    単軸制御開発         :2026-12-10, 37d
    ESP32複数軸制御      :2027-01-16, 10d
    エンコーダ・原点認識 :2027-01-16, 10d
    Gripper制御          :2027-01-16, 7d
    安全制御実装         :2027-01-23, 9d
    Raspberry Pi通信     :2027-01-23, 9d

    section 上位制御
    URDF作成             :2027-02-01, 7d
    ros2_control実装     :2027-02-01, 10d
    MoveIt2連携          :2027-02-08, 7d
    遠隔操作システム     :2027-02-08, 14d
    ローバー通信統合     :2027-02-15, 14d

    section 性能評価
    全体荷重試験 5kg目標 :2027-02-10, 12d
    位置決め精度試験     :2027-02-15, 14d
    耐久・温度・電力試験 :2027-02-15, 14d

    section 競技タスク
    ローバー搭載         :2027-03-01, 7d
    ボタン・スイッチ操作 :2027-03-01, 14d
    プラグ・岩石採取     :2027-03-05, 14d
    画像認識開発         :2027-03-08, 14d
    自律動作開発         :2027-03-10, 15d
    屋外試験・最終調整   :2027-03-22, 10d

    section マイルストーン
    J4・Gripper設計完了  :milestone, 2026-12-31, 0d
    基本制御完成         :milestone, 2027-01-31, 0d
    システム統合完了     :milestone, 2027-02-28, 0d
    実用機完成           :milestone, 2027-03-31, 0d
```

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

## 関連資料

### 要件・設計

- [アーム要件一覧](./アーム要件一覧.md)
- [J1～J3設計まとめ・J2/J3発注パッケージ（rev6）](./prototype/arm_J2J3_order_package_rev6/README.md)
- [アーム構成たたき台 v3](./docs/アーム構成たたき台_v3.md)
- [部品リスト](./docs/部品リスト.md)
- [サイクロイド減速機仕様](./docs/cycloidal_reducer_specification.md)
- [アーム打ち合わせ資料（11月18日）](./docs/アーム打ち合わせ資料_1118.md)

### チーム開発

- [Git・GitHub操作ガイド](./Git操作.md)

### プロジェクト管理・CAD

- [Jira プロジェクト管理](https://tuis-trc-urc.atlassian.net/jira/software/projects/TRCURC/list?jql=project+%3D+TRCURC+ORDER+BY+cf%5B10019%5D+ASC&atlOrigin=eyJpIjoiYTkwYWJhOWUyZTM5NDY4OTgyZTYzMmRiMTk1NTMwN2IiLCJwIjoiaiJ9)
- [Fusion アーム用プロジェクト](https://myedu39157.autodesk360.com/g/projects/202611081166885351/data/dXJuOmFkc2sud2lwcHJvZDpmcy5mb2xkZXI6Y28uakUwUlVrby1SUWl0R3QwNjR2OVdyQQ)



