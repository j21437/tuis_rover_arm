# RS04 速度コントローラ (ESP32-S3 + SN65HVD230 + Python Web UI)

```
[ブラウザ] ⇄ WebSocket ⇄ [Python app.py] ⇄ USBシリアル ⇄ [ESP32-S3] ⇄ TWAI(CAN 1Mbps) ⇄ [SN65HVD230] ⇄ [RS04]
```

- **ESP32-S3 (C / ESP-IDF)** … CANフレームをUSBシリアルに中継するだけのブリッジ。RS04固有の処理は持たない
- **PC (Python)** … RS04プロトコル処理・速度制御・50Hzのデータ読み出し・CSV記録・Webサーバー
- **ブラウザ** … 回転数/トルク/電流/温度・電圧のリアルタイムグラフ、操作ボタン、ログ

プロトコルや表示を変えたいときは Python 側だけ直せばよく、ESP の書き直しは不要です。

## フォルダ構成
```
firmware/            ESP-IDF プロジェクト (ESP32-S3)
  main/main.c        CAN⇔USBブリッジ本体 (先頭でGPIO・接続方式を設定)
  sdkconfig.defaults
pc/
  app.py             Webサーバー + 制御 (これを起動)
  rs04.py            RS04 プライベートプロトコル (ID構成・パラメータ番号・換算)
  transport.py       シリアル通信 + シミュレータ
  static/index.html  画面
  logs/              CSVの保存先 (自動作成)
```

## 1. 配線
| ESP32-S3 | SN65HVD230 |
|---|---|
| 3.3V | 3.3V |
| GND | GND |
| GPIO4 | TX (CTX) |
| GPIO5 | RX (CRX) |

| SN65HVD230 | RS04 |
|---|---|
| CANH | CANH |
| CANL | CANL |

- **RS04 の電源GND と ESP 側の GND を共通にする**(これが無いとACKが返らないことが多い)
- 終端抵抗: 電源OFFで CANH–CANL 間を測って **約60Ω** になればOK。
  青い SN65HVD230 基板は 120Ω が最初から載っているものが多いので、外付けを2本足すと 40Ω 程度に下がりすぎることがあります。

## 2. ESP32-S3 に書き込む (ESP-IDF v5.x)
```bash
cd firmware
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash
```
- 初期設定は **ネイティブUSB端子 (USB Serial/JTAG)** で PC と通信します。DevKitC-1 なら「USB」と書かれた側に挿してください。
- 「UART/COM」側(USB-UART変換IC)を使う場合は `main.c` の `LINK_USB_SERIAL_JTAG` を 0 にし、
  menuconfig でコンソール出力を UART0 以外に変更、`app.py --baud 921600` で接続します。
- CAN は 1Mbps (RS04 の初期値)。変えた場合は `TWAI_TIMING_CONFIG_1MBITS()` を変更。

## 3. PC 側を起動
```bash
cd pc
pip install -r requirements.txt
python app.py
```
ブラウザで http://127.0.0.1:8000 が開きます。

1. ポートを選んで「接続」(実機なしなら **SIM** を選ぶとシミュレータで全機能を試せます)
2. 「応答確認(ID取得)」で RS04 からの応答をチェック(初期モーターID は 0x7F)
3. 回転数・加速度・電流制限を入れて「始動」

| 操作 | 動作 |
|---|---|
| 始動 | 停止(型4) → run_mode=2(速度) → 有効化(型3) → limit_cur / acc_rad / spd_ref を書き込み |
| 運転中に値を変更 | 0.1秒間隔で limit_cur / acc_rad / spd_ref を再送 |
| 停止 (Space) | spd_ref=0 で設定加速度で減速 (有効のまま) |
| 即停止(空転) (Esc) | 型4 停止 (出力OFF) |
| 故障クリア | 型4 + data[0]=1 |
| 機械ゼロ点設定 | 型6 |

安全のため、ブラウザを全部閉じた・サーバーを終了したときは自動で即停止を送ります。

## 4. CSVログ
- **記録開始/停止**: `pc/logs/rs04_日時_メモ.csv` に 50Hz で保存。画面のリンクからダウンロード可
  - 列: time_s, wall_clock, cmd_rpm, rpm_type2, rpm_mechVel, torque_Nm, iq_A, pos_rad, temp_C, vbus_V, mode, run_mode, fault_type2, fault_type21, can_state, tec, rec, enq_fail
- 「生CANフレームも別CSVに保存」をONにすると `_can.csv` に全送受信フレームも保存
- 「表示中グラフをCSV」: 今グラフに出ている範囲だけをブラウザから直接保存

## 5. データの取り方
| 表示 | 出どころ |
|---|---|
| 実測(型2), トルク, 位置, 温度 | RS04 の能動送信(型24, 約10ms周期)の型2フィードバック |
| 実測(mechVel), 電流 iq | 型17 パラメータ読み出し (50Hz) |
| 電圧 | 型17 VBUS 読み出し (5Hz) |
| CAN状態 | ESP の TWAI ステータス (200ms毎) |

## 6. うまく動かないとき
| 症状 | 原因の候補 |
|---|---|
| CAN が赤く **TEC 128**、送信失敗が増え続ける | **ACKが返っていない**。RS04の電源OFF / CANH・CANL逆 / GND未共通 / 終端抵抗 / 通信速度違い |
| CANは正常だが「応答なし」 | モーターIDが違う → 「応答確認」、または ID 0x01〜0x7F を試す |
| 「別ID(0x..)からの受信」と出る | そのIDがモーターの本当のID。画面のモーターIDを合わせる |
| 始動してもすぐ Reset に戻る | 故障ビットを確認 → 故障クリア。電源電圧不足(欠電圧)にも注意 |
| ポートを開くとESPがリセットされる | UART端子のDTR/RTSの影響。ネイティブUSB端子を使う |

## 7. ESP⇔PC シリアルプロトコル (ASCII, 1行1メッセージ)
| 方向 | 形式 | 意味 |
|---|---|---|
| PC→ESP | `T<ID8桁><DLC><DATA>` | 拡張フレーム送信 例 `T0300FD7F80000000000000000` |
| PC→ESP | `V` / `X` / `Z` | バージョン / 送信キュー破棄 / カウンタリセット |
| ESP→PC | `F<ID8桁><DLC><DATA>` | 受信フレーム |
| ESP→PC | `S,state,TEC,REC,txq,tx_failed,rx_missed,bus_err,arb_lost,enq_fail,rx,tx` | 状態 (200ms毎) |
| ESP→PC | `E,...` | BUS_OFF などのイベント |

## 注意
- パラメータ番号 (0x7005 run_mode, 0x700A spd_ref, 0x7018 limit_cur, 0x7022 acc_rad など) と
  換算範囲 (±4π rad, ±15 rad/s, ±120 Nm) は RS04 マニュアルの値を `rs04.py` にまとめてあります。
  お使いのファームの版で違う場合は `rs04.py` を修正してください。
- 初回はモーターを固定し、低い電流制限 (数A) と低速から試してください。
