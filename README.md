# esp32-s3-oscillo-dsp

> **Status: v1.0 Complete / Working Prototype Verified（実機製作・スマホ波形＆FFT動作確認済み）**
>
> **ESP32-S3 SuperMini ＋ オペアンプ無しパッシブ AFE 基板（`109694`）での実機製作、GDMA 1〜3ch 連続サンプリング、128-bit PIE SIMD FFT、オンボード THD+N 算出、Wi-Fi SoftAP 内蔵ブラウザ UI によるリアルタイム波形・FFT 観測まで完了しています。**

---

## 概要 (Overview)

**ESP32-S3** のハードウェア機能（**128-bit SIMD ベクタ拡張 PIE / `esp-dsp`、Dual-Core LX7、GDMA、Wi-Fi SoftAP + WebSocket**）を活用し、車の電源・BTLスピーカー出力・オーディオライン信号を安全に解析する **エッジDSP型・携帯波形＆FFTスペクトラム解析システム** です。

生波形をそのままスマホへ垂れ流すのではなく、**ESP32-S3 本体上で SIMD 高速FFT・歪率 (THD+N) 計算・トリガ切り出し** を完結させ、内蔵 HTML5 Canvas Web UI（`http://192.168.4.1/`）へリアルタイム配信します。

---

## 完了済み機能（v1.0 実機動作確認済み）

- **ハードウェア**（`#1`, `#2`）
  - オペアンプ不使用のパッシブ AFE（`10k / 20k / 47k / 220k`, `1N5819` クランプ, `470pF` LPF, `50V` 無極性 AC 結合）を秋月 `109694` 十字配線基板＋ESP32-S3 SuperMini 1枚に実装
  - 全面 GND プレーン＋銅箔アイランド最適化（追加ジャンパー線 9本・BFS 短絡 0 検証済み）
  - 乾電池（1.5V）・オーディオスイープ入力による実機動作確認済み
- **GDMA 連続サンプリング**（`#3`）
  - Core 1 単一タスクで `GPIO1〜3 (ADC1)` を `adc_continuous` + GDMA 連続取得（`1ch 80kSPS` / `2ch BTL 40kSPS×2` / `3ch 27kSPS×3` 切替）
  - `adc_cali`（Curve Fitting）mV 変換＋ソフト擬似差動（`V_BTL = (V_GPIO2 - V_GPIO3) × 23`）
- **128-bit PIE SIMD FFT**（`#4`）
  - `espressif/esp-dsp`（v1.8.2）による 1024〜4096点 FFT、Hann / Blackman 窓切替
- **オンボード THD+N ＆ クリップ検出**（`#5`）
  - パラボリック補間による基本波周波数 $f_1$ 推定＋2〜5次高調波 THD (%) / THD+N (%) 算出（1kHz 理論値 `5.83%` → 実測 `5.83%`）
  - ADC 飽和クリップ率 (`clip %`) およびワンタップ BTL ゼロ点キャリブレーション
- **PSRAM ロングメモリ・イベントレコーダ**（`#6`）
  - SuperMini 内蔵 2MB Quad PSRAM 上に **1 MB（262,144 サンプル × 2ch：約 3.3〜9.7 秒連続記録）** のリングバッファを確保（N16R8 の Octal PSRAM にも対応可能）
  - Web UI からプリ／ポストトリガ凍結（`PSRAM` ボタン）および `GET /rec.csv` による CSV 直接ダウンロードに対応
- **USB 高速 PC 接続・データ保存**（`#8`）
  - ESP32-S3 ネイティブ USB-Serial/JTAG 上で PSRAM スナップショット CSV ダンプ（`'d'` コマンド：16,384 サンプルを約 **1.96秒** で転送）および JSON ライブストリーミング（`'s'` コマンド）を実装
  - 単一 USB ポートの SuperMini でも `idf.py flash` 自動リセットを壊さず利用可能。PC 受信スクリプト [tools/usb_capture.py](tools/usb_capture.py) 付き
- **Wi-Fi SoftAP ＋ 内蔵ブラウザ Web UI**（`#7`）
  - Core 0 で SoftAP (`ESP32S3-DSP-Scope`) ＋ HTTP/WebSocket サーバを稼働（SuperMini セラミックアンテナ向け `TX 8.5 dBm / HT20 / Ch1` 最適化済み）
  - アプリ不要・完全オフラインでスマホ／PC ブラウザからリアルタイム波形・FFT・THD・モード切替を操作可能

### ESP32-S3 実機 SIMD FFT ベンチマーク（240 MHz / 10回平均）

| FFT点数 `N` | `float32` SIMD (`aes3`) | `float32` ANSI C | 高速化 | `int16` SIMD (`aes3`) | `int16` ANSI C | 高速化 |
|---:|---:|---:|---:|---:|---:|---:|
| **1024** | **543.7 µs** | 1,336.6 µs | **2.46x** | **173.3 µs** | 1,827.6 µs | **10.55x** |
| **2048** | **1,158.9 µs** | 2,893.7 µs | **2.50x** | **355.5 µs** | 3,968.6 µs | **11.16x** |
| **4096** | **2,463.2 µs** | 6,232.3 µs | **2.53x** | **728.3 µs** | 8,571.1 µs | **11.77x** |

---

## クイックスタート (Quick Start)

### 1. ビルド・書き込み（ESP-IDF v5.4+）
```bash
. ~/esp/esp-idf/export.sh
cd firmware
idf.py set-target esp32s3
idf.py -p /dev/ttyACM0 flash monitor
```

### 2. スマホ／PC ブラウザから観測
1. Wi-Fi に接続：**SSID `ESP32S3-DSP-Scope`** ／ **パスワード `12345678`**
2. 簡易 DNS（キャプティブポータル）対応のため、接続時の自動ポップアップ、またはブラウザで **`http://scope.lan/`**（もしくは **`http://192.168.4.1/`**）を開く

| Wi-Fi 接続 QR (`ESP32S3-DSP-Scope`) | Web UI QR (`http://scope.lan/`) | IP 直指定 QR (`http://192.168.4.1/`) |
|:---:|:---:|:---:|
| ![Wi-Fi QR](https://api.qrserver.com/v1/create-qr-code/?size=150x150&data=WIFI%3AT%3AWPA%3BS%3AESP32S3-DSP-Scope%3BP%3A12345678%3B%3B) | ![scope.lan QR](https://api.qrserver.com/v1/create-qr-code/?size=150x150&data=http%3A%2F%2Fscope.lan%2F) | ![IP QR](https://api.qrserver.com/v1/create-qr-code/?size=150x150&data=http%3A%2F%2F192.168.4.1%2F) |
| `ESP32S3-DSP-Scope` / `12345678` | `http://scope.lan/` | `http://192.168.4.1/` |

### 3. 接続端子・ロータリースイッチ早見表

| 測定対象 | 端子 | `SW1` | 測定範囲 | 備考 |
|---|---|---|---|---|
| **車の電源 DC** (12V/24V) | `J1` (`＋`/`G`) | `1: DC` | `0 ～ 36 V` | 画面 mV × `11` |
| **電源リップル / 高出力ライン** | `J1` (`＋`/`G`) | `2: AC1` | `±8.5 V` | 50V耐圧 AC結合 |
| **RCA / スマホイヤホン** | `J1` (`＋`/`G`) | `3: AC2` | `±1.6 V` | `1CH (80k)` 推奨 |
| **車のスピーカー (BTL)** | **`J2`** (`SP+`/`SP-`) | 任意 | 各極 `-32V ～ +36V` | **GND接続禁止！** 無音時に `Zero BTL` |

> **安全ルール**: 実車測定時は **アルカリ乾電池 USB 5V 電源＋Wi-Fi 接続** によりスマホ・PC と車体を電気的に絶縁してください。

---

## リポジトリ構成・ドキュメント

- [SPEC.md](SPEC.md) — システム全体仕様・パッシブ AFE 回路図・ピン配置・ソフトウェア設計
- [hardware/kicad/esp32-s3-oscillo-dsp.kicad_sch](hardware/kicad/esp32-s3-oscillo-dsp.kicad_sch) — KiCad 9 回路図（ERC 0エラー/0警告、[PDF](hardware/kicad/esp32-s3-oscillo-dsp.pdf) / [SVG](hardware/kicad/esp32-s3-oscillo-dsp.svg)）
- [hardware/BOM.md](hardware/BOM.md) / [hardware/BOM.csv](hardware/BOM.csv) — 回路図対応の部品表（BOM）
- [hardware/LAYOUT.md](hardware/LAYOUT.md) — ESP32-S3 SuperMini ＋ `109694` Cタイプ基板 1枚完結実装ガイド
- [hardware/pcb.html](hardware/pcb.html) / [hardware/pcb.svg](hardware/pcb.svg) — `109694` 片面最適化インタラクティブ実装・切断・配線図（BFS 短絡検証済み）
- [hardware/label_cheatsheet.html](hardware/label_cheatsheet.html) — 本体・電池ボックス貼付用の実寸印刷早見表ラベル（70×45mm / 55×36mm）
- `firmware/` — ESP-IDF v5.4 ファームウェア（`adc_sampler`, `dsp_fft`, `psram_recorder`, `web_server`, `web_ui.html`）
- [tools/usb_capture.py](tools/usb_capture.py) — PC 側 USB 高速 PSRAM CSV 取得スクリプト

---

## 今後の拡張アイデア (Open Issues)

コア機能（v1.0）は完了していますが、以下の拡張アイデアについて PR や Fork を歓迎しています（詳細は [Issues](../../issues)）：

- `#9`: Android ネイティブアプリ（Kotlin + Jetpack Compose Canvas）
- `#10`: 外部 I2S 24-bit ADC (`PCM1808` 等) によるハイレゾ FFT / THD+N 拡張

---

## ライセンス (License)

This project is licensed under the [MIT License](LICENSE).
