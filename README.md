# esp32-s3-oscillo-dsp

> **Status: v1.0 Complete / Working Prototype Verified（実機製作・スマホ波形＆FFT動作確認済み）**
>
> **ESP32-S3 SuperMini ＋ パッシブ AFE 基板（`109694`）での実機製作、GDMA 1〜3ch 連続サンプリング、128-bit PIE SIMD FFT、オンボード THD+N 算出、Wi-Fi SoftAP 内蔵ブラウザ UI によるリアルタイム波形・FFT 観測まで完了しました。**
>
> 拡張アイデア（PSRAM ログ / USB-OTG / ネイティブ Android アプリ / I2S 24-bit ADC など）の Pull Request や Fork も引き続き大歓迎です！

---

## 概要 (Overview)

**ESP32-S3** のハイスペックなハードウェア機能（**128-bit SIMD ベクタ拡張 PIE / `esp-dsp`、Dual-Core LX7、GDMA、Octal PSRAM 8MB、USB-OTG**）をフル活用し、車の電源・BTLスピーカー出力・オーディオライン信号を解析する **エッジDSP型・携帯波形＆FFTスペクトラム解析システム** の設計構想です。

単に生波形をスマホに転送するのではなく、**ESP32-S3 本体上で SIMD 高速FFT・歪率 (THD) 計算・デジタルフィルタ・長時間メモリ記録** を実行し、Android アプリ（または Web UI）で可視化することを目指しています。

詳細な仕様・回路図・ソフトウェア構成は **[SPEC.md](SPEC.md)** をご覧ください。

---

## 主なターゲットとコンセプト

- **測定対象**
  - **車の電源系統**（12V / 24V バッテリー電圧、ACC、オルタネータ・リップル、クランキング時電圧降下）
  - **車のスピーカー端子**（BTL 差動出力をパッシブ分圧＋ソフト擬似差動で非接地測定）
  - **オーディオライン端子**（RCA / AUX / プリ出力の周波数特性・歪み解析）
- **活用したい ESP32-S3 の機能**
  - `esp-dsp`（PIE 128-bit SIMD 最適化）による高速 FFT（1024〜4096点）・窓関数・IIR/FIR フィルタ・THD 算出
  - Dual-Core（Core 1: GDMA + DSP / Core 0: Wi-Fi SoftAP・USB-OTG 通信）
  - Octal PSRAM (8 MB) を使ったロングメモリ波形・イベント記録
  - I2S 24-bit ADC や並列 DMA ADC への将来的な拡張パス
- **安全設計方針**
  - ESP32-S3 側は **アルカリ乾電池式 USB 5V 電源** で動作させ、車載測定時は **Wi-Fi 接続により Android スマホと電気的に絶縁**
  - アナログフロントエンド（AFE）は **オペアンプ無しのパッシブ分圧＋ショットキーダイオードクランプ＋ソフト擬似差動構成**（安価で部品調達しやすい設計）

---

## ドキュメント・ハードウェア設計

- [SPEC.md](SPEC.md) — システム仕様・AFE回路図・ピン配置・DSP/通信ソフトウェア概要
- [hardware/kicad/esp32-s3-oscillo-dsp.kicad_sch](hardware/kicad/esp32-s3-oscillo-dsp.kicad_sch) — KiCad 9 回路図（ERC 0エラー/0警告確認済み、[PDF](hardware/kicad/esp32-s3-oscillo-dsp.pdf) / [SVG](hardware/kicad/esp32-s3-oscillo-dsp.svg)）
- [hardware/BOM.md](hardware/BOM.md) / [hardware/BOM.csv](hardware/BOM.csv) — 回路図対応の部品表（BOM）
- [hardware/LAYOUT.md](hardware/LAYOUT.md) — Cタイプユニバーサル基板（`109694`）向け実装配置図・極性チェック・通電テスト手順
- [hardware/pcb.html](hardware/pcb.html) / [hardware/pcb.svg](hardware/pcb.svg) — `109694`（片面・十字配線）最適化インタラクティブ実装・切断・配線図（GNDプレーン＋銅箔アイランド・絶縁線9本・BFS短絡検証済み）
- [hardware/label_cheatsheet.html](hardware/label_cheatsheet.html) — 本体・電池ボックス貼付用の実寸印刷早見表ラベル（70×45mm / 55×36mm）

---

## 完了済み機能（v1.0 実機確認済み）

- **ハードウェア**（`#1`, `#2` 完了）: オペアンプ無しパッシブ AFE（`10k / 20k / 47k / 220k`, `1N5819` クランプ, `470pF` LPF）を `109694` 十字配線基板＋ESP32-S3 SuperMini で 1枚製作・乾電池＆オーディオ入力で動作確認
- **GDMA 連続サンプリング**（`#3` 完了）: `GPIO1〜3` の 1ch (`80 kSPS`) / 2ch BTL (`40 kSPS×2`) / 3ch (`27 kSPS×3`) 切替・`adc_cali` mV 変換・ソフト擬似差動（×23）
- **PIE 128-bit SIMD FFT**（`#4` 完了）: `espressif/esp-dsp` により `sc16` 最大 **11.77倍速**（4096点 `0.73 ms`）・`fc32` **2.5倍速**（1024点 `0.54 ms`）を実機計測
- **オンボード THD+N ＆ クリップ検出**（`#5` 完了）: パラボリック補間による基本波推定＋2〜5次高調波 THD 算出（1kHz 理論値 `5.83%` → 実測 `5.83%`）＋ BTL ゼロ点キャリブレーション
- **Wi-Fi SoftAP ＋ 内蔵ブラウザ Web UI**（`#7` 完了）: `ESP32S3-DSP-Scope` (`http://192.168.4.1/`) でスマホブラウザからリアルタイム波形・FFT スペクトラム・THD・モード切替を操作可能

---

## タスク・募集中の実装 (How to Contribute)

現在は仕様・回路案のみの段階です。以下の領域でコントリビュート・実験・Fork を歓迎しています（詳細は [Issues](../../issues) をご覧ください）：

- **ハードウェア / AFE**: KiCad 回路図・PCB設計、ブレッドボード実機検証（BTL差動・保護回路）
- **ESP32-S3 ファームウェア (ESP-IDF)**:
  - `adc_continuous` (GDMA) 連続サンプリング実装
  - `esp-dsp` (PIE SIMD) による FFT・THD・フィルタ実装とベンチマーク
  - Octal PSRAM ロングリングバッファ実装
  - Wi-Fi SoftAP (WebSocket/UDP) / USB-OTG (TinyUSB) ストリーミング
- **クライアント UI**:
  - Android アプリ（Kotlin + Jetpack Compose Canvas 波形＆FFT表示）
  - 簡易テスト用ブラウザ Web UI（ESP32-S3 内蔵 WebSocket クライアント）

興味のある Issue にコメントするか、Fork して自由に実装・PR をお送りください！

---

## ライセンス (License)

This project is licensed under the [MIT License](LICENSE).
