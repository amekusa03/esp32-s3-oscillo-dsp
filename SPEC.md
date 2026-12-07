# ESP32-S3 エッジDSP・車載/オーディオ波形解析システム 設計仕様書

## 1. 目的・コンセプト

本設計は、単なる波形表示機（オシロスコープ）ではなく、**ESP32-S3 のハイスペックなハードウェア機能をフル活用するエッジ信号処理プラットフォーム** として構成する。

車の電源・BTLスピーカー出力・オーディオライン信号を安全なアナログフロントエンドで取り込み、**ESP32-S3 本体上で SIMD 高速FFT・歪率(THD)解析・デジタルフィルタ・長時間メモリ記録** を完結させ、Android スマホ（または PC）へ解析結果・スペクトラム・トリガ波形をリアルタイム配信する。

### 活用する ESP32-S3 のハイスペック機能
1. **128-bit SIMD ベクタ拡張命令 (PIE: Processor Instruction Extensions)**
   - Espressif 公式 `esp-dsp` ライブラリにより、FFT・窓関数（Hann / Blackman-Harris）・FIR/IIRフィルタ・RMS計算をアセンブリ最適化で高速実行。
2. **Dual-Core Xtensa LX7 (最大 240 MHz) + GDMA 非同期パイプライン**
   - **Core 1**: GDMAによるゼロコピーサンプリング ＋ SIMD FFT / フィルタ / 特徴量抽出
   - **Core 0**: Wi-Fi (WebSocket / UDP) ・USB OTG・WebUI / Android 通信
3. **Octal PSRAM (8 MB) による大容量リングバッファ**
   - 内部 SRAM (512 KB) では不可能な **数秒〜十数秒分の生波形ロングキャプチャ** や、時系列スペクトログラム（ウォーターフォール）履歴の保持。
4. **内蔵 USB-OTG (TinyUSB) + Wi-Fi 併用**
   - 車載測定時は **Wi-Fi (バッテリー駆動で完全絶縁)**、机上・ベンチ測定時は **USB-CDC / USB-MSC** で超低遅延ストリーミングやメモリ直接保存。
5. **拡張性（I2S 24-bit ADC / 高速SPI / パラレルカメラDMA入力）**
   - 内蔵ADCだけでなく、I2SハイレゾADCやパラレル高速ADCへそのままステップアップ可能な設計。

---

## 2. システム全体仕様（推奨モジュール: ESP32-S3-WROOM-1 N16R8）

| 項目 | 仕様 | 活用するS3機能・備考 |
|---|---|---|
| MCU | **ESP32-S3** (Dual-Core LX7 240MHz) | 128-bit SIMD (PIE) 有効 |
| メモリ | SRAM **512 KB** + Octal PSRAM **8 MB** | 波形ロングメモリ・FFT履歴用 |
| アナログ入力 | **2ch**（CH1: 電源/ライン、CH2: BTL差動） | **ADC1 (`GPIO1` / `GPIO2`)** 使用 |
| サンプリング（内蔵ADC） | 合計最大 **約 83.3 kSPS**（2ch時 各 ~41.6 kSPS） | `adc_continuous` + GDMA 連続転送 |
| サンプリング（拡張案） | **I2S 192 kSPS (24-bit)** / **パラレルDMA (数MSPS)** | オーディオ高音質解析／D級キャリア観測用 |
| オンボードDSP | **1024〜4096点 実数FFT**, THD+N, IIR/FIR, Vpp/Vrms | `esp-dsp`（PIE SIMD最適化） |
| 通信インターフェース | **Wi-Fi SoftAP** (車載絶縁) / **USB OTG** (ベンチ高速) | `GPIO19/20` にUSB PHY内蔵 |
| 電源 | **USB 5V 給電（アルカリ乾電池式USB電源 / DevKitC内蔵3.3V LDO）** | 車載時はスマホから独立給電＋Wi-Fiで完全絶縁 |

> [!WARNING]
> **ESP32-S3 (N16R8 等 Octal PSRAM 搭載機) のピン配置上の注意**
> - 旧ESP32の `GPIO34/35` とは異なり、ESP32-S3 の **ADC1 は `GPIO1` ～ `GPIO10`** である。
> - Octal PSRAM 搭載モデルでは **`GPIO33` ～ `GPIO37` が Flash/PSRAM に占有される** ため外部接続に使用不可。
> - `GPIO19` (`USB_D-`) / `GPIO20` (`USB_D+`) は USB OTG 専用として予約する。

---

## 3. ハードウェア・アナログフロントエンド (AFE)

車載特有の **BTLスピーカー出力短絡リスク** と **電源サージ** を防ぐため、入力部は保護付き・3.3V単電源オペアンプ (`MCP6004`) で構成する。オペアンプを3.3Vで動かすことで、ESP32-S3 の ADC ピンへ `3.3V` 以上や負電圧が印加されるのを物理的に防ぐ。

### 3.1 全体ブロック図

```mermaid
flowchart LR
    subgraph Inputs["測定対象入力"]
        CH1["CH1: 電源DC / ラインAC / リップル"]
        CH2["CH2: スピーカー BTL差動 (SP+ / SP-)"]
    end

    subgraph AFE["AFE (3.3V単電源 MCP6004)"]
        SW["入力保護 + レンジ切替<br/>(DC33V / AC5V / AC1.5V)"]
        OP1["CH1 バッファ + LPF"]
        OP2["CH2 差動アンプ (G=1/22) + LPF"]
        VREF["Vref 1.65V 生成"]
    end

    subgraph S3["ESP32-S3 (N16R8)"]
        GDMA["ADC1 / I2S + GDMA<br/>(GPIO1, GPIO2)"]
        CORE1["Core 1: SIMD DSP<br/>FFT / THD / FIR / Trigger"]
        PSRAM["Octal PSRAM 8MB<br/>ロング波形・履歴バッファ"]
        CORE0["Core 0: 通信<br/>Wi-Fi SoftAP / USB-OTG"]
    end

    CLIENT["Android / PC<br/>(スペクトラム・波形・THD表示)"]

    CH1 --> SW --> OP1 --> GDMA
    CH2 --> OP2 --> GDMA
    VREF --> SW
    VREF --> OP2
    GDMA --> CORE1
    CORE1 <--> PSRAM
    CORE1 --> CORE0
    CORE0 -. "Wi-Fi (車載絶縁) / USB" .-> CLIENT
```

### 3.2 入力レンジ仕様

| チャンネル | モード | 測定範囲 | カップリング | 用途 |
|---|---|---|---|---|
| **CH1** (シングル) | POWER DC | `0 V ～ +33 V` | DC結合 | 12V/24Vバッテリー、ACC、電圧降下 |
| **CH1** (シングル) | LINE / RIPPLE | `±5 V peak` | AC結合 (50V耐圧) | オーディオ高出力プリ、12V電源リップル |
| **CH1** (シングル) | HIGH SENS | `±1.5 V peak` | AC結合 (50V耐圧) | 民生RCA/AUX、微小ノイズ・リップル |
| **CH2** (差動) | SPEAKER BTL | `±33 V peak` (差動) | DC結合（差動） | **BTLカースピーカー（非接地測定）** |

### 3.3 AFE回路図（CH1 / CH2 / Vref）

#### 共通電源・Vref（1.65V）
> [!TIP]
> アルカリ乾電池式USB電源（5V昇圧回路）は、Wi-Fi送信時の瞬間電流（約300〜350mA）で電圧降下（Brownoutリセット）や昇圧スイッチングノイズが乗りやすいため、**5V入力に大容量電解コンデンサ（470µF程度）** を入れ、アナログ電源 `+3.3V_ANA` 側も RC フィルタ（`10Ω` + `100µF // 0.1µF`）でしっかり平滑化すること。

```text
  [USB 5V (乾電池USB電源)] ──┬── [470uF] ── GND (Wi-Fi瞬時電流ドロップ対策)
                             │
                             └── [DevKitC内蔵 3.3V LDO] ──┬──> +3.3V_DIG (ESP32-S3)
                                                         │
                                                [10Ω] ───┴──> +3.3V_ANA (MCP6004電源)
                                                         │
                                                    [100uF // 0.1uF] ── GND

  +3.3V_ANA ─── [10kΩ] ───┬─── [10kΩ] ─── GND
                          │
                     [10uF // 0.1uF] ─── GND
                          │
                          └───> (MCP6004 #1 フォロワ) ───> Vref = +1.65V
```

#### CH1（電源 / ライン / リップル 切替回路）
```text
  CH1_TIP ──[PPTC 100mA/60V]──┬──[100kΩ 1%]──┬──(SW1-1: DC 0~33V)
                              │              └──[11kΩ 1%]─── GND
                              │
                              ├──[2.2uF/50V]──[47kΩ]──┬──(SW1-2: AC ±5V)
                              │                       └──[22kΩ]─── Vref(1.65V)
                              │
                              └──[2.2uF/50V]──[10kΩ]──┬──(SW1-3: AC ±1.5V)
                                                      └──[100kΩ]── Vref(1.65V)

  [SW1 COM] ──┬──(BAT54S クランプ: GND / +3.3V_ANA)
              │
           [1kΩ]──┬──[4.7nF]── GND (LPF fc ≈ 33.8 kHz)
                  │
                  └──(+) MCP6004 #2
                     (-)──┬── OUT ──[100Ω]──> ESP32-S3 GPIO1 (ADC1_CH0)
                          └──────┘
  CH1_GND ───────────────────────── GND
```

#### CH2（BTLスピーカー用 高耐圧差動回路）
`SP+` と `SP-` の電位差のみを `1/22` に減衰し、`Vref = 1.65V` 中心で出力する。BTLのDC約7V同相成分は自動キャンセルされる。
```text
                         +3.3V_ANA
                             ▲
                             │ (BAT54S #1)
  SP+ (CH2+) ──[220kΩ 1%]────┼─────┬──[10kΩ 1%]──┬──┐
                             │     │             │  │
                            (▼)    │  [680pF]    │  │  (LPF fc ≈ 23.4 kHz)
                            GND    └─────||──────┘  │
                                   │                │
                                   └──(-)           │
                                       MCP6004 #3 ──┼──[100Ω]──> ESP32-S3 GPIO2 (ADC1_CH1)
                                   ┌──(+)
                         +3.3V_ANA │
                             ▲     │
                             │     │ (BAT54S #2)
  SP- (CH2-) ──[220kΩ 1%]────┼─────┴──[10kΩ 1%]── Vref (1.65V)
                             │     │
                            (▼)   [680pF]
                            GND    │
                                  GND
```

### 3.4 ESP32-S3 ピン割り当て（N16R8 想定）

| GPIO | 機能 | 用途 |
|---|---|---|
| `GPIO1` (`ADC1_CH0`) | アナログ入力 CH1 | CH1 AFE 出力 |
| `GPIO2` (`ADC1_CH1`) | アナログ入力 CH2 | CH2 差動 AFE 出力 |
| `GPIO4`, `GPIO5`, `GPIO6` | デジタル入力 (Pull-up) | SW1 レンジ状態検出（任意） |
| `GPIO19`, `GPIO20` | USB OTG (`D-` / `D+`) | PC/スマホ有線高速通信・USB-MSC |
| `GPIO48` (または `GPIO2`) | RGB LED / ステータス | DevKitC オンボード NeoPixel 等 |
| `GPIO10` ～ `GPIO13` | 拡張 SPI / I2S 予備 | 将来の外部 24-bit I2S ADC / LCD 用 |

---

## 4. ESP32-S3 ハイスペックソフトウェアアーキテクチャ

### 4.1 デュアルコア＋SIMD処理パイプライン

Android側へ生データを送るだけの構成ではなく、**ESP32-S3 内部で信号解析（DSP）を完了させる** 構造とする。

```text
  [ADC1 + GDMA] (ハードウェア自動転送・CPU負荷極小)
        │  DMA完了割り込み / 通知 (例: 1024サンプルごと)
        ▼
  [Core 1: DSPタスク (High Priority)]
   ├─ 1. キャリブレーション補正 (ADC値 → mV変換) & DCオフセット除去
   ├─ 2. PSRAM ロングリングバッファへ蓄積 (最大8MB = 2ch 40kSPSで約100秒分)
   ├─ 3. esp-dsp (PIE 128-bit SIMD):
   │     ├─ 窓関数乗算 (Hann Window)
   │     ├─ 実数FFT (1024〜4096点) → パワースペクトル (dB) 算出
   │     ├─ 基本波ピーク検出 & 高調波抽出 → THD+N（全高調波歪率）計算
   │     └─ デジタル IIR/FIR フィルタ (例: 特定帯域ノイズの分離抽出)
   └─ 4. 基本統計 (Vpp, Vrms, Vavg, ゼロクロス周波数, クリップ率)
        │  FreeRTOS Queue (解析済みパケット: 数KB)
        ▼
  [Core 0: ネットワーク / USBタスク]
   ├─ Wi-Fi SoftAP + WebSocket / UDP 配信 (Androidアプリ・ブラウザ可視化)
   └─ USB-OTG (TinyUSB CDC高速出力 または WAV/CSV保存)
```

### 4.2 実装する主な DSP・高度機能（`esp-dsp` 活用）

1. **高速リアルタイム FFT ＆ ウォーターフォール**
   - `esp-dsp` の ESP32-S3 SIMD 最適化関数を使い、1024点〜4096点 FFT を **ミリ秒以下〜数ミリ秒** で演算。
   - **活用例**:
     - **オーディオ周波数特性 / F特測定**: ピンクノイズやスイープ信号を入力し、カーオーディオのスピーカー帯域バランスやクロスオーバー周波数をその場で計測。
     - **車載ノイズ源の特定**: オルタネータ由来の回転数連動ノイズ（数百Hz〜数kHz）やDC-DCインバータのスイッチングノイズ周波数をスペクトルピークで自動特定。
2. **オンボード歪率 (THD / THD+N) & クリップ検出**
   - 正弦波（例: `1 kHz` テストトーン）入力時、FFTスペクトルの基本波 $f_1$ と 2次〜5次高調波 ($2f_1 \dots 5f_1$) の電力比から **THD (%)** を ESP32-S3 が自動計算。
   - カーオーディオのゲイン調整時に「ボリュームをどこまで上げるとスピーカー出力がクリップし始めるか（歪率急増点）」を数値で判定可能。
3. **PSRAM 8MB ロングメモリ・イベントレコーダ**
   - PSRAM にリングバッファを確保し、「エンジン始動時の電圧ドロップ（クランキング前後5秒間）」や「間欠的な電源瞬断・ノイズ」をトリガ前後数秒丸ごと保存し、後からAndroid側へ転送。
4. **（応用）ESP-NN / TinyML 異常検知**
   - FFTスペクトル特徴量を軽量モデルに入力し、正常音／クリップ歪み／オルタネータ異常リップルをオンボードで自動ラベリングすることも可能。

### 4.3 内蔵ADCから外部高速ADCへのステップアップパス

ESP32-S3 の内蔵 `adc_continuous` は手軽だが上限が **約 83.3 kSPS**（12-bit、非線形性あり）のため、目的に応じて以下の外部ADCへ差し替えることで ESP32-S3 の演算性能をさらに引き出せる。

| 構成パターン | サンプリング速度・精度 | 主な用途 | 接続インターフェース |
|---|---|---|---|
| **標準: 内蔵 ADC1 (GDMA)** | ~83.3 kSPS / 12-bit | 電源監視・基礎FFT・学習用（部品最小） | `GPIO1`, `GPIO2` |
| **オーディオ特化: I2S ADC** (`PCM1808` 等) | **96〜192 kSPS / 24-bit** | 高精度THD+N測定、オーディオF特・ノイズフロア解析 | I2S (BCLK/LRCK/DOUT) |
| **高速オシロ特化: 並列 ADC** (`AD9226` 等) | **10〜20 MSPS / 12-bit** | D級アンプ250〜500kHzキャリア波形、CAN通信波形 | LCD/Camera 並列DMA (I8080/DVP) |

### 4.4 Android / クライアント側（表示・コントロール専用）

DSPをESP32-S3側に寄せたことで、Androidアプリ（または **ESP32-S3内蔵Webサーバ＋ブラウザCanvas UI** も可）は非常に軽量になる。
- **受信データ**: ESP32-S3が計算済みの「FFTスペクトル配列」「統計値（Vrms, Vpp, Freq, THD%）」「トリガ切り出し波形」を WebSocket/UDP で受信。
- **UI表示**:
  - 上段: 時間軸波形（オシロビュー、トリガマーカー表示）
  - 下段: FFTスペクトラム（対数周波数軸 `20Hz–20kHz` / 線形軸切替、ピークホールド、高調波マーカー）
  - 数値パネル: `THD`, `Vrms`, `Vpp`, `Peak Freq`, `DC Avg`

---

## 5. 開発ステップ案（ESP32-S3 の機能習得順）

1. **Step 1**: ESP-IDF 環境構築 + `adc_continuous` (GDMA) で `GPIO1/2` を 40kSPS×2ch 連続取得
2. **Step 2**: `esp-dsp` を導入し、ESP32-S3 の PIE SIMD 最適化あり／なしでの 1024〜4096点 FFT 演算時間ベンチマーク
3. **Step 3**: AFE回路（3.3V単電源 `MCP6004` + `CH2` 差動）をブレッドボード等で組み、1kHz正弦波から THD 計算を実装
4. **Step 4**: Core 0 に Wi-Fi SoftAP + WebSocket サーバ（または Android アプリ連携）を載せ、デュアルコア並列動作を実装
5. **Step 5**: Octal PSRAM (8MB) を使ったロングメモリキャプチャ、または I2S 24-bit ADC / USB-OTG 連携へ拡張
