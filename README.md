# MXC-03 (`mxc-03-dsp`) — STM32H723 + STM32F411 マルチ USB オーディオミキサー & ベース用マルチエフェクター

**MXC-03** は、STM32H723ZG（Cortex-M7 @ 550 MHz）をメイン DSP／デジタルミキサーとし、外部サブマイコン（STM32F411CE: [`mxc-03-usb-bridge`](https://github.com/luukmir/mxc-03-usb-bridge)、1 台につき USB 1 系統）と I2S 連携させることで、**楽器入力（ADC）＋最大 3 系統の独立 USB Audio 入力を単一のマスタークロック上でリアルタイムにミキシング・エフェクト処理できる自作オーディオインターフェース／ミキサー**です。

> 本リポジトリ（`mxc-03-dsp`）は **メイン機（STM32H723ZG）** のファームウェアです。  
> サブ USB 入力ブリッジ（STM32F411CE）側の実装は **[`mxc-03-usb-bridge`](https://github.com/luukmir/mxc-03-usb-bridge)** リポジトリにあります。

---

## プロジェクトの狙い・技術的ハイライト

一般的な USB オーディオインターフェースは 1 台のホスト機器（PC 等）しか接続できませんが、実運用では **「PC（DAW / 通話）＋スマホ・タブレット（音源再生）＋ゲーム機」＋「ベース等の楽器」を 1 台で同時に鳴らしたい** 場面が多くあります。

本プロジェクトでは、以下の組込みオーディオ特有の課題をハードウェア・ソフトウェアの両面から解決しています。

1. **異種クロックドメインの完全同期（USB 非同期フィードバック制御）**
   - オーディオ側（SAI4 マスター、PLL3 による正確な 12.288 MHz = 256 × 48 kHz）と USB ホスト側（1 ms SOF）のクロック差を吸収するため、UAC 1.0 **Asynchronous（非同期）モード** と明示的 **Feedback Endpoint (`0x81`, 10.14 固定小数点)** を実装。
   - 外部クロック入力モードのタイマー（`TIM4`）で SAI4 の LRCLK (48 kHz) エッジ数を 32 SOF (32 ms) ごとに直接計測し、リングバッファ残量の微小トリムを加えてホストへフィードバックすることで、長時間の連続再生でもオーバーラン／アンダーランを防ぎます。
   - `SET_INTERFACE(1, 1)` での即時プライミングと `DataIn` / `IsoINIncomplete` での全フレーム（偶数・奇数フレーム 100%）再投入により、厳格な **Apple（macOS / iOS）** および **Windows** の両方で初回から安定再生できます。
2. **2 マイコン間 I2S 接続の位相・ビットずれ防止（独自 LinkSync プロトコル）**
   - I2S Slave TX（F411）↔ SAI Slave RX（H723）は起動順やクロック投入タイミングによって 1 ビット／1 フレームずれて爆音ノイズになる問題があります。
   - そこで `H723_READY_OUT` (`PF7`) / `F411_READY_IN` (`PF8`) の 2 線ハンドシェイクと **L/R 独立の同期用ダミーパターン（L: `0x96A5` / R: `0x5A69`）** を導入し、8 ブロック連続一致でビットずれ・L/R 反転がないことを確認したのち、実音声への切替完了を待ってから 20 ms フェードインで開くことで、起動順を問わず無ノイズで接続できます。
3. **リアルタイム DSP（C++14 / CMSIS-DSP / ロックフリー設計）**
   - 48 kHz / 1 ms（48 フレーム）ブロック単位で 32-bit float 内部処理を実行し、出力前に `[-1.0f, 1.0f]` クランプと NaN ガードで安全に int32 へ変換します。
   - USB 受信割り込みと SAI DMA 割り込み間のデータ受け渡しは `std::atomic` ベースの **オーバーフロー保護付きロックフリー・リングバッファ** (`AudioRingBuffer`) を使用し、割り込み優先度もオーディオ DMA (`1–2`) > USB (`3`) > SysTick (`10`) > UI (`12–15`) へ階層化しています。
   - 拡張可能な 5 スロット・エフェクトチェーン（抽象基底クラス `Effector`）を設計し、現在は **Bass Preamp（2 バンド・シェルフ EQ）** と **Auto-Wah（ステレオ対応エンベロープ追従フィルタ）** を実装しています。
4. **OLED UI と PC 上のリアルタイムシミュレータ**
   - 128×64 モノクロ VRAM（1 bpp ページ構成）を描画エンジン (`Display`) で生成し、実機 OLED 実装に先立って UART 非同期割り込み送信 (`HAL_UART_Transmit_IT`) 経由で PC 上の Python (`Simulation/oled_simulator.py`) にライブ表示・キーボード操作できる開発環境を構築しています。

---

## システム全体構成

```mermaid
flowchart LR
    subgraph Inputs["入力 (4 系統)"]
        IN_ADC["1. 楽器入力 (外部 ADC: I1 / I2)"]
        IN_MAIN["2. Main USB ホスト (PC / Mac)"]
        IN_FRONT["3. Front USB ホスト (スマホ / Console)"]
        IN_REAR["4. Rear USB ホスト (増設機器)"]
    end

    subgraph Bridges["サブ USB-I2S ブリッジ (F411 x 2台 / 1台1USB)"]
        F4_FRONT["F411 Bridge #1 (mxc-03-usb-bridge) — UAC1.0 Async → I2S Slave TX"]
        F4_REAR["F411 Bridge #2 (mxc-03-usb-bridge) — UAC1.0 Async → I2S Slave TX"]
    end

    subgraph H723["メイン機: mxc-03-dsp (STM32H723ZG @ 550 MHz)"]
        SAI4A["SAI4_A (Master RX / 48kHz クロック親)"]
        FX["FX Chain (BassPreAmp / AutoWah)"]
        USB_M["USB_OTG_HS (UAC 1.0 Async + TIM4 Feedback)"]
        RB["AudioRingBuffer (Lock-Free / Overrun保護)"]
        SAI1A["SAI1_A (Slave RX + LinkSync)"]
        SAI1B["SAI1_B (Slave RX / SAI4同期)"]
        MIX["6ch デジタルミキサー & Master (float32 / 1ms / 出力クランプ)"]
        SAI4B["SAI4_B (Slave TX, 32bit)"]
        UI["UI / 入力制御 (TIM3 + Button + USART3 IT)"]
    end

    subgraph Outputs["出力"]
        OUT_DAC["外部 DAC / モニター出力 (MN)"]
        OUT_REC["Main USB 録音出力 (予定: UAC 2.0)"]
        OUT_OLED["OLED / PC Simulator (USART3 115200bps)"]
    end

    IN_ADC -->|"I2S 32bit (直結)"| SAI4A --> FX --> MIX
    IN_MAIN -->|"USB Audio + Feedback (直結)"| USB_M --> RB --> MIX
    IN_FRONT -->|"USB Audio + Feedback"| F4_FRONT -->|"I2S + LinkSync (SAI4クロック同期)"| SAI1A --> MIX
    IN_REAR -->|"USB Audio + Feedback"| F4_REAR -->|"I2S (SAI4クロック同期)"| SAI1B --> MIX

    MIX --> SAI4B -->|"I2S 32bit"| OUT_DAC
    MIX -.->|"双方向化予定"| OUT_REC
    UI -->|"128x64 VRAM 非同期送信 / コマンド受信"| OUT_OLED
```

> ※ サブ機の F411 ブリッジ（`mxc-03-usb-bridge`）は **1 台につき USB ホスト 1 系統** を受け持つ構成（Front 用・Rear 用の計 2 台）で、Main USB と外部 ADC は H723 へ直結します。`SAI4_A` が生成するマスタークロック（MCLK / LRCLK 48 kHz / BCLK）を外部 ADC・外部 DAC・2 台の F411 へ分配し、全系統を単一クロックドメイン上で同期しています。

---

## ハードウェア・ファームウェア仕様

### マイコン・クロック・メモリ構成

| 項目 | 仕様（実コード準拠） |
|---|---|
| **MCU** | STM32H723ZGT6（Cortex-M7 シングルコア、FPU `fpv5-sp-d16`） |
| **ボード** | NUCLEO-H723ZG（Nucleo-144、ST-Link v3 搭載） |
| **システムクロック** | **550 MHz**（HSE Bypass 8 MHz → PLL1: M=4, N=275, P=1） |
| **オーディオクロック** | **12.288 MHz**（PLL3: M=5, N=192, P=25 → 256 × 48 kHz） |
| **USB クロック** | 48 MHz（内蔵 HSI48 → `USB_OTG_HS` 内蔵 FS PHY 使用） |
| **メモリ** | Flash 1 MB / ITCM 64 KB / DTCM 128 KB / RAM_D1 320 KB / RAM_D2 32 KB / RAM_D3 (`.sram4`) 16 KB |
| **開発言語・環境** | C++14（アプリ・DSP・UI）+ C11（HAL / USB Middleware）、STM32CubeIDE 1.17.0、GNU Tools for STM32 12.3 |
| **DSP ライブラリ** | ARM CMSIS-DSP（`arm_biquad_cascade_df1_f32` 等） |

### オーディオ・USB 仕様

| 項目 | 仕様 |
|---|---|
| **サンプリング周波数** | 48 kHz（1 ブロック = 48 フレーム = 1 ms） |
| **内部処理フォーマット** | 32-bit 浮動小数点（ステレオ L/R） |
| **USB Audio 規格** | UAC 1.0 Asynchronous（48 kHz / 16-bit / Stereo、Full-Speed） |
| **USB Feedback 方式** | 明示的 ISO IN EP (`0x81`, 3 byte, 10.14 固定小数点, `bRefresh = 2` = 4 ms) |
| **DMA 構成** | SAI4_A / SAI4_B: **BDMA** Ch0/Ch1（Circular、`.sram4` 配置）<br/>SAI1_A / SAI1_B: **DMA1** Stream0/Stream1（Circular） |
| **エフェクトチェーン** | 最大 5 スロット（`FX::MaxChainCount = 5`）、スロット別バイパス対応<br/>- Slot 0: **BassPreAmp**（Low Shelf 60 Hz / High Shelf 4 kHz、最大 +18 dB、デフォルト ON）<br/>- Slot 1: **AutoWah**（エンベロープ追従 Biquad、150–6000 Hz、デフォルトバイパス） |
| **ミキサー系統** | `I1` (ADC L) / `I2` (ADC R) / `UM` (Main USB) / `UF` (Front USB) / `UR` (Rear USB) / `MN` (Master)（各 20 ステップ調整） |

---

## ピン割り当て（CubeMX / `stm32h7xx_hal_msp.c` 準拠）

| 機能 | ペリフェラル | ピン | 役割 |
|---|---|---|---|
| **ADC 入力 & マスタークロック** | `SAI4_Block_A` (Master RX) | `PE2` (`MCLK_A`), `PE4` (`FS_A`), `PE5` (`SCK_A`), `PE6` (`SD_A`) | 外部 ADC 受信＋全系への MCLK / LRCLK / BCLK 供給 |
| **DAC 出力（モニター）** | `SAI4_Block_B` (Slave TX) | `PE3` (`SD_B`) | `SAI4_A` 同期でのステレオ 32-bit I2S 出力 |
| **Front USB (F411) 受信** | `SAI1_Block_A` (Slave RX) | `PD6` (`SD_A`) | `SAI4` 外部同期での 16-bit extended I2S 受信 |
| **Rear USB (増設) 受信** | `SAI1_Block_B` (Slave RX) | `PF6` (`SD_B`) | `SAI4` 外部同期での 16-bit extended I2S 受信 |
| **LinkSync ハンドシェイク** | `GPIO` | `PF7` (`H723_READY_OUT`), `PF8` (`F411_READY_IN`) | F411 との同期状態通知（L:`0x96A5` / R:`0x5A69` パターン検出後に High） |
| **USB Audio (Main)** | `USB_OTG_HS` (FS PHY) | `PA11` (`DM`), `PA12` (`DP`), `PA8` (`SOF`) | ホスト PC との UAC 1.0 非同期オーディオ通信 |
| **Feedback 用 LRCLK 計測** | `TIM4` (External Clock 1) | `PD12` (`TIM4_CH1`) | `SAI4_FS_A` (48 kHz) の立ち上がりエッジをカウント |
| **ロータリーエンコーダ** | `TIM3` (Encoder TI12) | `PC6` (`CH1`), `PC7` (`CH2`) | 音量・チャンネル操作（×4 デコード、4 カウント＝1 ステップ） |
| **ユーザーボタン** | `BSP_PB` (`EXTI15_10`) | オンボード青ボタン (`BUTTON_USER`) | 短押し: 決定/モード切替 (`E`)、500 ms 以上長押し: ホーム復帰 (`R`) |
| **OLED シミュレータ / UART** | `USART3` (`COM1`) | ST-Link VCP (`115200 bps`) | `0xFF 0xAA` + 1024 byte VRAM 送信、キーボードコマンド受信 |

---

## ディレクトリ・モジュール構成

```text
MXC-03/
├── Core/
│   ├── Inc/
│   │   ├── audio_system.hpp        # オーディオ設定、変換/クランプ、DMAバッファ宣言、Mixer状態
│   │   ├── audio_ring_buffer.hpp   # std::atomic ロックフリー・リングバッファ (オーバーラン保護付き)
│   │   ├── audio_pipeline.hpp      # 1 ms オーディオブロック処理・ミキシングパイプライン
│   │   ├── link_sync.hpp           # F411 間 I2S LinkSync 受信ハンドシェイク・フェードイン制御
│   │   ├── effector.hpp            # エフェクター抽象基底クラス
│   │   ├── effects_chain.hpp       # 5スロット・エフェクトチェーン管理
│   │   ├── bass_preamp.hpp         # 2バンド・ベースプリアンプ (Low/High Shelf)
│   │   ├── auto_wah.hpp            # エンベロープ追従オートワウ
│   │   ├── display_engine.hpp      # 128x64 1bpp VRAM 描画・非同期 UART 転送
│   │   ├── font5x7_ascii.hpp       # 5x7 ASCII ビットマップフォント
│   │   ├── ui_controller.hpp       # 3モード UI ステートマシン
│   │   └── ui_input_manager.hpp    # TIM3 エンコーダ / ボタン / UART 入力統合
│   └── Src/
│       ├── main.cpp                # ペリフェラル初期化、NVIC 優先度設定、HAL コールバック配線
│       ├── audio_system.cpp        # DMAバッファ (.sram4配置含む)・リングバッファ実体
│       ├── audio_pipeline.cpp      # ADC → FX → 3系統 USB ミックス → 出力クランプ処理
│       ├── link_sync.cpp           # LinkSync 3状態ハンドシェイク・切断監視
│       ├── effects_chain.cpp       # エフェクトチェーン実行
│       ├── bass_preamp.cpp         # CMSIS-DSP Biquad 係数計算・フィルタ処理
│       ├── auto_wah.cpp            # ステレオ対応エンベロープ検出・動的フィルタ更新
│       ├── display_engine.cpp      # 描画プリミティブ・HAL_UART_Transmit_IT 転送管理
│       ├── ui_controller.cpp       # テーブル駆動メーター描画・ゲイン調整コマンド処理
│       └── ui_input_manager.cpp    # 入力ポーリング・長押し判定
├── Middlewares/ST/STM32_USB_Device_Library/Class/AUDIO/
│   ├── Inc/usbd_audio.h            # UAC 1.0 定義（非同期 Feedback 拡張）
│   └── Src/usbd_audio.c            # UAC 1.0 + TIM4/SOF 計測 Feedback + Alt切替制御
├── USB_DEVICE/
│   ├── App/usbd_audio_if.c         # USB 受信 → mainUSBRxBuffer 橋渡し
│   ├── App/usbd_desc.c             # USB デバイスディスクリプタ（Product: "MXC-03"）
│   └── Target/usbd_conf.c          # USB_OTG_HS FIFO 設定 (RX:0x200, TX0:0x80, TX1:0x172)
├── Simulation/
│   └── oled_simulator.py           # Pygame による 128x64 OLED ライブシミュレータ
└── MXC-03.ioc                      # STM32CubeMX 構成ファイル
```

---

## リアルタイム処理フロー

1. **割り込み駆動のオーディオパイプライン（1 ms 周期 / 最優先）**
   - `SAI4_Block_A`（ADC 受信）の BDMA Half/Full 完了コールバック（`HAL_SAI_RxHalfCpltCallback` / `HAL_SAI_RxCpltCallback`）から `AudioPipeline::onMainAdcHalfComplete()` / `onMainAdcFullComplete()` を呼び出し、48 フレーム（1 ms）単位で処理を実行します。
   - 処理順：
     1. ADC 入力（`I1` / `I2`）を 32-bit int → float 変換＆ゲイン適用
     2. `FX::processChain()` で有効なエフェクトチェーンを通過（楽器入力のみに適用）
     3. `mixMainUSBAudio()` で `mainUSBRxBuffer`（H723 USB）を加算
     4. `mixFrontUSBAudio()` で `frontUSBRxBuffer`（F411 #1 I2S、LinkSync 確立時のみ＋20 ms フェードイン）を加算
     5. `mixRearUSBAudio()` で `rearUSBRxBuffer`（F411 #2 I2S）を加算
     6. `processOutput()` でマスターゲイン適用・`[-1.0f, 1.0f]` クランプ＋NaN ガード後に int32 変換して `monitorTxBuffer`（`SAI4_Block_B`）へ出力
2. **メインループ（非リアルタイム処理）**
   - `LinkSync::pollDisconnect()` による `F411_READY_IN` 監視と切断時のバッファクリア／ロック解除
   - `UiInput::processLoop()` によるロータリーエンコーダ・ボタン長押し処理、必要時の画面再描画、および非ブロッキング UART 送信 (`Display::processPendingTx()`)

---

## ビルド・実行方法

### 1. ファームウェアのビルド＆書き込み
1. **STM32CubeIDE 1.17.0** で本プロジェクト（`MXC-03`）を開く。
2. `Project → Build All` でビルド。
3. NUCLEO-H723ZG を ST-Link で接続し、`Run → Debug` で書き込み・実行。

### 2. Python OLED シミュレータの起動（任意）
```bash
pip install pyserial pygame
cd Simulation
# oled_simulator.py 内の COM_PORT（デフォルト 'COM3'）を環境に合わせて変更
python oled_simulator.py
```

**操作方法（シミュレータのキーボード ／ 実機エンコーダ＋ボタン共通）：**
- `A` / `D`（エンコーダ左／右回転）：マスター音量調整、チャンネル選択、選択チャンネルの音量調整
- `E`（ユーザーボタン短押し）：モード遷移（`Home(Master)` → `SelectChannel` → `AdjustChannelVol` ⇄ `SelectChannel`）
- `R`（ユーザーボタン 500 ms 長押し）：ホーム画面（`HomeAdjustMasterVol`）へ復帰

---

## 既知の課題・今後の予定

- [x] **#001 Apple デバイスで最初の 1 回のみ再生できない問題** — `SET_INTERFACE(1, 1)` での即時 Feedback プライミング、全フレーム再投入、UAC 1.0 ディスクリプタ修正により解消（F411 にて実機検証済み・H723 へ同一実装を反映済み）。
- [x] **#004 オーディオ出力クリッピング保護・リングバッファ保護・割り込み優先度整理・UART 非ブロッキング化** — 完了。
- [x] **#005 `main.cpp` モジュール分割・UI テーブル駆動化・DSP 細部と未使用コード整理** — 完了。
- [ ] **#003 / #006 録音デバイス（USB Audio IN）対応 & TinyUSB (UAC 2.0) 移行** — メイン機（H723）側の USB スタックを TinyUSB (UAC 2.0) へ移行し、再生＋録音の双方向オーディオを実現予定。
- [ ] **#002 PS4 / Nintendo Switch などのコンソール機が USB Feedback に非対応な問題** — コンソール接続を集約する F411 (`mxc-03-usb-bridge`) 側で、Feedback 未回収ホストを自動判定してソフト側レート追従を行う対策を予定。
- [ ] 実機 OLED ディスプレイ接続およびエフェクトパラメータの UI 操作対応。

---

## ライセンス

- ユーザー実装コード（C++ オーディオ処理・DSP・UI・シミュレータ）: BSD 3-Clause（詳細は [LICENSE.md](LICENSE.md) 参照）
- STM32 HAL / CMSIS / USB Middleware: STMicroelectronics / ARM の各ライセンスに従います。
