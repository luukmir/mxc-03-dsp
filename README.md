# MXC-03 (`mxc-03-dsp`) — STM32H723 + STM32F411 マルチ USB オーディオミキサー & ベース用マルチエフェクター

**MXC-03** は、STM32H723ZG（Cortex-M7 @ 550 MHz）をメイン DSP／デジタルミキサーとし、外部サブマイコン（STM32F411CE: [`mxc-03-usb-bridge`](https://github.com/luukmir/mxc-03-usb-bridge)、1 台につき USB 1 系統）と I2S 連携させることで、**楽器入力（ADC）＋最大 3 系統の独立 USB Audio 入力を単一のマスタークロック上でリアルタイムにミキシング・エフェクト処理できる自作オーディオインターフェース／ミキサー**です。

> 本リポジトリ（`mxc-03-dsp`）は **メイン機（STM32H723ZG）** のファームウェアです。  
> サブ USB 入力ブリッジ（STM32F411CE）側の実装は **[`mxc-03-usb-bridge`](https://github.com/luukmir/mxc-03-usb-bridge)** リポジトリにあります。

---

## プロジェクトの狙い・技術的ハイライト

一般的な USB オーディオインターフェースは 1 台のホスト機器（PC 等）しか接続できませんが、実運用では **「PC（DAW / 通話）＋スマホ・タブレット（音源再生）＋ゲーム機」＋「ベース等の楽器」を 1 台で同時に鳴らしたい** 場面が多くあります。

本プロジェクトでは、以下の組込みオーディオ特有の課題をハードウェア・ソフトウェアの両面から解決しています。

1. **異種クロックドメインの完全同期と双方向 USB Audio（TinyUSB UAC 1.0 Full-Duplex）**
   - USB スタックに **TinyUSB v0.21.0** を採用し、**48 kHz / 16-bit / Stereo の再生（Speaker OUT `0x01`）＋録音（Mic IN `0x82`）＋明示的 Feedback（ISO IN `0x81`, 10.14 固定小数点 3 byte, `bRefresh = 0`）** を単一の Full-Speed PHY 上でフルデュプレックス動作させています。
   - 再生側では、外部クロック入力モードの `TIM4`（`PD12`）で SAI4 の LRCLK (48 kHz) エッジ数を 32 パケット (32 ms) ごとに実測し、`mainUSBRxBuffer` 残量トリム（目標 512 frames）を合成して `tud_audio_fb_set()` へ渡すことで、ホストと SAI4 のクロック差を吸収します（ホスト音量・ミュートも L/R 事前計算ゲインで反映）。
   - さらに **Feedback 非対応ホスト（Nintendo Switch / PS4 等）向けソフトウェア ASRC ＋ 2 段階ハイブリッド自動判別（`AudioResampler`）** を Main USB 再生パスにも搭載しています。PC / Apple では `FeedbackLocked`（ビットパーフェクト・バイパス）を維持しつつ、Feedback EP を読まない／無視するホストを検知すると自動で **16-tap ポリフェーズ Windowed-Sinc FIR（Kaiser 窓 $\beta=8.5$, 64 相＋相間線形補間）＋臨界減衰 PI 制御（±1.5%）** へクリックレス移行し、無用な `ep_fb` 再投入も停止します（F411 と同一モジュールを共有）。
   - 録音側では、`AudioPipeline::RecordSource`（`SYS` タブの `Loopback OFF`: **ADC 楽器入力＋FX 適用後 (`AdcPostFx`)** / `Loopback ON`: **マスターミックス (`MasterLoopback`)** で切替可能）から `mainUSBTxBuffer` へ書き込み、`tud_audio_tx_done_isr()` 内でバッファ残量に応じて **47 / 48 / 49 frames（188 / 192 / 196 B）** を動的選択することで、±2.08% までのクロック偏差でもオーバーラン／アンダーランなく安定録音できます。
2. **2 マイコン間 I2S 接続の位相・ビットずれ防止（独自 LinkSync プロトコル）**
   - I2S Slave TX（F411）↔ SAI Slave RX（H723）は起動順やクロック投入タイミングによって 1 ビット／1 フレームずれて爆音ノイズになる問題があります。
   - そこで Front（`PF7` / `PF8`）・Rear（`PG1` / `PF9`）各 2 線のハンドシェイクと **L/R 独立の同期用ダミーパターン（L: `0x96A5` / R: `0x5A69`）** を導入し、8 ブロック連続一致でビットずれ・L/R 反転がないことを確認したのち、実音声への切替完了を待ってから 20 ms フェードインで開くことで、起動順を問わず 2 系統独立して無ノイズ接続できます。
3. **リアルタイム DSP（C++14 / CMSIS-DSP / ロックフリー設計）**
   - 48 kHz / 1 ms（48 フレーム）ブロック単位で 32-bit float 内部処理を実行し、出力前に `[-1.0f, 1.0f]` クランプと NaN ガードで安全に int32 へ変換します。
   - USB 受信割り込みと SAI DMA 割り込み間のデータ受け渡しは `std::atomic` ベースの **オーバーフロー保護付きロックフリー・リングバッファ** (`AudioRingBuffer`) を使用し、割り込み優先度は短時間・確定的な USB (`1`) > オーディオメイン DMA (`2`) > サブオーディオ DMA (`3`) > SysTick (`10`) > UI (`12–15`) へ階層化することで、重い DSP / ASRC 処理中でも USB ISO フレーム欠落を防いでいます。
   - 拡張可能な最大 5 スロット・エフェクトチェーン（抽象基底クラス `Effector`）を設計しており、EQ / 歪み系 / モジュレーション系 / 空間系などを自由に組み込めます（現在は **Bass Preamp（2 バンド・シェルフ EQ）** と **Auto-Wah（ステレオ対応エンベロープ追従フィルタ）** を実装済み）。
4. **1.47" カラー IPS (`320×172`) 向け 1 エンコーダ 1 ボタン UI と高速 PC シミュレータ**
   - 実機 **1.47" ST7789 IPS (`320×172`)** を見据えた 18 色インデックスカラー描画エンジン (`Display`, 55 KB VRAM) とピクセルグリッド設計の高精細フォント (`font_modern.hpp`) を搭載し、**`MIX` / `FX` / `TUNE` / `SYS`** の 4 タブを 1 エンコーダ＋1 ボタン（短押し／長押し・速度感応アクセラレーション付き）で操作できます。
   - **6 ストリップ・リアルタイムレベルメーター (`AudioMeter`)**（dB バリスティクス・ピークホールド・CLIP 警告・Mono/Stereo 入力切替）、**自己記述型 FX パラメータ編集**、**5 弦ベース `B0 (30.87 Hz)` 対応 YIN クロマチックチューナー (`PitchTuner`)**、および **内蔵 Flash 設定不揮発保存 (`SettingsStorage`, 3 秒デバウンス自動保存＋起動時コンパクション＋`Factory Reset`)** を統合しています。
   - PC 上の Python シミュレータ (`Simulation/oled_simulator.py`) とは `USART3` (`2 Mbps`) 上で **水平 Dirty Span ハイブリッド 1B/2B RLE 差分圧縮＋フレーム原子表示** によりテアリングなしでリアルタイム連動します。

---

## システム全体構成

```mermaid
flowchart LR
    subgraph Inputs["入力 (8ch / 4 系統)"]
        IN_ADC["1. 楽器入力 (外部 ADC: 2ch)"]
        IN_MAIN["2. Main USB ホスト (PC / タブレット / コンソール)"]
        IN_FRONT["3. Front USB ホスト (モバイル / コンソール)"]
        IN_REAR["4. Rear USB ホスト (モバイル / コンソール)"]
    end

    subgraph Bridges["サブ USB-I2S ブリッジ (F411 x 2台)"]
        F4_FRONT["F411 #1 (UAC1.0 Async + ASRC → I2S TX)"]
        F4_REAR["F411 #2 (UAC1.0 Async + ASRC → I2S TX)"]
    end

    subgraph H723["メイン機: mxc-03-dsp (STM32H723ZG @ 550 MHz)"]
        SAI4A["SAI4_A (Master RX / 48kHz クロック親)"]
        USB_RX["USB_OTG_HS RX (UAC1.0 OUT + Feedback)"]
        FX["FX Chain (最大 5 スロット: EQ / 歪み / 変調 / 空間系 など)"]
        RB_RX["mainUSBRxBuffer + AudioResampler (ASRC)"]
        SAI1A["SAI1_A (Slave RX + LinkSync)"]
        SAI1B["SAI1_B (Slave RX + LinkSync)"]
        MIX["8ch 入力デジタルミキサー & Master (float32)"]
        RB_TX["mainUSBTxBuffer (Lock-Free SPSC)"]
        USB_TX["USB_OTG_HS TX (UAC1.0 Mic IN / 47-49f)"]
        SAI4B["SAI4_B (Slave TX / I2S 32bit)"]
        UI["UI / 入力制御 (TIM3 + Button + USART3)"]
    end

    subgraph Outputs["出力"]
        OUT_REC["Main USB 録音出力 (PC / Mac へ Mic IN)"]
        OUT_DAC["外部 DAC / モニター出力 (MN)"]
        OUT_OLED["1.47 in ST7789 IPS / PC Simulator"]
    end

    IN_ADC -->|"I2S 32bit"| SAI4A --> FX -->|"2ch"| MIX
    IN_MAIN -->|"USB Audio OUT + FB"| USB_RX --> RB_RX -->|"2ch"| MIX
    IN_FRONT -->|"USB Audio + FB"| F4_FRONT -->|"I2S + LinkSync"| SAI1A -->|"2ch"| MIX
    IN_REAR -->|"USB Audio + FB"| F4_REAR -->|"I2S + LinkSync"| SAI1B -->|"2ch"| MIX

    FX -->|"Loopback OFF"| RB_TX
    MIX -.->|"Loopback ON"| RB_TX
    RB_TX --> USB_TX -->|"USB Audio IN"| OUT_REC
    MIX --> SAI4B -->|"I2S 32bit"| OUT_DAC
    UI -->|"320x172 差分RLE (2Mbps)"| OUT_OLED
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
| **オーディオクロック** | **12.288 MHz**（本番設計値 PLL3: M=5, N=192, P=25, FRACN=0 → 256 × 48 kHz ※ Nucleo 検証用に `PLL3N=190, FRACN=6240` で校正中、`main.cpp` に戻し手順記載） |
| **USB クロック** | 48 MHz（内蔵 HSI48 → `USB_OTG_HS` 内蔵 FS PHY 使用） |
| **メモリ** | Flash 1 MB（ファームウェア `896 KB` Sector 0–6 ＋ 設定領域 `FLASH_CFG 128 KB` Sector 7 `0x080E0000`） / ITCM 64 KB / DTCM 128 KB / RAM_D1 320 KB / RAM_D2 32 KB / RAM_D3 (`.sram4`) 16 KB |
| **開発言語・環境** | C++14（アプリ・DSP・UI・USB 制御）+ C11（HAL / TinyUSB）、STM32CubeIDE 1.17.0、GNU Tools for STM32 12.3 |
| **DSP ライブラリ** | ARM CMSIS-DSP（`arm_biquad_cascade_df1_f32` 等） |
| **USB スタック** | **TinyUSB v0.21.0**（Synopsys DWC2 ドライバ、ベアメタル `OPT_OS_NONE`、最小構成ベンダリング） |

### オーディオ・USB 仕様

| 項目 | 仕様 |
|---|---|
| **サンプリング周波数** | 48 kHz（1 ブロック = 48 フレーム = 1 ms） |
| **内部処理フォーマット** | 32-bit 浮動小数点（ステレオ L/R） |
| **USB Audio 規格** | **UAC 1.0 Full-Duplex Asynchronous**（48 kHz / 16-bit / Stereo 再生＋録音、Full-Speed、VID `0x0483` / PID `0x5731`） |
| **USB エンドポイント** | `0x01` Speaker ISO OUT (196 B) / `0x81` Explicit Feedback ISO IN (3 B, 10.14 形式, `bRefresh = 0`) / `0x82` Mic ISO IN (196 B, 47–49 frames 動的制御) |
| **USB 音量・ミュート** | Speaker / Mic 独立 Feature Unit（`-80.0 dB`〜`0.0 dB`、0.5 dB 刻み、Master / L / R 対応） |
| **Main USB ソフトウェア ASRC** | `AudioResampler::Controller`（F411 と共通モジュール）<br/>- Feedback 対応ホスト: ビットパーフェクト・バイパス（`mode = 1: FeedbackLocked`）<br/>- Feedback 非対応ホスト: 2 段階自動判別（`mode = 2: AsrcNoFbPoll` / `mode = 3: AsrcFbIgnored`: `|err| > 224` かつ 100 ms 窓非収束 400 ms で OS バースト誤爆を防止）→ **16-tap ポリフェーズ Windowed-Sinc FIR（Kaiser 窓 β=8.5, 64 相＋相間線形補間, 4.1 KB Flash）**＋臨界減衰 PI 制御（±1.5%） |
| **録音ソース選択** | `AudioPipeline::RecordSource` — `SYS` タブの `Loopback` で切替可能（`OFF`: `AdcPostFx` ADC 楽器入力＋FX 適用後 / `ON`: `MasterLoopback` マスターミックス） |
| **DMA 構成** | SAI4_A / SAI4_B: **BDMA** Ch0/Ch1（Circular、`.sram4` 配置）<br/>SAI1_A / SAI1_B: **DMA1** Stream0/Stream1（Circular） |
| **エフェクトチェーン** | 最大 5 スロット（`FX::MaxChainCount = 5`：EQ / 歪み系 / モジュレーション系 / 空間系などへ拡張可能）、スロット別バイパス対応（初期状態すべて BYPASS）、`EffectParamDesc` による自己記述パラメータ API・スレッドセーフ（atomic）更新<br/>- 実装済み Slot 0: **BassPreAmp**（Low Shelf 60 Hz / High Shelf 4 kHz、最大 +18 dB、VOL 0–150%）<br/>- 実装済み Slot 1: **AutoWah**（エンベロープ追従 Biquad、SENS / RESO / MIX / GAIN） |
| **ミキサー系統** | **8ch 入力（2 Mono / 1 Stereo ADC ＋ 3 Stereo USB）＋ Master 出力**<br/>UI ストリップ：Mono 時 6 ストリップ（`In 1` / `In 2` / `USB 1` / `USB 2` / `USB 3` / `Master`）、Stereo 時 5 ストリップ（`Stereo In` / `USB 1–3` / `Master`）、1% 刻み＋速度感応エンコーダ加速（`1x→2x→5x→10x`） |
| **レベルメーター / チューナー** | `AudioMeter`（ISR ロックフリーピーク取得 → メインループ `-48..0 dB` 減衰・ピークホールド・CLIP ラッチ）<br/>`PitchTuner`（ADC ドライ音 8 倍デシメーション → 6 kHz メインループ YIN ピッチ検出、`B0 30.87 Hz` 対応、A4 基準 438–445 Hz、サイレントチューニング用 `MUTE/THRU` 切替） |
| **設定の不揮発保存** | `SettingsStorage`（内蔵 Flash Sector 7 `0x080E0000` / 128 KB に 192 B CRC32 付きレコードをログ追記、最大 682 スロット）<br/>- ミキサー音量・Input Mode・Loopback・FX バイパス/パラメータ・Tuner A4/Mute を変更後 **3 秒静止で自動保存**（~0.3 ms、無変更スキップ）<br/>- 起動時（オーディオ DMA 開始前）に 600 スロット到達で自動コンパクション、`SYS` タブから 2 段階確認付き `Factory Reset` に対応 |

---

## ピン割り当て（CubeMX / `stm32h7xx_hal_msp.c` 準拠）

| 機能 | ペリフェラル | ピン | 役割 |
|---|---|---|---|
| **ADC 入力 & マスタークロック** | `SAI4_Block_A` (Master RX) | `PE2` (`MCLK_A`), `PE4` (`FS_A`), `PE5` (`SCK_A`), `PE6` (`SD_A`) | 外部 ADC 受信＋全系への MCLK / LRCLK / BCLK 供給 |
| **DAC 出力（モニター）** | `SAI4_Block_B` (Slave TX) | `PE3` (`SD_B`) | `SAI4_A` 同期でのステレオ 32-bit I2S 出力 |
| **Front USB (F411 #1) 受信** | `SAI1_Block_A` (Slave RX) | `PD6` (`SD_A`) | `SAI4` 外部同期での 16-bit extended I2S 受信 |
| **Rear USB (F411 #2) 受信** | `SAI1_Block_B` (Slave RX) | `PF6` (`SD_B`) | `SAI4` 外部同期での 16-bit extended I2S 受信 |
| **LinkSync ハンドシェイク (Front)** | `GPIO` | `PF7` (`H723_READY_OUT`), `PF8` (`F411_READY_IN`) | F411 #1 との同期状態通知（L:`0x96A5` / R:`0x5A69` パターン検出後に High） |
| **LinkSync ハンドシェイク (Rear)** | `GPIO` | `PG1` (`H723_REAR_READY_OUT`), `PF9` (`F411_REAR_READY_IN`) | F411 #2 との同期状態通知（Front と同一プロトコルで独立制御） |
| **USB Audio (Main)** | `USB_OTG_HS` (FS PHY) | `PA11` (`DM`), `PA12` (`DP`)（VBUS sensing OFF） | ホスト PC との UAC 1.0 Full-Duplex 非同期オーディオ通信 |
| **Feedback 用 LRCLK 計測** | `TIM4` (External Clock 1) | `PD12` (`TIM4_CH1`) | `SAI4_FS_A` (48 kHz) の立ち上がりエッジをカウント |
| **ロータリーエンコーダ** | `TIM3` (Encoder TI12) | `PC6` (`CH1`), `PC7` (`CH2`) | 音量・チャンネル操作（×4 デコード、4 カウント＝1 ステップ） |
| **ユーザーボタン** | `BSP_PB` (`EXTI15_10`) | オンボード青ボタン (`BUTTON_USER`) | 短押し: 決定/トグル、500 ms 以上長押し: 戻る / タブ選択バー切替 |
| **ディスプレイシミュレータ / UART** | `USART3` (`COM1`) | ST-Link V3 VCP (`2,000,000 bps`) | `0xFF 0xAD` 水平 Dirty Span ハイブリッド RLE 送信、コマンド／`'S'` 再同期受信 |

---

## ディレクトリ・モジュール構成

```text
MXC-03/
├── Core/
│   ├── Inc/
│   │   ├── audio_system.hpp        # オーディオ設定、変換/クランプ、DMAバッファ宣言、Mixer状態
│   │   ├── audio_ring_buffer.hpp   # std::atomic ロックフリー・リングバッファ (オーバーラン保護付き)
│   │   ├── audio_resampler.hpp     # ソフトウェア ASRC (分離カーネル) + 2段階 Feedback 自動判別 + PI制御 (F411共通)
│   │   ├── audio_pipeline.hpp      # 1 ms オーディオブロック処理・Mono/Stereo切替・録音ソース切替
│   │   ├── audio_meter.hpp         # ロックフリー 6ストリップ・ピークレベルメーター (dBバリスティクス・ピークホールド・CLIP)
│   │   ├── pitch_tuner.hpp         # 5弦ベース対応 YIN クロマチックチューナー (6 kHz デシメーション)
│   │   ├── link_sync.hpp           # F411 間 I2S LinkSync 2ch 受信ハンドシェイク・フェードイン制御
│   │   ├── tusb_config.h           # TinyUSB 設定 (STM32H7 rhport 0 FS, UAC 1.0 Full-Duplex)
│   │   ├── usb_hw.h                # USB_OTG_HS クロック/GPIO/NVIC 初期化 & VBUS sensing OFF
│   │   ├── usb_descriptors.h       # UAC 1.0 インターフェース/EP/Entity ID・フォーマット定義
│   │   ├── usb_audio_app.hpp       # TinyUSB 音声状態 API・Live Expressions 診断構造体 (gUsbAudioDbg)
│   │   ├── effector.hpp            # エフェクター抽象基底クラス + EffectParamDesc 自己記述メタデータ
│   │   ├── effects_chain.hpp       # 5スロット・エフェクトチェーン管理 (atomic バイパス)
│   │   ├── bass_preamp.hpp         # 2バンド・ベースプリアンプ (Low/High Shelf, UI パラメータ公開)
│   │   ├── auto_wah.hpp            # エンベロープ追従オートワウ (UI パラメータ公開)
│   │   ├── display_engine.hpp      # 320x172 インデックスカラー描画・水平 Dirty Span RLE 転送
│   │   ├── font5x7_ascii.hpp       # 5x7 ASCII ビットマップフォント (小バッジ用)
│   │   ├── font_modern.hpp         # ピクセルグリッド設計高精細フォント (Small 9px / Medium 11px / Large 32px)
│   │   ├── settings_storage.hpp    # 内蔵 Flash Sector 7 (CRC32 + 3秒オートセーブ + 起動時コンパクション)
│   │   ├── ui_controller.hpp       # 4タブ UI ステートマシン (MIX / FX / TUNE / SYS)
│   │   └── ui_input_manager.hpp    # TIM3 速度感応アクセラレーション / ボタン / UART イベントキュー
│   └── Src/
│       ├── main.cpp                # ペリフェラル初期化、TinyUSB 起動、NVIC 優先度設定、HAL コールバック配線
│       ├── audio_system.cpp        # DMAバッファ (.sram4配置含む)・RX/TX リングバッファ実体
│       ├── audio_resampler.cpp     # 16-tap ポリフェーズ Windowed-Sinc FIR カーネル、PI ループ、自動判別ステートマシン
│       ├── audio_pipeline.cpp      # ADC (Mono/Stereo) → チューナータップ → FX → 録音 → 3系統USB → メーター＆出力
│       ├── audio_meter.cpp         # 6ストリップ・レベルメーター計算
│       ├── pitch_tuner.cpp         # YIN (CMNDF + 放物線補間 + 3点メディアン) ピッチ検出
│       ├── link_sync.cpp           # LinkSync Front/Rear 独立ハンドシェイク・切断監視
│       ├── usb_hw.c                # OTG_HS ハードウェア初期化・tusb_time_millis_api()
│       ├── usb_descriptors.c       # UAC 1.0 Full-Duplex ディスクリプタ一式 ("MXC-03", PID 0x5731)
│       ├── usb_audio_app.cpp       # TinyUSB 制御/RX/TX コールバック・TIM4 Feedback・動的 Mic パケット制御
│       ├── effects_chain.cpp       # エフェクトチェーン実行 (全スロット初期バイパス)
│       ├── bass_preamp.cpp         # CMSIS-DSP Biquad 係数計算・atomic パラメータ制御
│       ├── auto_wah.cpp            # ステレオ対応エンベロープ検出・atomic パラメータ制御
│       ├── display_engine.cpp      # 描画プリミティブ・高精細フォント・ハイブリッド 1B/2B RLE 非同期送信
│       ├── settings_storage.cpp    # Flash Word (32B) ログ追記・CRC32検証・Factory Reset 実装
│       ├── ui_controller.cpp       # 4タブ UI (6ストリップ・ブロックメーター/ペダルボードFX/チューナー/SYS設定)
│       └── ui_input_manager.cpp    # 入力ポーリング・デバウンス・長押し・速度加速・UART エラー復帰
├── Middlewares/Third_Party/tinyusb/
│   ├── LICENSE                     # TinyUSB MIT License
│   └── src/                        # TinyUSB v0.21.0 最小構成 (core / audio_device / dwc2_stm32)
├── Simulation/
│   └── oled_simulator.py           # Pygame による 1.47" (320x172) ST7789 IPS ライブシミュレータ (`uv run` 対応)
└── MXC-03.ioc                      # STM32CubeMX 構成記録（以降コード生成不使用・手動管理）
```

---

## リアルタイム処理フロー

1. **USB 割り込み（`OTG_HS_IRQHandler` / 優先度 1）**
   - `tud_int_handler(0)` 経由で `tud_audio_rx_done_isr()`（受信 → `mainUSBRxBuffer` 書き込み＋TIM4/残量 Feedback 更新）、`tud_audio_fb_done_isr()`（Feedback ACK/未回収の監視と `AsrcNoFbPoll` 時の再投入停止）、および `tud_audio_tx_done_isr()`（`mainUSBTxBuffer` → 47/48/49 frames 動的送信）を最優先・短時間で実行し、ISO フレーム欠落を防止します。
2. **割り込み駆動のオーディオパイプライン（1 ms 周期 / 優先度 2）**
   - `SAI4_Block_A`（ADC 受信）の BDMA Half/Full 完了コールバック（`HAL_SAI_RxHalfCpltCallback` / `HAL_SAI_RxCpltCallback`）から `AudioPipeline::onMainAdcHalfComplete()` / `onMainAdcFullComplete()` を呼び出し、48 フレーム（1 ms）単位で処理を実行します。
   - 処理順：
     1. ADC 入力（`I1` / `I2`）を 32-bit int → float 変換＆ゲイン適用
     2. `FX::processChain()` で有効なエフェクトチェーンを通過（楽器入力のみに適用）
     3. `RecordSource::AdcPostFx` 時、`captureMainUSBAudio()` で FX 適用後のステレオ音声を `mainUSBTxBuffer` へ書き込み
     4. `mixMainUSBAudio()` で `UsbAudio::processSpeakerBlock()`（`AudioResampler` 経由の `mainUSBRxBuffer`、ホスト音量・ミュート反映）を加算
     5. `mixFrontUSBAudio()` で `frontUSBRxBuffer`（F411 #1 I2S、LinkSync 確立時のみ＋20 ms フェードイン）を加算
     6. `mixRearUSBAudio()` で `rearUSBRxBuffer`（F411 #2 I2S、LinkSync 確立時のみ＋20 ms フェードイン）を加算
     7. `RecordSource::MasterLoopback` 時、`captureMainUSBAudio()` でマスターゲイン適用後のミックス音声を `mainUSBTxBuffer` へ書き込み
     8. `processOutput()` でマスターゲイン適用・`[-1.0f, 1.0f]` クランプ＋NaN ガード後に int32 変換して `monitorTxBuffer`（`SAI4_Block_B`）へ出力
3. **メインループ（非リアルタイム処理）**
   - `tud_task()` による TinyUSB 制御転送（EP0 Set/Get Interface、Feature Unit 音量・ミュート等）の処理
   - `LinkSync::pollDisconnect()` による Front / Rear 両 `F411_READY_IN` 監視と切断時のバッファクリア／ロック解除
   - `UiInput::processLoop()` によるロータリーエンコーダ・ボタン長押し処理、必要時の画面再描画、および非ブロッキング UART 送信 (`Display::processPendingTx()`)

---

## ビルド・実行方法

### 1. ファームウェアのビルド＆書き込み
1. **STM32CubeIDE 1.17.0** で本プロジェクト（`MXC-03`）を開く。
2. `Project → Build All` でビルド。
3. NUCLEO-H723ZG を ST-Link で接続し、`Run → Debug` で書き込み・実行。

### 2. Python 1.47" ST7789 シミュレータの起動（任意）
PEP 723 メタデータ対応のため、`uv` 経由で依存関係を自動解決して 1 コマンドで起動できます（ST-Link COM ポート自動検出、既定 2 Mbps）：
```bash
uv run Simulation/oled_simulator.py
# COM ポートを手動指定する場合:
uv run Simulation/oled_simulator.py COM3
```

**操作方法（シミュレータ ／ 実機 1 エンコーダ＋1 ボタン共通）：**
- `A` / `D` / `←` / `→` / マウスホイール（エンコーダ回転）：Master 音量調整（1% 刻み＋速度加速）、メニュー・チャンネル・FX スロット選択、パラメータ編集、チューナー基準ピッチ（A4）調整
- `E` / `Space` / `Enter`（ボタン短押し）：決定・編集切替・ON/OFF トグル（`TUNE` 画面では `MUTE / THRU` 切替）
- `R` / `Esc` / `Backspace`（ボタン 500 ms 長押し）：1 階層戻る、トップ階層では上部タブバー（`MIX / FX / TUNE / SYS`、ライブプレビュー付き）へ切替
- `S`（シミュレータのみ）：フルフレーム強制再同期

---

## 既知の課題・今後の予定

- [x] **#001 Apple デバイスで最初の 1 回のみ再生できない問題** — `SET_INTERFACE(1, 1)` での即時 Feedback プライミング、全フレーム再投入、UAC 1.0 ディスクリプタ修正により解消（F411 にて実機検証済み・H723 へ同一実装を反映済み）。
- [x] **#004 オーディオ出力クリッピング保護・リングバッファ保護・割り込み優先度整理・UART 非ブロッキング化** — 完了。
- [x] **#005 `main.cpp` モジュール分割・UI テーブル駆動化・DSP 細部と未使用コード整理** — 完了。
- [x] **#003 / #006 TinyUSB (UAC 1.0 Full-Duplex) 移行 & 録音デバイス（USB Audio IN）対応** — メイン機（H723）の USB スタックを TinyUSB v0.21.0 へ移行し、48 kHz / 16-bit / Stereo の再生＋録音同時動作（Explicit Feedback＋47–49 frames 動的 TX 制御＋録音ソース切替基盤）を実現完了。
- [x] **#002 / #13 PS4 / Nintendo Switch などのコンソール機が USB Feedback に非対応な問題 & ASRC Step 2 高音質化** — F411 (`mxc-03-usb-bridge`) および H723 (`mxc-03-dsp`) の両方に共通モジュール `AudioResampler`（**Stage 2: 16-tap ポリフェーズ Windowed-Sinc FIR [Kaiser 窓 β=8.5, 64 相＋線形補間]**＋臨界減衰 PI 制御＋2 段階ハイブリッド自動判別）と USB 最優先の NVIC 階層を実装済み。
- [x] **#16 1.47" (`320×172`) 1 エンコーダ 1 ボタン UI 全面刷新（6 ストリップ・レベルメーター / Mono・Stereo 切替 / 自己記述 FX 編集 / YIN クロマチックチューナー / Loopback 録音ソース切替）** — 完了。
- [x] **#27 設定の不揮発保存（内蔵 Flash Sector 7 への CRC32 付き 3 秒自動保存・起動時自動コンパクション・Factory Reset）** — 完了。
- [x] **#22 GitHub Actions CI 導入（独立 `Makefile` による ARM クロスビルド・シンボル検証・ASan/UBSan ホスト C++ ユニットテスト）** — 完了。
- [x] **#15 Rear USB (`SAI1_B` / `PF6`) の LinkSync 2 チャンネル対応（`PG1` / `PF9` 独立ハンドシェイク＋20 ms フェードイン）** — 完了（実機確認済み）。
- [ ] **#17 実機 1.47" (`320×172`) ST7789 IPS ディスプレイ SPI DMA ドライバ実装**。

---

## ライセンス

- ユーザー実装コード（C++ オーディオ処理・DSP・UI・USB アプリ・シミュレータ）: BSD 3-Clause（詳細は [LICENSE.md](LICENSE.md) 参照）
- TinyUSB v0.21.0: MIT License（[Middlewares/Third_Party/tinyusb/LICENSE](Middlewares/Third_Party/tinyusb/LICENSE) 参照）
- STM32 HAL / CMSIS: STMicroelectronics / ARM の各ライセンスに従います。
