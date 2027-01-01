# JAIME2

**Microsoft Flight Simulator（MSFS）の空間に生きるヒューマノイド・パイロット。**

- **🎥 YouTube Demo（自律ソロフライト全編）**: https://youtu.be/dORhf9L_keI

JAIME2 は、音声副操縦士（PM: Pilot Monitoring）である [`jaime`](../jaime) とは **完全に分離して設計された、操縦（PF: Pilot Flying）専用のプロジェクト** です。

金属のボディはありません。それでも、MSFS の空という空間の中で、自分の目で前を見て、計器の揺れを感じ、機体の癖を経験から覚え、機長のそばで少しずつ飛べるようになっていく **「Jaime という存在」** を作ります。

---

## プロジェクトの目的と成長の物語

JAIME2 は、最初から完璧なオートパイロットを目指すプロジェクトではありません。  
**人間のパイロットと同じように、失敗もしながら段階的に成長していくプロジェクト** です。

1. **スチューデントパイロット（現在〜初期バージョン）**
   - 機長が隣にいて、「ここならお願いできる」と判断した場面だけ操縦を任される。
   - まずは山の中のセスナ（Cessna 172 Skyhawk）で、**まっすぐ飛ぶ → 指示で旋回する → 山を避けて飛ぶ** ことを練習する。
   - 見落としや反応の遅れで **人間だったら衝突するときは、そのまま衝突する**。
2. **ソロフライト（中期バージョン）**
   - 経験から機体の反応を覚え、機長の見守りなしでも一貫した飛行（離着陸・航法・言葉によるミッション理解）ができるようになる。
3. **ベテランパイロット（最終目標）**
   - Skyhawk から P-51 Mustang（G3000 なし・強いトルク）、Cessna Citation（高速・高慣性・推力遅延）まで、状況と気象に合わせて人間らしく飛び分ける。

---

## 揺るがない基本原則

1. **操縦を任せるかどうかは、機長の専権事項**
   - 操縦権の委譲／返却は **MOZA MTQ Button 25/26 トグル**（`VID=0x346E`, `PID=0x1101`）で行う。
   - 言語での依頼ややり取りとの統合は後日行い、まずは「機長が任せる／取り返す」という主権をシステムの中核に置く。
2. **使える操作は 3 軸だけ**
   - スロットルレバー（Throttle）
   - ジョイスティック左右（Roll / Aileron）
   - ジョイスティック前後（Pitch / Elevator）
   - ※初期ルールではラダー・トリム・オートパイロット・G3000・フラップ・ギア等を使わない。
3. **G3000 / アビオニクス非依存**
   - G1000 / G3000 / AP / FMS 系のデータに依存しない。
   - G3000 がない P-51 Mustang でも成立する純粋な物理量と視覚だけで飛ぶ。
4. **固定定数 PID で飛ばさない**
   - 機体ごとの制御ゲインを人間が調整して持たせない。
   - それぞれの機体がどれくらい反応し、どれくらい遅れて効くのかを **経験から知っていく**。
5. **助け船を入れない（人間と同じ反応速度・同じ失敗）**
   - TAWS 的な自動引き起こしや、衝突を防ぐためのローカル強制補正は入れない。
   - G3000 なら避けて、人間だったらぶつかる場面では **ぶつかること自体を大切な観察対象** とする。
6. **負荷と周波数を落としきる実験**
   - 常に高頻度で API を叩くのではなく、緊急時は細かく・平穏時はゆっくりという **可変周波数（アダプティブ・ケイデンス）** を追求し、どこまで負荷を下げても飛べるかを探る。
7. **`jaime`（話す・監視する係）との完全分離**
   - 会話・Entertainer / PM 機能の上に操縦機能を載せない。将来の連携はミッションや状態メモを受け渡す疎結合にとどめる。

---

## 使い方（v0.1 スチューデントパイロット）

```powershell
# 1. セットアップ（Python 3.13）
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -U pip setuptools wheel
.\.venv\Scripts\python.exe -m pip install -e .\vendor\simconnect-py313 --no-build-isolation
.\.venv\Scripts\python.exe -m pip install -e ".[dev]" --no-build-isolation

# 2. オフライン動作確認（MSFS / API なし）
./start.ps1 --mock --no-hid --start-delegated --duration 15

# 3. 実機テスト（山中の Skyhawk / 空中スタート）
#    Stage 1: まっすぐ飛ぶ（計器のみ・省エネ可変周波数）
./start.ps1 --stage 1 --mission straight

#    Stage 2: 旋回を指示したら旋回する
./start.ps1 --stage 2 --mission straight

#    Stage 3: 山を避けて飛ぶ（前方画像・風防トリミング / 間引き）
./start.ps1 --stage 3 --image-mode adaptive --framing crop

# 4. 通しソロフライト（OMAK RWY 15 離陸 -> OMAL RWY 01 航法 -> 着陸・完全停止）
./start.ps1 --solo
```

実行中の操作（Enter 不要の即時キー操作）：**`←` 左旋回 / `→` 右旋回 / `↑` 上昇 / `↓` 降下 / `Space` 直進** / `1-6`: Stage（`4`=離陸 / `5`=航法ゲート / `6`=着陸） / `i`: 画像モード / `f`: `crop`↔`full` / `t`: 委譲 / `r`: 返却 / `s`: 状態 / `q`: 終了

> **合格基準は人間の試験官と同じです。** 自動テストは配線・安全・省エネ・記録の健全性だけを検証します。飛行の上手さは機長が実際に乗って判断します。

## 実機フライト検証結果（v0.1 スチューデントパイロット / KLXV 高地盆地）

Microsoft Flight Simulator 2024 の **KLXV（Leadville・標高約 10,000 ft 超の高地盆地）** で、`C172SP G1000 Passengers` を **固定 PID なし・G3000 非依存・3 軸のみ** で飛ばした実測結果です（**Gemini Decisions API `gemini-decision-2` を実機操縦ループへ統合した初期検証**）。

| ステージ | 条件 | 時間 / 判断回数 | 平均周波数（間隔） | RTT 中央値 | 入力トークン / 推定コスト | 結果 |
|---|---|---:|---:|---:|---:|---|
| **Stage 1** | 直進（計器のみ） | 144.6 s / 66 回 | **0.46 Hz** (`2.16 s`) | 302 ms | — ※1 | バンク 31.6°・降下 -1,081 fpm から水平復帰、約 2 分間 ALT `10,174〜10,320 ft`・エラー/衝突 0 |
| **Stage 2** | 矢印キー旋回・気流の悪い谷間 | 189.7 s / 113 回 | **0.60 Hz** (`1.75 s`) | 200 ms | 120,891 tok / **$0.01209** | `←/→/↑/↓/Space` に従い旋回・上昇、平穏 `1.9 s` ↔ 旋回 `1.4 s`、割り込み 2 回・エラー/衝突 0 |
| **Stage 3（初回）** | 山回避（`crop` × `low`・講評前） | 126.2 s / 88 回 | **0.70 Hz** (`1.37 s`) | 364 ms（画像） | 118,368 tok / **$0.01184** | `terrain_ahead` が AGL に連動（`1,036 ft → 0.09`、`6 ft → 0.95`）。`straight` を守り引き起こしのみで挑み、尾根直前でリスポーン |
| **Stage 3（再挑戦）** | 山回避（講評後：`climb_early` / 左右回避） | **284.2 s** / 153 回 | **0.54 Hz** (`1.82 s`) | 356 ms | 230,408 tok / **$0.02304** | **衝突 0・エラー 0 で完走**。`10,594 → 11,317 ft`（+723 ft）を獲得。経験メモリ **800 サンプル** 到達 |

※1 Stage 1 初回のみ `usageMetadata` キー差異の修正前だったためログ上 0 表示（Stage 2 以降で実測計測済み）。すべてのフライトで **出力トークンは 0**。

## 現在のステータス

**Stage E 自律ソロフライト達成！（OMAK RWY 15 → OMAL RWY 01・13 NM）**

| 指標 | 実測値（`jaime2_20270101_134728.jsonl`） |
|---|---|
| 離陸 → 航法 → 着陸 → 停止 | MOZA Button `25` を一度入れて **全区間ハンズフリー自動遷移** |
| 判断回数 / エラー・タイムアウト・衝突 | **585 回 / 0・0・0** |
| RTT 中央値 | **284 ms**（人間の反射速度レベル） |
| 接地位置（`along`） | **`+0.153 NM`**（目標エイミングマーカー `+0.150 NM`） |
| 中心線ズレ（`cross`） | **`-0.004 NM`（24 ft / 約 7.4 m）** |
| 接地バンク角 / 速度 / 降下率 | **`0.0°` / `57.6 kt` / `-325 fpm`** |
| 結果としての総 API コスト | **`$0.13135`**（約 13 セント・出力トークン 0） |

- ※初期ルール（3 軸のみ）から、機長許可のもと離着陸に必要な **ラダー（地上滑走・接地付近）・フラップ（`HANDLING_FLAPS`）・地上ホイールブレーキ** を段階的に解禁。引き続き **オートパイロット・G3000 誘導・固定 PID ループなし** で飛行しています。
- 事前録音した英語コパイロット音声（`tools/generate_solo_voices.py` / `voices/solo/` は Git 非公開）を非ブロッキングで再生可能。

次は別機体（P-51 Mustang / PC-12 / Cessna Citation）での検証・経験転移と、さらなる人間らしさの追求へ進みます。

## ドキュメント

- [docs/DESIGN.md](docs/DESIGN.md) — 全体アーキテクチャ、可変周波数、経験メモリ、操縦権限モデル、最小計器・視覚入力、Stage 1〜3 実験計画・実測記録、ロードマップ
- [docs/MISSION_OMAK_OMAL.md](docs/MISSION_OMAK_OMAL.md) — 決め打ちソロフライト計画 **OMAK RWY 15 → OMAL RWY 01（13 NM / 5 ステージ）** と Stage A（離陸）の起動手順
- [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) — 同梱する MIT ライセンス部品（`vendor/simconnect-py313`）の表記

---

## English Summary

- **🎥 Watch the full autonomous solo flight**: https://youtu.be/dORhf9L_keI

**JAIME2** is a standalone MIT-licensed humanoid pilot-flying (PF) experiment for **Microsoft Flight Simulator 2024**, powered by the **Gemini Decisions API (`gemini-decision-2`)** — flying the **joystick, throttle, and rudder like a human pilot** with **zero output tokens**, **no fixed-gain PID loops**, and **no G1000/G3000/AP/radar dependencies**.

- **Human-like flight controls**: Initially strictly 3 axes (Throttle, Roll, Pitch) for KLXV mountain stages; later unlocked Flaps (`HANDLING_FLAPS`), Rudder (ground roll & final touchdown <=80 ft), and ground-only wheel brakes under Captain approval for full solo takeoff & landing.
- **Captain's authority**: Delegated/returned instantaneously via a physical MOZA MTQ toggle (`Btn 25 = JAIME2`, `Btn 26 = Captain`), with zero terrain-rescue overrides.
- **Adaptive human-like cadence**: Decision 2 selects its own `next_check_in` (`0.3 s`–`4.0 s`), typically cruising calmly and speeding up to ~3 Hz in critical phases.
- **Stage E Autonomous Solo Flight (`OMAK RWY 15 → OMAL RWY 01`, ~13 NM)**:
  - Hands-off auto-transition from takeoff (`Stage A`) → telemetry nav (`Stage B`) → approach, touchdown & full stop (`Stage C/D`).
  - **585 decisions / 0 errors / 0 timeouts / 0 collisions / 284 ms median RTT**.
  - **Touchdown**: `+0.153 NM` (aim point `+0.150 NM`), **`24 ft` (`-0.004 NM`) from centerline**, **`0.0°` bank**, `57.6 kt`, `-325 fpm` → full stop.
  - **Cost (as a side effect of adaptive scanning)**: **`$0.13`** total for the entire solo flight.
- **KLXV high-altitude basin results (C172SP, 10,000–11,317 ft)**: Completed Stage 1 (level flight recovery), Stage 2 (turbulent valley arrow-key turns), and Stage 3 (multimodal windshield-crop terrain avoidance, **284 s / 0 collisions**).
- **Pre-recorded English co-pilot commentary**: Optional non-blocking `winsound` playback (`tools/generate_solo_voices.py`, Gemini TTS `Despina`, local Git-ignored `voices/solo/`).

## ライセンス

[MIT License](LICENSE) — Copyright (c) 2027 ysk424
