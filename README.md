# JAIME2

**Microsoft Flight Simulator（MSFS）の空間に生きるヒューマノイド・パイロット。**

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
```

実行中のコンソール操作：`straight` / `left` / `right` / `climb` / `descend` / `stage <1|2|3>` / `img <off|adaptive|always|crop|full>` / `take` / `release` / `status` / `quit`

> **合格基準は人間の試験官と同じです。** 自動テストは配線・安全・省エネ・記録の健全性だけを検証します。飛行の上手さは機長が実際に乗って判断します。

## ドキュメント

- [docs/DESIGN.md](docs/DESIGN.md) — 全体アーキテクチャ、可変周波数、経験メモリ、操縦権限モデル、最小計器・視覚入力、Stage 1〜3 実験計画、ログ仕様、ロードマップ
- [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) — 同梱する MIT ライセンス部品（`vendor/simconnect-py313`）の表記

## 現在のステータス

**v0.1 スチューデントパイロット 初期実装完了（Stage 1〜3 検証・実機チューニング待ち）**

## ライセンス

[MIT License](LICENSE) — Copyright (c) 2027 ysk424
