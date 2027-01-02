---
layout: page
title: 反復学習制御（ILC）実践入門
permalink: /ilc/
---

<div class="ilc" markdown="1">

<details class="ilc-nav">
<summary aria-label="目次を開く">章目次</summary>
<nav>
<strong>目次</strong>
<a href="#ch00">第0章　なぜフィードバックだけでは誤差が消えないのか</a>
<a href="#ch01">第1章　フィードバック制御の要点</a>
<a href="#ch02">第2章　繰返し制御との違い</a>
<a href="#ch03">第3章　離散化とリフティング</a>
<a href="#ch04">第4章　収束条件と学習ゲインの決め方</a>
<a href="#ch05">第5章　ロバスト化とQフィルタ</a>
<a href="#ch06">第6章　モデルベース設計とノルム最適ILC</a>
<a href="#ch07">第7章　精密位置決めへの応用</a>
<a href="#ch08">第8章　多変数系への拡張</a>
<a href="#ch09">第9章　実機で失敗しないために</a>
</nav>
</details>


**このページでわかること**

- 繰返し動作で生じる追従誤差と，フィードバック制御の限界
- ILCの学習の仕組みと収束条件
- Qフィルタの役割
- PythonによるILCの実装

前提知識は線型代数と，伝達関数の初歩とする．必要な事項はその都度説明する．

## 1. 繰返し動作と追従誤差

精密位置決めの現場では，同じ動作を繰り返す場面が多い．半導体製造装置のステージ，実装機のヘッド，ロボットアーム．いずれも，決められた軌道を，決められた手順で，何度も動く．

### FBの限界

このとき問題になるのが，フィードバック（FB）制御だけでは消えない追従誤差である．完全な追従をFBだけで達成するには無限大のゲインが必要であり，現実には安定性とノイズの制約から不可能である．周波数領域で見れば，ある帯域で誤差を抑えると別の帯域で誤差が増える．これはBodeの積分定理による制約であり，ウォーターベッド効果と呼ばれる[4]．

### フィードフォワードによる改善と，その限界

そこで，目標軌道から必要な入力をあらかじめ計算して加える，フィードフォワード（FF）が使われる．モデルの逆特性を用いれば，FBが反応する前に必要な力を出せるため，追従誤差は大きく減る．ただし，モデルが実機と一致する範囲でしか効かない．質量や粘性のずれ，モデル化されていない共振やむだ時間が残れば，その分の誤差は残る．

### ILCという考え方

しかし，タスクが毎回同じであれば，話は変わる．誤差が毎回ほぼ同じ形で現れるなら，その誤差を記録しておき，次回のFFを修正すればよい．試行を繰り返しながらFFを学習していくこの方法が，反復学習制御，iterative learning control，ILCである[1]．モデルに頼るFFと違い，ILCは実測の誤差そのものを使って修正するため，モデルのずれの分まで減らすことができる．

例えば，次のようなスキャン軌道を考える．ウェハ検査装置のステージは，X方向にスキャンし，Y方向に1ステップ進み，再びX方向にスキャンする．この繰返しによるジグザグの軌道をラスタスキャンと呼ぶ．各軸は質量12 kg，粘性180 N·s/mのステージとし，制御周期は1 msとした．スキャンは速く，Y方向のステップはX方向が整定する前に始まる．

![ラスタスキャンの目標軌道と実軌道](scan_xy.svg)

<p class="figcap">図1　ラスタスキャンの目標軌道と実軌道（FBのみ）</p>

![コーナ部の拡大：FB，FF，ILCの比較](compare_corner.svg)

<p class="figcap">図2　コーナ部の拡大．FB，FF，ILCの比較</p>

コーナ部では，X方向の整定前にY方向が動き出すため，実軌道が外側へ膨らむ．軌道全体の誤差のRMSは，FBのみで約322 μm，モデルに基づくFFで約158 μm，ILCを8試行した後で約12 μmとなった．重要なのは，この誤差がランダムではないことである．軌道が同じであれば誤差もほぼ同じ形で再現され，この再現性こそがILCの出発点である．

## 2. 学習の仕組み

制御対象を $G$，FB制御器を $K$ とし，感度関数を $S=1/(1+GK)$ とする．試行 $j$ においてFF入力 $f_j$ をFBループに加えると，追従誤差は次式で表される．

<a id="eq-error"></a>

$$e_j=S\left(r-Gf_j\right)$$

$r$ は目標軌道であり，全試行で共通とする．ILCでは，試行が終わった後に，次回のFF入力を[更新則](#eq-update)で更新する．

<a id="eq-update"></a>

$$f_{j+1}=Q\left(f_j+Le_j\right)$$

$L$ は学習フィルタであり，前回の誤差をどれだけ入力の修正に使うかを決める．$Q$ はロバストネスフィルタであり，設計対象として最初から含める（第4節）．

![ILCのブロック線図](ilc_block.svg)

<p class="figcap">図3　ILCの基本構造．実線は実時間信号，破線は記録された信号</p>

[更新則](#eq-update)を[誤差の式](#eq-error)に代入すると，誤差の伝搬は次式で表される．

<a id="eq-propagation"></a>

$$e_{j+1}=Q\left(1-GSL\right)e_j+\left(1-Q\right)Sr$$

第1項は，前回の誤差が学習によって何倍になるかを示す．第2項は，Qフィルタによって学習されなかった成分が誤差として残ることを示す．

## 3. 収束条件と学習フィルタの設計

誤差が単調に減少する条件は，[伝搬式](#eq-propagation)の第1項から，次式で与えられる[2]．

<a id="eq-convergence"></a>

$$\left\lvert Q\left(e^{j\Omega}\right)\left(1-G\left(e^{j\Omega}\right)S\left(e^{j\Omega}\right)L\left(e^{j\Omega}\right)\right)\right\rvert<1\quad \text{for all }\Omega$$

ここで $\Omega$ は正規化角周波数である．各周波数成分について，学習1回で誤差が何倍になるかを表す式であり，すべての周波数で1未満であれば，誤差は試行ごとに縮む．逆に，ある周波数で1を超えれば，その成分は試行ごとに増幅される．

条件を満たすための基本方針は，$GSL$ を1に近づけることであり，学習フィルタは閉ループ系の逆特性として次式で設計される．

<a id="eq-learning"></a>

$$L=\alpha\left(GS\right)^{-1}$$

$\alpha$ は学習率であり，$0<\alpha\le 1$ の範囲で選ぶ．大きくすると収束は速くなるが，モデルの誤差に対して敏感になる．なお，$G$ に不安定零点がある場合，そのまま逆を取ると $L$ が不安定になるため，ZPETCなどの近似逆を用いる[2]．

## 4. Qフィルタの役割

モデルの誤差は，一般に高周波ほど大きい．共振やむだ時間など，高周波の特性は同定が難しく，位相のずれも大きいため，[収束条件](#eq-convergence)は高周波で破れやすい．高周波の誤差成分をそのまま学習に使うと，試行を重ねるうちにその成分が増幅され，学習が失敗する．

Qフィルタは，これを防ぐためのローパスフィルタである[2]．高周波では学習を行わないことでロバストな収束が得られる．代償として，[伝搬式](#eq-propagation)の第2項により，最終誤差はゼロにはならず，高周波の追従誤差は残留する．つまりQフィルタは，追従精度を犠牲にして，ロバストな収束を得るための道具である．

なお，学習はオフライン計算であるため，Qフィルタには零位相フィルタが使える．順方向と逆方向に同じフィルタ $Q_0$ を適用して位相遅れを相殺する実装であり，実効的なQフィルタは $Q(z)=Q_0(z)Q_0(z^{-1})$，その周波数応答は $\lvert Q_0(e^{j\Omega})\rvert^2$ となる．

![Qフィルタの効果](qfilter.svg)

<p class="figcap">図4　Qフィルタの有無による学習の違い</p>

## 5. シミュレーションと実装

第1節のステージを，X方向の往復スキャンに簡単化して学習の様子を示す．軌道は100 mmの移動を0.5 sで行う，ジャークが三角波状になる加減速プロファイルである．制御はPDによるFBにFFを加えた2自由度構成とし，試行1回目はFFなしで実行する．学習フィルタは閉ループ系の近似逆に学習率 $\alpha=0.7$ を掛けたものを用い，Qフィルタとして移動平均を適用した．

![試行ごとのRMS誤差](ilc_rms.svg)

<p class="figcap">図5　試行ごとのRMS誤差</p>

RMS誤差は，試行1回目の約217 μmから，試行3回目で約20 μm，試行8回目で約0.1 μmまで減少した．実装は次の通りである．

```python
import numpy as np

Ts = 0.001                                # 制御周期 1 ms
M, c = 12.0, 180.0                        # ステージ質量 [kg]，粘性 [N s/m]
Kp, Kd = 120000.0, 900.0                  # PDゲイン
alpha = 0.7                               # 学習率

def jerk_move(D, T):
    """ジャークが三角波状になる移動プロファイル（距離 D [mm]，時間 T [s]）"""
    n = int(round(T / Ts)); j = np.zeros(n); q = n // 4
    tri = np.concatenate([np.linspace(0, 1, q // 2),
                          np.linspace(1, 0, q - q // 2)])
    for k, sgn in enumerate([1, -1, -1, 1]):
        j[k * q:k * q + len(tri)] = sgn * tri
    a = np.cumsum(j) * Ts; v = np.cumsum(a) * Ts; x = np.cumsum(v) * Ts
    return x * (D / x[-1])

# 目標軌道：100 mmの往復スキャン10回
segs, x0 = [], -50.0
for m in range(10):
    D = 100.0 if m % 2 == 0 else -100.0
    segs.append(x0 + jerk_move(D, 0.5)); x0 += D
r = np.concatenate(segs) / 1000.0         # [m]
vr = np.gradient(r, Ts)
N = len(r)

def run_trial(f):
    x, v = r[0], 0.0; y = np.zeros(N)
    for i in range(N):
        u = Kp * (r[i] - x) + Kd * (vr[i] - v)   # FB
        acc = (u + f[i] - c * v) / M             # FFを加算
        v += acc * Ts; x += v * Ts; y[i] = x
    return y

f = np.zeros(N)                           # FF（初回はゼロ）
q = np.array([0.25, 0.5, 0.25])           # Qフィルタ（移動平均）
for trial in range(8):
    y = run_trial(f)
    e = r - y
    print(f"trial {trial+1:2d}: RMS error = {np.sqrt(np.mean(e**2))*1e6:.1f} um")
    ev = np.gradient(e, Ts); ea = np.gradient(ev, Ts)
    # 学習更新：閉ループ系の近似逆による修正を加え，Qフィルタを通す
    fn = f + alpha * (M * ea + c * ev + Kp * e + Kd * ev)
    f = np.convolve(np.concatenate([fn[-1:], fn, fn[:1]]), q, mode="same")[1:-1]
```

ポイントは2つある．1つ目は，試行1回目からFBが働いており，ステージは目標を追って動くこと．学習は，その上で残った誤差を試行ごとにFFへ移していく過程である．2つ目は，学習更新が試行と試行の間で行われること．誤差の微分を含む計算やQフィルタの平滑化は，誤差の全体が記録された後にまとめて行える．

## 6. 目次

<a id="ch00"></a>

**第0章　なぜフィードバックだけでは誤差が消えないのか**

繰返し動作と追従誤差，内部モデル原理から見た限界[3]，ILCの基本概念．

<a id="ch01"></a>

**第1章　フィードバック制御の要点**

感度関数と相補感度関数，外乱抑圧と目標値追従のトレードオフ[4]．

<a id="ch02"></a>

**第2章　繰返し制御との違い**

繰返し制御の構造と内部モデル，ILCとの使い分け．

<a id="ch03"></a>

**第3章　離散化とリフティング**

サンプル値系の表現，試行軸と時間軸，リフティングによる行列表現．

<a id="ch04"></a>

**第4章　収束条件と学習ゲインの決め方**

周波数領域での収束解析，学習過渡応答と単調収束性[2][5]．

<a id="ch05"></a>

**第5章　ロバスト化とQフィルタ**

モデル化誤差で学習が発散する仕組み，Qフィルタの設計とトレードオフ[2]．

<a id="ch06"></a>

**第6章　モデルベース設計とノルム最適ILC**

逆モデルを用いる学習則，最適化による定式化と制約の取扱い．

<a id="ch07"></a>

**第7章　精密位置決めへの応用**

リニアモータ駆動ステージのモデル化，FF入力の学習，実機実装の手順．

<a id="ch08"></a>

**第8章　多変数系への拡張**

多入出力系の学習更新則，軸間干渉の補償[6]．

<a id="ch09"></a>

**第9章　実機で失敗しないために**

初期状態のばらつき，入力飽和と安全制約，学習の停止条件と異常検知．

## 7. 参考文献

[1] S. Arimoto, S. Kawamura, and F. Miyazaki, "Bettering operation of robots by learning," *Journal of Robotic Systems*, vol. 1, no. 2, pp. 123–140, 1984. doi: [10.1002/rob.4620010203](https://doi.org/10.1002/rob.4620010203).

[2] D. A. Bristow, M. Tharayil, and A. G. Alleyne, "A survey of iterative learning control: A learning-based method for high-performance tracking control," *IEEE Control Systems Magazine*, vol. 26, no. 3, pp. 96–114, Jun. 2006. doi: [10.1109/MCS.2006.1636313](https://doi.org/10.1109/MCS.2006.1636313).

[3] B. A. Francis and W. M. Wonham, "The internal model principle for linear multivariable regulators," *Applied Mathematics and Optimization*, vol. 2, no. 2, pp. 170–194, 1975. doi: [10.1007/BF01447855](https://doi.org/10.1007/BF01447855).

[4] G. C. Goodwin, S. F. Graebe, and M. E. Salgado, *Control System Design*. Upper Saddle River, NJ: Prentice Hall, 2001.

[5] H.-S. Ahn, Y. Chen, and K. L. Moore, "Iterative learning control: Brief survey and categorization," *IEEE Transactions on Systems, Man, and Cybernetics, Part C: Applications and Reviews*, vol. 37, no. 6, pp. 1099–1121, Nov. 2007. doi: [10.1109/TSMCC.2007.905759](https://doi.org/10.1109/TSMCC.2007.905759).

[6] S. Skogestad and I. Postlethwaite, *Multivariable Feedback Control: Analysis and Design*, 2nd ed. Chichester: Wiley, 2005.

## 8. 関連リンク

- [制御工学ブログ（岡島寛，熊本大学）](https://blog.control-theory.com/)：伝達関数と状態方程式に基づく制御の解説
- [コントロラボ](https://controlabo.com/introduction/)：制御工学の入門解説
- [Iterative learning control（Algorithm）](https://algorithm.tamnd.com/iterative-learning-control/)：ILCの英語による個人解説

---

更新履歴：2027-01-01 初版公開，同日改訂

</div>
