# 6-DOF Uçuş Dinamiği ve Kontrol (FR6)

Kod: `src/RelaySim.Core/Physics`, `src/RelaySim.Core/Control`.

## Koordinatlar
- **Dünya çerçevesi:** ENU (x = doğu, y = kuzey, z = yukarı), sahne orijinine göre metre.
- **Gövde çerçevesi:** FLU (x = ileri, y = sol, z = yukarı). Tutum, gövdeden dünyaya dönüşümü veren birim kuaterniyon `q` ile tutulur.
- Euler açıları ZYX (yaw-pitch-roll) sırasıyla hesaplanır.

## Durum vektörü
`p` (dünya), `v` (dünya), `q`, `ω` (gövde) ve dört motor hızı `Ω_i` (rad/s).

## Hareket denklemleri (standart multirotor modeli [20])

```
m·v̇ = R(q)·[0, 0, T] − m·g·ẑ − ½·ρ·CdA·|v − v_w|·(v − v_w)
I·ω̇ = τ − ω × (I·ω) − c_ω·ω
q̇   = ½ · q ⊗ (0, ω)
Ω̇_i = (Ω_cmd,i − Ω_i) / τ_m
```

- İtki `T = Σ kF·Ω_i²`.
- Momentler: `τx = Σ y_i·f_i`, `τy = −Σ x_i·f_i`, `τz = Σ s_i·kM·Ω_i²`. Burada `s_i` = ±1 rotorun dönüş yönüdür.
- X konfigürasyonunda rotorlar (gövde çerçevesinde) 0: ön-sol, 1: arka-sol, 2: arka-sağ, 3: ön-sağ.
- Sürüklenme kuvveti, rüzgâra göre bağıl hız üzerinden hesaplanır.

Varsayılan parametreler (`config/sim-params.json → quadrotor`):

| Parametre | Değer |
|---|---|
| Kütle | 1.40 kg gövde + 0.20 kg röle payload'ı |
| Kol uzunluğu | 0.25 m |
| kF / kM | 1.2e-5 / 1.9e-7 |
| Motor zaman sabiti | 30 ms |
| Ω_max | 1100 rad/s (itki/ağırlık ≈ 3.7) |
| I (köşegen) | (0.021, 0.021, 0.037) kg·m² |
| CdA | 0.06 m² |
| ρ | 1.10 kg/m³ (Ankara, ~900 m) |

Batarya deşarj modeli kapsam gereği **yoktur**.

## Sayısal entegrasyon
- Klasik RK4, sabit adım dt = 2 ms (500 Hz). Bir adım boyunca motor komutu ve rüzgâr sabit tutulur (zero-order hold).
- Her adımdan sonra kuaterniyon yeniden normalize edilir.
- Zemin teması basit tutulur: aşağı yönlü hız sıfırlanır, yatay hız ve açısal hız sönümlenir.
- Testler: serbest düşüşte analitik çözümle 1e-6 m içinde örtüşme; momentsiz dönüşte kuaterniyon normu ve dönme enerjisi korunur; hover itkisinde drone sabit kalır.

## Rüzgâr
Rüzgâr, ortalama vektör ile eksen başına birinci dereceden Gauss-Markov esintisinin toplamıdır: `g_{k+1} = g_k·e^{−dt/τ} + σ·√(1−e^{−2dt/τ})·N(0,1)`. Dikey bileşende σ/2 kullanılır. Yön meteorolojik kabule göre verilir (rüzgârın **estiği** yön, kuzeyden saat yönünde derece). Model tohumludur (seed), yani aynı tohumla aynı rüzgâr tekrar üretilir.

## Kontrol (çift PID)
1. **Konum → hız:** P kontrolü. Yatay hız ≤ 10 m/s, tırmanma ≤ 3 m/s, iniş ≤ 2 m/s ile sınırlanır.
2. **Hız → ivme:** PID. Anti-windup ve türev filtresi vardır.
3. **İvme → itki vektörü:** `f = m·(a + g·ẑ)`. Eğim en fazla 30° olacak şekilde sınırlanır. İstenen tutum, `f` yönü ile istenen yaw'dan kurulur. Toplam itki, `f`'nin mevcut gövde z eksenine izdüşümüdür.
4. **Tutum → moment:** Hata kuaterniyonundan küçük açı hatası çıkarılır ve PID uygulanır. D terimi ölçülen açısal hızdan alınır. Momente `ω × Iω` ileri beslemesi eklenir.
5. **Mixer:** İstenen itki ve momentler motor hızlarına çevrilir; motor sınırlarında doygunluk uygulanır.

## Rota
Fizikte çarpışma modeli yoktur. Bu yüzden hedefe giden düz yol bir binayı kesiyorsa motor şu rotayı izler: tırmanış → transit irtifası → hedefin üstü → iniş. Transit irtifası, yola yakın binaların en yüksek çatısı ile yol boyunca (≤ 5 m aralıkla örneklenen) en yüksek zeminden büyük olanın 12 m üstüdür. Düz yol bir binayı kesmese bile zemine 4 m'den fazla yaklaşacaksa aynı rota kullanılır. Testlerde drone'un hiçbir anda bina kutusuna girmediği ve tepeli kampüs sahnesinde uçuşta zeminden 4 m'den fazla yüksekte kaldığı kontrol edilir (`TerrainTests`).

## Varış ve hover
- **Varış:** Hedefe uzaklık < 1 m.
- **Hover kararlı:** Varıştan sonraki 5 s'lik pencerede konum hatası RMS < 1 m ve eğim RMS < 5°.
- Hedefe varış süresi, hedefin verildiği andan varışa kadar geçen süredir.
- Testlerde 5 m/s ve 8 m/s rüzgârda hover RMS'inin < 1 m kaldığı doğrulanır.
