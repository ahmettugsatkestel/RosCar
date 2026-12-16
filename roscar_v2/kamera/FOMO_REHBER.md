# FOMO ile hedef şekil tanıma — adım adım

Amaç: robot labirentte gezerken duvardaki **daire, üçgen, kare, artı** kartlarını kameradan görsün,
hangisi olduğunu ve görüntüdeki yerini söylesin; ROS2 haritaya işlesin.
Başarı ölçütü: eğitimde **hiç kullanılmamış** bir oturumda F1 ≥ 0,95.

Her adımda önce **ne yapacağın**, sonra **neden** yazıyor. "Neden"leri atlama: modeli %95'e çıkaran şey
düğmeler değil, bu nedenlere göre topladığın veri.

---

## Adım 1 — Kartları bas ve hazırla

1. `sekiller/fomo_hedef_kartlari_A4.pdf` dosyasını bas: ölçek **%100 / Gerçek boyut**, "sayfaya sığdır" kapalı.
   Cetvelle kontrol et: büyük kartın kenarı 6,5 cm, küçüğünkü 4,8 cm.
2. **Mat** kâğıt kullan. Kartları kesik çizgilerden kes. Mümkünse kartona yapıştır (kâğıt kıvrılmasın).
3. Kartları labirent duvarlarına, kartın ortası yerden **~6–7 cm** yükseklikte olacak şekilde yapıştır.

**Neden:** Kamera yerden 6,5 cm yüksekte ve düz ileri bakıyor. Kart o yükseklikte olursa robot onu tam karşıdan
görür. Parlak kâğıt lamba ışığını yansıtır, şeklin bir kısmı beyaz görünür ve model şaşırır. İki farklı boy,
modelin "yakındaki küçük kart" ile "uzaktaki büyük kartı" aynı şekil olarak öğrenmesini sağlar.

---

## Adım 2 — Veri topla (`goruntule.py`)

Kamera kartı USB'de, Arduino seri monitörü kapalı:

```
cd roscar_v2/kamera
python -X utf8 goruntule.py COM9 2000000
```

Pencerede: **a** = her 0,5 s bir kare otomatik kaydet (aç/kapa) · **s** = tek kare · **r** = 180° çevir · **q** = çık.
Programı her açışın bir **oturumdur**; kareler `veri/ham/<tarih_saat>/` klasörüne gider.

Kamerayı robotun gerçek yüksekliğinde tut: robot hazır değilse kartı 6,5 cm yüksekliğinde bir kutunun üstüne
koy, ileri baksın. **a** ile kaydı aç ve kutuyu yavaşça gezdir.

| Oturum | Ne çekeceksin | Hedef sayı |
|---|---|---|
| A, B, C (eğitim) | Kartlara 10 cm'den 45 cm'ye kadar yaklaş-uzaklaş (mercek ~15 cm'ye odaklı ve dönmüyor: 2026-12-05 ölçümü; 45 cm'den uzakta kart yumuşak görünür); sağdan, soldan, çapraz bak; bazen 2–3 kart aynı karede; bazen kartın yarısı kenarda | toplam ≥ 400 kare, her şekil ≥ 100 kez görünsün |
| A, B, C içinde | **Boş kareler:** hiç kart yok — çıplak duvar, köşe, kablo, ayak, beyaz kâğıt | karelerin ~%15–20'si |
| Işık | Bir oturum gündüz, bir oturum akşam lambayla, bir oturum loş | — |
| D (**test**) | Aynı şeyler, ama başka gün ya da başka ışıkta, kartların yerini değiştirerek | ≥ 100 kare |

**Neden:**
- Model yalnız gördüğüne benzeyeni tanır. Hep 20 cm'den, hep gündüz çekersen 50 cm'de ya da akşam şaşırır.
- Boş kareler modele "bu şekil **değil**" demeyi öğretir. Yoksa her siyah lekeye "kare" der (yanlış alarm).
- **Test oturumu ayrı olmak zorunda.** 0,5 s arayla çekilen ardışık kareler neredeyse aynıdır. Bir kare eğitime,
  bir sonraki teste düşerse model ezber yapsa bile %99 görürsün; robotta ise tutmaz. %95'in gerçek olması için
  test verisi modelin hiç görmediği bir oturumdan gelmeli.

---

## Adım 3 — Edge Impulse projesi

1. edgeimpulse.com'da hesap aç (ücretsiz geliştirici planı). Hesabı ve şifreyi sen oluşturursun.
2. **Create new project** → ad: `roscar-sekil`.
3. Proje ayarlarında **Labeling method: "Bounding boxes (object detection)"** seç.

**Neden:** FOMO bir nesne bulma modelidir; "bu karede ne var" değil "nerede ne var" der. Bunun için her
karede şekillerin etrafına kutu çizilmesi gerekir.

---

## Adım 4 — Yükle

**Data acquisition** → yükleme simgesi:
- **Upload mode: "Select a folder"** → A, B, C oturum klasörlerini tek tek seç → **Upload into category: Training**.
- D oturum klasörünü seç → **Upload into category: Testing**.

**Otomatik bölmeyi (automatic split) kullanma** — sebebi Adım 2'deki "test oturumu ayrı" maddesi.

---

## Adım 5 — Etiketle (en uzun ve en önemli adım)

**Data acquisition → Labeling queue** sekmesi. Kutusu olmayan her kare sırayla gelir.

1. Fareyle şeklin etrafına **sıkı** bir kutu çiz (kartın kenarına değil, siyah şeklin kenarına).
2. Etiket adı tam olarak: `daire`, `ucgen`, `kare`, `arti` (küçük harf, Türkçe karakter yok). Bir kez yazdıktan
   sonra listeden seçersin.
3. **Save labels** → sonraki kare.
4. Sağ üstteki **Label suggestions** menüsünden **"Track objects between frames"** seç: ardışık karelerde
   kutular bir sonrakine kendiliğinden taşınır, sen yalnız kayanı düzeltirsin. İşi 5–10 kat hızlandırır.
5. Boş karede kutu çizmeden **Save labels**.
6. Kartın yarısından azı görünüyorsa etiketleme (kutu çizme); yarısından çoğu görünüyorsa etiketle.

**Neden:** Model yalnız senin çizdiğin kadar iyidir. Bir dairenin yanlışlıkla "kare" diye etiketlenmesi, modelin
o kareden yanlış ders çıkarması demektir. Bitince Data acquisition listesinde birkaç kareyi rastgele açıp kontrol et.

---

## Adım 6 — Impulse kur ve eğit

**Impulse design → Create impulse:**

| Blok | Ayar | Neden |
|---|---|---|
| Image data | 96 × 96, Resize mode: **Squash** | FOMO için önerilen en küçük boy 96×96. Squash görüntünün tamamını alır, kenardaki kartı kesmez. |
| Processing block | **Image**, Color depth: **Grayscale** | Kartlar siyah-beyaz; renk bilgi katmaz, model 3 kat küçülür ve hızlanır. |
| Learning block | **Object Detection (Images)** | — |

Sonra:
1. **Image** sekmesi → **Save parameters** → **Generate features**. Feature explorer'da her şekil ayrı bir küme
   olarak görünüyorsa veri iyidir.
2. **Object detection** sekmesi → **Choose a different model** → **FOMO MobileNetV2 0.35**.
   Training cycles: **60**, Learning rate: **0.001**, Data augmentation: **açık** → **Start training**.
3. Sonuçta **F1 skoru** ve **karışıklık tablosu** (confusion matrix) çıkar. Tablo hangi şeklin hangisiyle
   karıştığını gösterir.

**Neden:** Augmentation her kareyi biraz döndürüp, kaydırıp, parlaklığını değiştirip modele yeniymiş gibi
gösterir; az veriyle daha genel öğrenir. FOMO görüntüyü 8'e böler: 96×96 girişte 12×12'lik bir ızgarada
"bu hücrede şeklin merkezi var mı" sorusunu yanıtlar. Bu yüzden çok hızlıdır, ama iki şeklin merkezi aynı
hücreye düşerse onları ayıramaz.

---

## Adım 7 — Gerçek sınav

**Model testing → Classify all.** Bu, D oturumu (test) üzerindeki sonuçtur. Hedef: **≥ %95**.

Altındaysa sırayla:
1. Yanlış bilinen karelere tıkla, ortak noktayı bul: uzak mı, karanlık mı, açılı mı, hep aynı şekil mi?
2. **Tam o durumdan** yeni bir eğitim oturumu çek, etiketle, yeniden eğit. (Test oturumuna **dokunma**.)
3. Uzaktaki küçük kartlar kaçıyorsa giriş boyunu **160 × 160** yap.
4. Daire ile kare karışıyorsa kartı büyüt ya da robotun karar mesafesini kısalt.

**Neden:** Test skoruna bakıp test verisini eğitime eklersen test artık "görülmemiş" olmaz ve skor yalan söyler.

---

## Adım 8 — Kameraya yükle

**Deployment → Arduino library** → Quantized (int8), EON Compiler açık → **Build** → zip iner.
Bundan sonrasını birlikte yapacağız:
- kamera yazılımına modeli eklemek (⚠ Edge Impulse kütüphanesinin bizim ESP32 Arduino çekirdeği 3.3.3 ile
  derlendiği o adımda denenecek),
- sonucu UART'tan ana karta göndermek (`SEKIL kare x=0.42 y=0.55 guven=0.97` gibi),
- ana karttan micro-ROS ile ROS2'ye, oradan RViz haritasına.
