"""Operatör ekranının ÇİZİMİ — PROJE.md §2 madde 7.

    "Ekranda gösterir: bulunan delik sayısı, işlenen, atlanan ve sebebi,
     ortalama sapma, çevrim süresi."

Solda kameranın gördüğü kare ve üstüne çizilmiş tespitler, sağda sayılar.

**BU DOSYA BİR BETİK DEĞİL, BİR MODÜLDÜR** (Faz 11). Eskiden kendi `main()`'i
vardı ve çevrimi kendisi koşuyordu; operatörün tek kapısı `app/panel.py`
olunca çizim ile akış ayrıldı. Ayrımın kazancı panel değil TEST edilebilirlik:
buradaki her fonksiyon saf — sonuç nesnesi alır, dizi döndürür; pencere
açmaz, kola komut vermez.

Ekrandaki sapma komutlanan hedef ile ucun fiilen vardığı yer arasındaki
farktır (kol bileşeni) ve gerçek kolda da eklem geri beslemesiyle elde edilir.
GERÇEK delik konumlarından hesaplanan toplam sapma burada YOKTUR ve olamaz:
o sayı sim/sahne.py'den gelir, gerçek hücrede karşılığı yoktur
(app/senaryo.py onu ölçer, ekran değil).

DOSYA ADI NEDEN `operator.py` DEĞİL: bir betik doğrudan çalıştırıldığında
kendi klasörü `sys.path`'in BAŞINA geçer; `app/operator.py` o an standart
kütüphanenin `operator` modülünü gölgeler ve yorumlayıcı daha `argparse`
yüklenirken çöker (`re` → `enum` → `operator` zinciri). Bu dosya artık betik
olmasa da adı korundu: `app/panel.py` onu içe aktarıyor ve panel bir betik.
Ayar dosyasındaki bölüm adı `operator` olarak kaldı, çünkü orada böyle bir
çakışma yok ve PROJE.md §2'nin dili odur.
"""


from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision import cizim  # noqa: E402
from vision.detector import DURUM_BOS  # noqa: E402
from yetenek import cevrim  # noqa: E402
from yetenek import ozet as ozet_modulu  # noqa: E402
from yetenek.hedefler import SEBEP_BULUNAMADI, delik_pozu  # noqa: E402

# --- ekran ---------------------------------------------------------------


def ekrani_ciz(
    tur: cevrim.TurSonucu,
    ozet: ozet_modulu.OperatorOzeti,
    model: Any,
    ic_parametreler: Any,
    operator_cfg: dict,
    tur_sirasi: int,
    tur_sayisi: int,
    ek_satirlar: Optional[list[tuple[str, str]]] = None,
):
    """Görüntü + panel. Kare yoksa None döner (tarama poza hiç gidemedi).

    `ek_satirlar` panelin BAŞINA konur ve pratikte durum makinesini taşır
    (app/panel.py). En üstte durması bilinçli: §4'ün istediği "durum
    makinesini göster" maddesi, operatörün gözünün ilk gittiği yerde
    olmadıkça karşılanmış sayılmaz.
    """
    tarama = gosterilecek_tarama(tur)
    gorunum = kareyi_ciz(tarama, model, ic_parametreler, operator_cfg)
    if gorunum is None:
        return None

    satirlar = list(ek_satirlar or [])
    if satirlar:
        satirlar.append(("", ""))
    satirlar += panel_satirlari(ozet, tarama, tur_sirasi, tur_sayisi)
    # Panel satır sayısına göre BÜYÜR, satır gizlemez. Görüntü yüksekliğine
    # sabitlenseydi taşan satırlar düşerdi ve düşen ilk şey uyarılar olurdu
    # (listenin sonundalar). yan_yana kısa olan tuvali altta doldurur.
    panel = cizim.panel_ciz(
        max(gorunum.shape[0], cizim.gereken_yukseklik(satirlar, operator_cfg, model.ad)),
        satirlar, operator_cfg, baslik=model.ad,
    )
    return cizim.yan_yana(gorunum, panel)


def gosterilecek_tarama(tur: cevrim.TurSonucu) -> Any:
    """Operatöre gösterilecek tarama: turu bozan, o yoksa en son başarılı olan.

    Bir SATIR ama bir KARAR, ve ayrı durmasının sebebi ikinci bir tüketicisi
    olması (`arayuz/hucre_sureci.py`): çevrim ayrı süreçte koşarken kare orada
    çizilir, çünkü pencere o süreçte yoktur. İki yerde ayrı yazılsaydı
    pencerenin gösterdiği kare ile çocuğun çizdiği kare sessizce ayrışabilirdi.
    """
    son = tur.son_kayit()
    return tur.basarisiz_tarama or (son.tarama if son is not None else None)


def kareyi_ciz(
    tarama: Any, model: Any, ic_parametreler: Any, operator_cfg: dict
):
    """Tarama karesine tespitleri çizer. Kare yoksa None döner.

    Kare yokluğu OLAĞAN bir durumdur: kol tarama pozuna hiç gidemediğinde
    (sürücü hatası ya da operatörün o anda durdurması) tarama kare almadan
    biter. Çağıran o zaman yalnız panel çizer.
    """
    if tarama is None or tarama.kare is None or tarama.kamera_pozu_dunyada is None:
        return None
    return cizim.isaretleri_ciz(
        tarama.kare.renk,
        ic_parametreler,
        # Poz, kareyle AYNI ANDA alınmış olandır (yetenek/tarama.py'deki
        # kural). Kameraya şimdi sorulsaydı kol çoktan başka yerde olurdu ve
        # bütün işaretler kayardı.
        tarama.kamera_pozu_dunyada,
        isaretler(tarama, model),
        operator_cfg,
    )


def isaretler(tarama: Any, model: Any) -> list[cizim.Isaret]:
    """Tarama sonucunu çizilecek işaretlere çevirir.

    Çeviri UYGULAMA katmanında yapılır: vision/cizim.py yetenek tiplerini
    tanımaz, yetenek katmanı da cv2 bilmez. Aradaki köprü burasıdır.
    """
    isaretler: list[cizim.Isaret] = []
    oturtma = tarama.oturtma

    for hedef in tarama.hedefler:
        isaretler.append(
            cizim.Isaret(hedef.poz_dunyada.konum_m, hedef.model_adi, cizim.SINIF_HEDEF)
        )

    if oturtma is None or oturtma.parca_pozu_dunyada is None:
        return isaretler

    ust_yuzey_z = model.govde_boyut_m[2] / 2.0

    for atlanan in tarama.atlananlar:
        # Bulunamayan delik görüntüde yok; yeri modelden hesaplanır ve
        # "baktık, göremedik" anlamında çarpıyla çizilir.
        eslesen = oturtma.delik(atlanan.model_adi)
        if atlanan.sebep == SEBEP_BULUNAMADI or eslesen is None:
            konum = delik_pozu(
                oturtma.parca_pozu_dunyada, model.delik(atlanan.model_adi), ust_yuzey_z
            ).konum_m
            sinif = cizim.SINIF_EKSIK
        else:
            konum = eslesen.tespit.poz_dunyada.konum_m
            sinif = cizim.SINIF_ATLANAN
        isaretler.append(
            cizim.Isaret(konum, f"{atlanan.model_adi}: {atlanan.sebep}", sinif)
        )

    for tespit in oturtma.eslesmeyen_tespitler:
        durum = tespit.nitelikler.get("durum", DURUM_BOS)
        isaretler.append(
            cizim.Isaret(tespit.poz_dunyada.konum_m, f"? {durum}", cizim.SINIF_ESLESMEYEN)
        )

    return isaretler


def panel_satirlari(
    ozet: ozet_modulu.OperatorOzeti, tarama: Any, tur_sirasi: int, tur_sayisi: int
) -> list[tuple[str, str]]:
    """§2 madde 7'nin istediği sayılar, artı kalite göstergeleri.

    Etiketi '!' ile başlayan satır uyarı rengiyle çizilir — operatörün gözü
    ilk oraya gitsin.
    """
    # TARAMA SATIRI `tarama` YOKKEN DE ÇİZİLİR — ölçülmüş bir çökmenin
    # düzeltmesi (2026-10-22). `app/panel.py:_yalniz_panel` buraya bilerek
    # `None` geçiyor (kare üretilemediğinde panel YİNE çizilsin diye, oranın
    # yorumu bunu söylüyor) ama bu satır tarama pozunu koşulsuz okuyordu:
    #
    #     AttributeError: 'NoneType' object has no attribute
    #     'kullanilan_tarama_pozu'
    #
    # Yani kol tarama pozuna giderken durduran operatöre panel, durdurmanın
    # sebebini göstermek yerine traceback veriyordu — kare o turda hiç
    # alınmamış olur. Satır KALDIRILMIYOR, yalnız poz adı düşüyor: süre
    # `ozet`ten geliyor ve kaybolan bir satır operatörün bilgi kaybıdır.
    tarama_satiri = f"{ozet.tarama_suresi_s:.2f} s"
    if tarama is not None:
        tarama_satiri += f" · {tarama.kullanilan_tarama_pozu}"

    satirlar: list[tuple[str, str]] = [
        ("tur", f"{tur_sirasi} / {tur_sayisi}"),
        ("bulunan delik", str(ozet.bulunan_delik)),
        ("islenen", str(ozet.islenen)),
        ("atlanan", str(ozet.atlanan_sayisi())),
        ("", ""),
        ("ortalama sapma", _mm(ozet.ortalama_sapma_mm)),
        ("en kotu sapma", _mm(ozet.en_kotu_sapma_mm)),
        ("oturtma artigi", _mm(ozet.oturtma_artigi_mm)),
        ("", ""),
        ("cevrim suresi", f"{ozet.tur_suresi_s:.2f} s"),
        ("delik basina", _saniye(ozet.delik_basina_sure_s)),
        ("tarama", tarama_satiri),
    ]

    if ozet.atlananlar:
        satirlar.append(("", ""))
        satirlar.append(("atlananlar", ""))
        satirlar.extend((f"  {ad}", sebep) for ad, sebep in ozet.atlananlar)

    # Sebep histogramı. `OperatorOzeti.sebepler` 2026-10-20'ye kadar HİÇ
    # gösterilmiyordu (yalnız app/panel.py:599'da loglanıyordu) — oysa
    # atlanan ve başarısız inişlerin İKİSİNİ birlikte sayan tek alan bu.
    # 6 delikte tek tek liste okunur, 20 delikte okunmaz; histogram
    # "neyin baskın olduğu" sorusunu bir bakışta cevaplar.
    if ozet.sebepler:
        satirlar.append(("", ""))
        satirlar.append(("sebepler", ""))
        satirlar.extend(
            (f"  {sebep}", str(sayi)) for sebep, sayi in _sebep_sirasi(ozet.sebepler)
        )

    # KAMERANIN GÖRDÜĞÜ — tanı satırı. Bu sayılar PR 4'te öğretme
    # penceresine çıkmıştı ama ÇEVRİM ekranına hiç gelmiyordu, çünkü
    # `yetenek/tarama.py` sade `bul()` çağırıyordu ve tanı özete hiç
    # ulaşmıyordu. Operatörün "neden bulamadı" sorusu burada cevaplanıyor.
    #
    # DOYGUNLUK UYARI DEĞİL: eşiği PR 3 ÖLÇECEK. "%" işaretinin yanına
    # uydurulmuş bir sınır koymak, tam da kaçındığımız şey olurdu
    # (config/vision.yaml:103-108: bu blok hiçbir karara girmez).
    if ozet.yuzey_parlakligi is not None or ozet.olcek_mm is not None:
        satirlar.append(("", ""))
        # ASCII, çevredeki bütün etiketlerle TUTARLI olsun diye — cv2'nin
        # sınırı olduğu için değil. "cv2 Türkçe basamaz" gerekçesi ölçülüp
        # yanlışlandı (tests/test_ekran.py:test_cv2_TURKCE_BASABILIYOR);
        # etiketleri Türkçeye çevirmek artık yapılabilir ama bütün
        # `--kaydet` görüntülerini oynatır, yani ayrı bir işin konusu.
        satirlar.append(("kameranin gordugu", ""))
        if ozet.yuzey_parlakligi is not None:
            satirlar.append(("  yuzey parlakligi", f"{ozet.yuzey_parlakligi:.0f}"))
        if ozet.doygunluk_orani is not None:
            satirlar.append(("  doygunluk", f"%{ozet.doygunluk_orani * 100.0:.1f}"))
        if ozet.olcek_mm is not None:
            satirlar.append(("  olcek", f"{ozet.olcek_mm:.3f} mm/piksel"))

    # Eleme hunisi: kontur girer, kapılardan geçer, kabul çıkar. Dört kapı
    # 2026-09-25'e kadar SESSİZDİ (üçü hiç loglanmıyordu, dördüncüsü DEBUG
    # seviyesindeydi); PR 6 onları loga aldı, buraya hiç gelmemişlerdi.
    if ozet.delik_elemesi:
        satirlar.append(("", ""))
        satirlar.append(("delik elemesi", ""))
        satirlar.extend((f"  {ad}", str(sayi)) for ad, sayi in ozet.delik_elemesi)

    # Çarpışma koruması — 2026-10-20'ye kadar operatör ekranında "koruma"
    # kelimesi HİÇ geçmiyordu. `carpisma:` bloğu silinmiş ya da adı yanlış
    # yazılmış bir hücrede her hareket korumasız koşuyor ve panel BİREBİR
    # aynı görünüyordu (yetenek/hucre.py:41-44). Sayılar `yetenek/koruma.py`
    # `bosluk_raporu`nun logladıklarının aynısı: tek kaynak.
    if ozet.koruma is not None and ozet.koruma.kurulu:
        satirlar.append(("", ""))
        # "seans" ETİKETTE: sayaçlar tur başına sıfırlanmıyor, pay seçilecek
        # sayı seans boyunca görülen en dar boşluktur.
        satirlar.append(
            ("koruma (seans)", f"{ozet.koruma.denetlenen_hareket} denetlendi")
        )
        if ozet.koruma.gozlenen_en_dar_mm is not None:
            satirlar.append(
                (
                    "  en dar bosluk",
                    f"{ozet.koruma.gozlenen_en_dar_mm:.1f} mm · "
                    f"{ozet.koruma.gozlenen_en_dar_cift}",
                )
            )

    uyarilar: list[tuple[str, str]] = []
    # Korumanın SESSİZCE kapalı olması, olmamasından kötüdür
    # (tests/test_koruma.py:226). Bu yüzden uyarı bloğunun BAŞINDA.
    if ozet.koruma is not None and not ozet.koruma.kurulu:
        uyarilar.append(("!carpisma korumasi", "KURULU DEGIL"))
    if ozet.koruma is not None and ozet.koruma.reddedilen_hareket:
        uyarilar.append(("!koruma reddetti", str(ozet.koruma.reddedilen_hareket)))
    if ozet.kimlik_belirsiz:
        # Sapma ölçüsünde HİÇ görünmeyen ama üretimde parçayı bozan hata.
        uyarilar.append(("!kimlik belirsiz", "rakip cozum var"))
    if ozet.basarisiz:
        uyarilar.append(("!basarisiz inis", str(ozet.basarisiz)))
    if ozet.eksik_delikler:
        # ADLARI da basılıyor. Sayı tek başına "hangi delik" sorusunu
        # cevaplamıyordu ve cevabı `ozet.eksik_delikler`de hazır duruyordu;
        # operatör masadaki parçaya bakacaksa hangi deliğe bakacağını
        # bilmesi gerekir. Ad listesi sıralı geliyor (oturtmadan).
        uyarilar.append(("!bulunamayan delik", str(len(ozet.eksik_delikler))))
        uyarilar.extend((f"  {ad}", "") for ad in ozet.eksik_delikler)
    if ozet.eslesmeyen_tespit:
        uyarilar.append(("!modelde olmayan leke", str(ozet.eslesmeyen_tespit)))
    if not ozet.tamamlandi:
        uyarilar.append(("!tur yarim kaldi", ozet.sebep))

    if uyarilar:
        satirlar.append(("", ""))
        satirlar.extend(uyarilar)
    return satirlar


# --- küçük yardımcılar ---------------------------------------------------


def _sebep_sirasi(sebepler: Any) -> list[tuple[str, int]]:
    """Histogramın satır sırası: ÇOK OLAN ÜSTTE, eşitlikte ada göre.

    Sıra BELİRLENİMCİ olmak zorunda. `Counter.most_common()` eşit sayıları
    ekleme sırasında bırakır; o sıra tarama sonucunun geliş sırasına bağlı
    olduğu için aynı sahne iki koşuda iki farklı ekran üretebilirdi ve
    `--kaydet` görüntüleri ile satır testleri sebepsiz oynardı.
    """
    return sorted(sebepler.items(), key=lambda ikili: (-ikili[1], ikili[0]))


def _mm(deger: Optional[float]) -> str:
    return "-" if deger is None else f"{deger:.3f} mm"


def _saniye(deger: Optional[float]) -> str:
    return "-" if deger is None else f"{deger:.2f} s"
