"""Dedektörün bir kareye bakarken ürettiği TEŞHİS sayıları.

Tespit ile tanı ayrı şeylerdir ve ayrı durmaları bilinçlidir:

  - `Tespit` karede BULUNAN nesnedir. Üst katman onunla iş yapar.
  - `Tani` karenin KENDİSİNİ tarif eder. Hiçbir karara girmez; operatöre
    "sistem neye bakarak böyle dedi" sorusunun cevabını verir.

Ayrımın pratik sonucu şudur: plaka bulunamadığında ortada asılacak bir
`Tespit` yoktur — ve operatörün sayılara en çok ihtiyaç duyduğu an tam
olarak odur. Tanı o durumda da üretilir.

BU MODÜL ÖLÇER, DAVRANMAZ (Faz 18 PR 4 kararı). Buradaki hiçbir sayı bir
eşiğe, bir elemeye ya da bir sınıflandırmaya geri beslenmez. Doygunluk
oranının dedektörün davranışını DEĞİŞTİRMESİ ayrı bir işin konusudur
(PR 3: aydınlatmada oran sıkışması) ve o iş bir eşik seçmek zorunda —
eşiği uydurmak yerine buradan gelen ölçümle seçsin diye tanı önce geliyor.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol, Sequence, Tuple, runtime_checkable

from driver.base import Poz
from driver.camera import IcParametreler, Kare
from vision.detector import Tespit


@dataclass(frozen=True)
class DelikElemesi:
    """Bir karede kaç delik adayının HANGİ KAPIDA elendiği.

    Faz 18 PR 6a. Dedektör bir delik adayını dört ayrı yerde düşürebiliyor
    ve bunların üçü hiçbir iz bırakmıyordu; dördüncüsü (kırpılma) sayılıyor
    ama DEBUG seviyesinde yazıldığı için INFO ayarında hiç basılmıyordu.
    Gerçek hücrede "delik neden bulunamadı" sorusunun cevabı tam olarak
    burada kayboluyordu.

    Sayılar TEŞHİSTİR, karar değil: hiçbiri bir eşiğe geri beslenmez
    (bu modülün başlığındaki kural). Hangi kapının saydığını bilmek,
    eşiği mi yoksa sahneyi mi düzelteceğini söyler:

    kontur: leke maskesinden çıkan ham kontur sayısı — elemeden ÖNCE.
    alan_disi: beklenen delik alanının alt/üst sınırına uymayanlar.
        Baskınsa beyan edilen çap ile sahnedeki delik uyuşmuyordur.
    kirpilan: arama bölgesinin kenarına değen, yani eksik görülen leke.
        Baskınsa plaka kadraja sığmıyordur.
    merkez_yok: ağırlık merkezi hesaplanamayan dejenere kontur.
    projeksiyon_hatasi: ışın delik düzlemiyle kesişmedi. Baskınsa kamera
        pozu ya da kalibrasyon şüphelidir — sahne değil.
    kabul: Tespit olarak dışarı çıkan delik sayısı.
    """

    kontur: int
    alan_disi: int
    kirpilan: int
    merkez_yok: int
    projeksiyon_hatasi: int
    kabul: int


@dataclass(frozen=True)
class Tani:
    """Tek bir karenin teşhis sayıları. Hepsi dünya/fiziksel birimde.

    yuzey_parlakligi: plaka yüzeyinin 0..255 aralığındaki referans
        parlaklığı — dedektörün FİİLEN kullandığı 75. persentil. Bağımsız
        olarak yeniden hesaplanmaz: bildirilen sayı dedektörün kullandığı
        sayı olmazsa, operatöre dedektörün davranışını AÇIKLAMAYAN bir
        sayı gösterilmiş olur.

    doygunluk_orani: plaka maskesinin 0..1 aralığında ne kadarının
        doygunluk eşiğine dayandığı. Plaka bulunamadıysa tüm kareden
        ölçülür ve `plaka_bulundu` bunu söyler — sessizce sıfır döndürmek
        yalan olurdu.

    olcek_m: bir pikselin plaka yüzeyinde kaç METRE ettiği. Ekranda
        milimetreye çevrilir (arayuz/form.py'nin birim kuralı).

    plaka_adayi_sayisi: PLAKA alan süzgecini geçen kontur sayısı — delik
        sayısı DEĞİL. Delikler zaten `Tespit` olarak dönüyor ve oradan
        sayılır; bu alan "plaka neden bulunamadı" sorusunun yanındaki
        ikinci kanıttır (0 ise hiçbir kontur ölçüye uymamış).

    delik_elemesi: delik adaylarının hangi kapıda elendiği (DelikElemesi).
        Plaka bulunamadıysa delik hiç aranmaz ve None kalır.

    en_buyuk_aday_kenarlari_m: plaka BULUNAMADIĞINDA, alan süzgecine
        takılan en büyük konturun dünya ölçüsündeki kenarları. Beyan
        hatasının tek teşhisi budur: operatör 0.12 yerine 12 yazdığında
        dedektör "plaka yok" der ve sebebini söyleyemez
        (arayuz/form.py:17-19). Plaka bulunduysa None.
    """

    yuzey_parlakligi: float
    doygunluk_orani: float
    olcek_m: float
    plaka_bulundu: bool
    plaka_adayi_sayisi: int
    en_buyuk_aday_kenarlari_m: Optional[Tuple[float, float]] = None
    # Delik hiç aranmadıysa (plaka bulunamadı) None kalır: "hiç aranmadı"
    # ile "arandı, hepsi elendi" ayrı şeylerdir ve sıfır göstermek ikincisini
    # söylerdi.
    delik_elemesi: Optional[DelikElemesi] = None


@runtime_checkable
class TaniVerebilen(Protocol):
    """Tanı üretebilen dedektör — İSTEĞE BAĞLI yetenek.

    `Detector` arayüzüne eklenmedi ve eklenmemeli: "yüzey parlaklığı" ya da
    "doygunluk oranı" klasik eşiklemeye özgü kavramlardır. Öğrenme tabanlı
    bir dedektörde karşılıkları yoktur; zorunlu bir metot onu bu sayıları
    UYDURMAYA zorlardı. Çağıran `isinstance(dedektor, TaniVerebilen)` ile
    sorar, yoksa tanısız çalışır.
    """

    def bul_ve_tani(
        self,
        kare: Kare,
        ic_parametreler: IcParametreler,
        kamera_pozu_dunyada: Poz,
    ) -> Tuple[Sequence[Tespit], Tani]:
        """Tespitleri ve o karenin tanısını birlikte döndürür."""
        ...
