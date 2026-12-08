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

from driver.base import Pose
from driver.camera import Frame, Intrinsics
from vision.detector import Detection


@dataclass(frozen=True)
class HoleFiltering:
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

    contour: int
    out_of_area: int
    clipped: int
    no_center: int
    projection_error: int
    accepted: int


@dataclass(frozen=True)
class Diagnostics:
    """Tek bir karenin teşhis sayıları. Hepsi dünya/fiziksel birimde.

    yuzey_parlakligi: plaka yüzeyinin 0..255 aralığındaki referans
        parlaklığı — maskenin TAMAMINDAN alınan tek 75. persentil.
        Bağımsız olarak yeniden hesaplanmaz; `_yuzey_parlakligi`nin
        döndürdüğü sayının aynısıdır.

        BU SATIR 2026-10-20'YE KADAR "dedektörün FİİLEN kullandığı 75.
        persentil" DİYORDU VE PR 2'DEN BERİ YARISI YANLIŞTI. Eşikleme ve
        boş/dolu sınıflandırması `_yuzey_parlaklik_alani`nın ürettiği
        (H,W) UZAMSAL ALANA geçti (plaka_dedektoru.py:407-411 dizi
        yayılımı, :462-471 kontur merkezinde örnekleme); skalerin kalan
        iki işi "plaka hiç görünmüyor" kapısı (:389-390) ve alanın boş
        bloklarını doldurmak (:404, :469).

        İkinci ayrışma maskede: skaler GENİŞLETİLMİŞ arama maskesinden
        (:192), alan ve `doygunluk_orani` ise GENİŞLETİLMEMİŞ plaka
        maskesinden (:402, :609) ölçülüyor.

        Bildirilen sayı DEĞİŞTİRİLMEDİ, çünkü değiştirmek §3'ü oynatır ve
        hangi istatistiğin operatöre doğru hizmet ettiği ölçülmedi — o
        PR 3'ün sorusu. Burada düzeltilen şey SAYI değil BEYAN.

    doygunluk_orani: plaka maskesinin 0..1 aralığında ne kadarının
        doygunluk eşiğine dayandığı. Plaka bulunamadıysa tüm kareden
        ölçülür ve `plaka_bulundu` bunu söyler — sessizce sıfır döndürmek
        yalan olurdu.

    olcek_m: bir pikselin plaka yüzeyinde kaç METRE ettiği. Ekranda
        milimetreye çevrilir (ui/form.py'nin birim kuralı).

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
        (ui/form.py:17-19). Plaka bulunduysa None.
    """

    surface_brightness: float
    saturation_ratio: float
    scale_m: float
    plate_found: bool
    plate_candidate_count: int
    largest_candidate_edges_m: Optional[Tuple[float, float]] = None
    # Delik hiç aranmadıysa (plaka bulunamadı) None kalır: "hiç aranmadı"
    # ile "arandı, hepsi elendi" ayrı şeylerdir ve sıfır göstermek ikincisini
    # söylerdi.
    hole_filtering: Optional[HoleFiltering] = None


@runtime_checkable
class DiagnosticsProvider(Protocol):
    """Tanı üretebilen dedektör — İSTEĞE BAĞLI yetenek.

    `Detector` arayüzüne eklenmedi ve eklenmemeli: "yüzey parlaklığı" ya da
    "doygunluk oranı" klasik eşiklemeye özgü kavramlardır. Öğrenme tabanlı
    bir dedektörde karşılıkları yoktur; zorunlu bir metot onu bu sayıları
    UYDURMAYA zorlardı. Çağıran `isinstance(dedektor, TaniVerebilen)` ile
    sorar, yoksa tanısız çalışır.
    """

    def find_with_diagnostics(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> Tuple[Sequence[Detection], Diagnostics]:
        """Tespitleri ve o karenin tanısını birlikte döndürür."""
        ...
