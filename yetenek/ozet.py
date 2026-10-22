"""Operatör ekranının verisi — PROJE.md §2 madde 7'nin karşılığı.

    "Ekranda gösterir: bulunan delik sayısı, işlenen, atlanan ve sebebi,
     ortalama sapma, çevrim süresi."

Bu modül **saf**tır: cv2 tanımaz, pencere bilmez, biçimlendirme yapmaz.
Yalnız sayı üretir. Sunumun ayrı tutulması bilinçli — §6 ilerde FastAPI +
tarayıcı öngörüyor; o gün gelirse yalnız yeni bir sunum yazılır, bu katman
aynen kalır.

**EN ÖNEMLİ KURAL: yalnız gerçek hücrede de elde edilebilen sayı.**

app/senaryo.py TOPLAM sapmayı ölçer: ucun fiili konumu ile deliğin GERÇEK
merkezi arasındaki fark. O sayı sim/sahne.py'den gelir ve gerçek hücrede
YOKTUR — bilinseydi görmeye gerek kalmazdı.

Buradaki sapma başka bir şeydir: komutlanan hedef ile ucun fiilen vardığı yer
arasındaki fark (DokunSonucu.sapma_m). Bu KOL bileşenidir ve gerçek hücrede
de eklem geri beslemesi + ileri kinematikle ölçülebilir.

Ayrım şart. Ölçüm için gereken bilgiyi operatör yoluna sokmak, simülasyonda
dolu görünüp gerçek hücrede yarısı boş kalan bir ekran üretir: orada
`parca_sahnesi` None'dur (common/fabrika.py) ve gerçek konum diye bir şey
gelmez.
"""

from __future__ import annotations

import statistics
from collections import Counter
from dataclasses import dataclass, field
from typing import Optional

from yetenek.cevrim import TurSonucu
from yetenek.koruma import KorumaOzeti
from yetenek.sonuclar import SEBEP_TAMAM


@dataclass(frozen=True)
class OperatorOzeti:
    """Bir turun operatöre gösterilecek hâli.

    bulunan_delik: görüntüde bulunup modele oturan delik sayısı. Modelde olup
        bulunamayanlar buraya girmez, `eksik_delikler`de sayılır.
    islenen: kolun inip kalktığı delik sayısı.
    atlananlar: model adı -> sebep. Sebepler yetenek/hedefler.py ve
        yetenek/sonuclar.py'deki SEBEP_* sabitleridir; metin koda gömülmez,
        ekranda aynen bu değerler görünür.
    ortalama_sapma_mm / en_kotu_sapma_mm: KOL sapması (komutlanan ↔ varılan).
        Gerçeğe karşı ölçülen toplam sapma DEĞİLDİR — modül docstring'ine
        bakınız.
    oturtma_artigi_mm: tespitlerin modele ne kadar oturduğu (RMS). Gerçek
        hücrede de elde edilir ve "bu parça bu model mi" sorusunun cevabıdır.
    kimlik_belirsiz: aynı tespitleri BAŞKA deliklere atayan rakip bir çözüm
        var. Simetrik parçada olur ve kimlikler güvenilmez demektir; operatör
        bunu görmezse kol her turda yanlış deliğe gider ve sapma ölçüsünde
        bu HİÇ görünmez.
    """

    bulunan_delik: int = 0
    islenen: int = 0
    basarisiz: int = 0
    atlananlar: tuple[tuple[str, str], ...] = field(default_factory=tuple)
    sebepler: Counter = field(default_factory=Counter)
    eksik_delikler: tuple[str, ...] = field(default_factory=tuple)
    eslesmeyen_tespit: int = 0

    ortalama_sapma_mm: Optional[float] = None
    en_kotu_sapma_mm: Optional[float] = None

    tur_suresi_s: float = 0.0
    delik_basina_sure_s: Optional[float] = None
    tarama_suresi_s: float = 0.0

    oturtma_artigi_mm: Optional[float] = None
    kimlik_belirsiz: bool = False

    tamamlandi: bool = False
    sebep: str = SEBEP_TAMAM

    # Çarpışma koruması. None = çağıran hiç bildirmedi (eski çağrı biçimi);
    # `KorumaOzeti(kurulu=False)` = bildirdi ve koruma YOK. İkisi ayrı
    # şeylerdir ve ekran yalnız ikincisini uyarı olarak basar — bilinmeyen
    # bir şeyi "kapalı" diye göstermek yanlış alarm olurdu.
    koruma: Optional[KorumaOzeti] = None

    # Karenin teşhis sayıları (vision/tani.py). Dedektörün tanı üretmesi
    # İSTEĞE BAĞLI, o yüzden hepsi None olabilir.
    #
    # Dördü de modülün §11-24'teki kuralına uyuyor: GERÇEK HÜCREDE DE elde
    # edilebilir. Yüzey parlaklığı, doygunluk ve ölçek kameranın gördüğünden
    # ölçülüyor; eleme sayaçları dedektörün kendi kapılarından geliyor.
    yuzey_parlakligi: Optional[float] = None
    doygunluk_orani: Optional[float] = None
    olcek_mm: Optional[float] = None
    # Sözlük DEĞİL sıralı çift: sunum katmanı sıralama varsayımı yapmasın.
    # Yalnız sıfırdan büyük kapılar taşınır — "0 eleme" satırı bilgi değil
    # gürültüdür.
    delik_elemesi: tuple[tuple[str, int], ...] = field(default_factory=tuple)

    def atlanan_sayisi(self) -> int:
        return len(self.atlananlar)


def ozetle(
    tur: TurSonucu, koruma_ozeti: Optional[KorumaOzeti] = None
) -> OperatorOzeti:
    """Bir turun ham sonucunu operatör ekranının sayılarına çevirir.

    Tarama başarısız olduğunda bile özet üretilir — boş bir ekran "sistem
    dondu mu" sorusunu doğurur, oysa masada parça olmaması olağan bir
    durumdur ve sebebi söylenmelidir.

    `koruma_ozeti` AYRI PARAMETRE, `TurSonucu`nun alanı DEĞİL. İki sebep:
    `TurSonucu` ham ve yorumlanmamış sonuçtur (yetenek/cevrim.py:59-61),
    koruma sayaçları ise SEANS boyu birikir — bir turun ham sonucu değil.
    Varsayılanı None olması da bilinçli: bütün eski `ozetle(tur)`
    çağrıları çalışmaya devam ediyor ve §3 ölçüm araçları kıpırdamıyor.
    """
    if tur.basarisiz_tarama is not None:
        tarama = tur.basarisiz_tarama
        return OperatorOzeti(
            bulunan_delik=_bulunan(tarama),
            atlananlar=_atlananlar(tarama),
            sebepler=Counter({tarama.sebep: 1}),
            eksik_delikler=_eksikler(tarama),
            eslesmeyen_tespit=_eslesmeyen(tarama),
            tarama_suresi_s=tarama.sure_s,
            tur_suresi_s=tur.tur_suresi_s,
            oturtma_artigi_mm=_artik_mm(tarama),
            kimlik_belirsiz=_belirsiz(tarama),
            tamamlandi=False,
            sebep=tarama.sebep,
            koruma=koruma_ozeti,
            **_tani_alanlari(tarama),
        )

    kayit = tur.son_kayit()
    if kayit is None:
        return OperatorOzeti(
            tur_suresi_s=tur.tur_suresi_s,
            tamamlandi=tur.tamamlandi,
            koruma=koruma_ozeti,
        )

    tarama, dolasma = kayit.tarama, kayit.dolasma

    sapmalar_mm = [
        dokunus.sapma_m * 1000.0 for dokunus in dolasma.dokunuslar if dokunus.basarili
    ]
    sureler_s = [dokunus.sure_s for dokunus in dolasma.dokunuslar if dokunus.basarili]

    sebepler: Counter = Counter(atlanan[1] for atlanan in _atlananlar(tarama))
    for dokunus in dolasma.dokunuslar:
        if not dokunus.basarili:
            sebepler[dokunus.sebep] += 1

    return OperatorOzeti(
        bulunan_delik=_bulunan(tarama),
        islenen=sum(1 for dokunus in dolasma.dokunuslar if dokunus.basarili),
        basarisiz=dolasma.basarisiz_sayisi,
        atlananlar=_atlananlar(tarama),
        sebepler=sebepler,
        eksik_delikler=_eksikler(tarama),
        eslesmeyen_tespit=_eslesmeyen(tarama),
        ortalama_sapma_mm=_yuvarla(statistics.mean(sapmalar_mm)) if sapmalar_mm else None,
        en_kotu_sapma_mm=_yuvarla(max(sapmalar_mm)) if sapmalar_mm else None,
        tur_suresi_s=tur.tur_suresi_s,
        delik_basina_sure_s=(
            round(statistics.mean(sureler_s), 2) if sureler_s else None
        ),
        tarama_suresi_s=tarama.sure_s,
        oturtma_artigi_mm=_artik_mm(tarama),
        kimlik_belirsiz=_belirsiz(tarama),
        tamamlandi=tur.tamamlandi,
        sebep=tur.sebep if not tur.tamamlandi else SEBEP_TAMAM,
        koruma=koruma_ozeti,
        **_tani_alanlari(tarama),
    )


def _tani_alanlari(tarama) -> dict:
    """Tanıyı özetin alanlarına çevirir — yokluğu olağan.

    `getattr` ile okunuyor, `isinstance` ile değil: bu modül `vision/`
    katmanını TANIMAMALI (PROJE.md §4 katman yönü yetenek → vision ve
    tests/test_ekran.py:248 ters yönü yasaklıyor). Tanı buraya yolcu
    olarak geliyor ve alanları ördek tipiyle okunuyor.
    """
    tani = getattr(tarama, "tani", None)
    if tani is None:
        return {}
    olcek_m = getattr(tani, "olcek_m", None)
    return {
        "yuzey_parlakligi": getattr(tani, "yuzey_parlakligi", None),
        "doygunluk_orani": getattr(tani, "doygunluk_orani", None),
        "olcek_mm": None if olcek_m is None else round(olcek_m * 1000.0, 4),
        "delik_elemesi": _eleme_ciftleri(getattr(tani, "delik_elemesi", None)),
    }


def _eleme_ciftleri(eleme) -> tuple[tuple[str, int], ...]:
    """Eleme sayaçlarını (ad, sayı) çiftlerine çevirir.

    Delik hiç aranmadıysa (plaka bulunamadı) `None` gelir ve boş dönülür:
    "hiç aranmadı" ile "arandı, hepsi elendi" ayrı şeylerdir ve sıfır
    göstermek ikincisini söylerdi (vision/tani.py).

    Sıra SABİT ve kaynak sırasıdır, sayıya göre değil: bunlar bir
    histogram değil bir HUNİ — kontur girer, kapılardan geçer, kabul
    çıkar. Sayıya göre dizmek huniyi okunmaz kılardı.
    """
    if eleme is None:
        return ()
    ciftler = []
    for ad in ("kontur", "alan_disi", "kirpilan", "merkez_yok", "projeksiyon_hatasi", "kabul"):
        deger = getattr(eleme, ad, None)
        if deger:
            ciftler.append((ad, int(deger)))
    return tuple(ciftler)


# --- oturtmadan okunanlar ------------------------------------------------
#
# Oturtma tarama başarısızken None olabilir; her erişim ona göre korunur.
# Ekranın çökmemesi, sistemin bir şey bulamadığı anda en çok gereken şeydir.


def _bulunan(tarama) -> int:
    oturtma = tarama.oturtma
    return len(oturtma.eslesenler) if oturtma is not None else 0


def _atlananlar(tarama) -> tuple[tuple[str, str], ...]:
    return tuple((atlanan.model_adi, atlanan.sebep) for atlanan in tarama.atlananlar)


def _eksikler(tarama) -> tuple[str, ...]:
    oturtma = tarama.oturtma
    return tuple(oturtma.eksik_model_delikleri) if oturtma is not None else ()


def _eslesmeyen(tarama) -> int:
    oturtma = tarama.oturtma
    return len(oturtma.eslesmeyen_tespitler) if oturtma is not None else 0


def _artik_mm(tarama) -> Optional[float]:
    oturtma = tarama.oturtma
    return _yuvarla(oturtma.artik_rms_m * 1000.0) if oturtma is not None else None


def _belirsiz(tarama) -> bool:
    oturtma = tarama.oturtma
    return bool(oturtma.belirsiz) if oturtma is not None else False


def _yuvarla(deger: float) -> float:
    return round(deger, 4)
