"""J2 doyumu ve bastırma — §5'in TORK ALT SINIRININ ölçüm aracı.

--- NEDEN YAZILDI ---

PROJE.md §5 şunu yazıyor:

    "Tahrik — J2 için ÖLÇÜLMÜŞ ALT SINIR: 3.5 Nm. Altında J2 iniş boyunca
     doyuyor ve kol frenleyemiyor."

Bu satır Faz 12/13'te motor ve redüksiyon seçecek sayıdır. İki sorunu var:

1. **Dayandığı süpürme, cıvatalı temas düzeltmesinden ÖNCE koşuldu.** O
   düzeltme (PROJE.md §3, 2026-09-06) en derin bastırmayı 3.124 mm'den
   0.810 mm'ye indirdi. Yani "torkun bağlayıcı olmaktan çıktığı nokta",
   artık var olmayan bir artefaktın üstünde ölçülmüş olabilir. Cıvatalı
   temasın artığı FLANŞ YÜKÜYLE ölçekleniyordu ve tork payı da o artığı
   besleyen çözücünün aynı kısıt kümesindeydi — bağıntının tamamı ya da bir
   kısmı oradan gelmiş olabilir.

2. **Süpürmeyi yapan araç depoya girmedi.** §5 aynı hatayı bir kez daha
   kaydetmişti: *"ölçen araç depoya girmemişti ve yeniden ölçmek için elde
   tekrarlanabilir hiçbir şey yoktu."* app/tork_olcum.py tam bu yüzden
   yazıldı — ama o STATİK yerçekimi torkunu ölçer (ters dinamik, sahne
   koşmaz). Doyum ve aşma DİNAMİK büyüklüklerdir ve karşılıkları yazılmadı.

Bu araç ikinci boşluğu kapatır: süpürme artık depoda, tek komutla yeniden
koşulabiliyor.

--- NE ÖLÇER ---

`limitler.kuvvet_pay_orani` süpürülür ve her değer için üç sayı raporlanır:

    J2 doyum oranı     iniş boyunca uygulanan motor torkunun tavana dayandığı
                       örneklerin payı — MEKANİZMA
    geçici aşma        ucun komutlanan iniş düzleminin altına en çok ne kadar
                       daldığı — §3'ün eski tablosundaki "Aşma" sütunu
    oturmuş sapma      iniş bittiğinde ölçülen dikey sapma (DokunSonucu),
                       işaretli: negatif = bastırıyor

Üçü birden gerekir. Doyum tek başına "kol zorlanıyor" der ama bedelini
söylemez; aşma tek başına bedeli söyler ama sebebini değil.

--- İKİ SÜPÜRME EKSENİ VAR VE FARKLARI FİZİKSELDİR (2026-09-07, Faz 12 adım 0c) ---

`--pay`  `limitler.kuvvet_pay_orani`'nı değiştirir: torku HIZDAN BAĞIMSIZ
         artırır. Fiziksel karşılığı "daha büyük motor almak"tır ve bedeli
         para, kütle, akım ve ısıdır — hiçbiri bu araçta görünmez.

`--oran` `tahrik.reduksiyon`'u değiştirir: torku artırırken hızı AYNI ORANDA
         düşürür. Fiziksel karşılığı "aynı motoru daha çok redüksiyonla
         sürmek"tir ve bedeli hızdır — bu araçta GÖRÜNÜR.

**§5'in 2026-09-06 tork tablosu yalnız `--pay` ile koşulmuştu**, yani torku
bedavaya artırılabilir bir şey gibi fiyatlıyordu. Oysa hızın bağlayıcı
olabildiği ÖLÇÜLMÜŞTÜ: 0.6 rad/s'de kol tarama pozlarına 15 s'lik zaman
aşımı içinde yetişemiyordu. `--oran` bu eksiği kapatır ve rapora üç sütun
daha ekler — eklem hız tavanı, tamamlanan tur, tur süresi — çünkü
redüksiyonun bedeli tam olarak orada görünür.

Oran, URDF'in KENDİ üreticisinden geçer (`kinematics/urdf_uret`): tork ve
hız orada tek formülden türetiliyor, yani bu araç ikinci bir tahrik modeli
taşımıyor.

--- ÖLÇÜM ÖLÇTÜĞÜNÜ BOZMAZ ---

Duruş ve tork ÜRETİM istemcisinden, adım atmadan okunur (`getJointStates`
simülasyonu ilerletmez). Sürücünün `durum_al()` metodu simülasyonu bir adım
İLERLETİR; örnekleyici onu çağırsaydı her yoklamada iki adım atılır ve
ölçülen yörünge bozulurdu. Bu, app/carpisma_olcum.py'nin adım 0'da ölçerek
bulduğu artefakttır (PROJE.md §3) ve okuyucusu buradan da kullanılıyor.

--- KOŞMA ---

    .venv/bin/python app/tork_dinamik_olcum.py --tur 5
    .venv/bin/python app/tork_dinamik_olcum.py --tur 20 --pay 0.80 --pay 3.00
    .venv/bin/python app/tork_dinamik_olcum.py --tur 20 --pay 0.80 \\
        --oran 8 --oran 12 --oran 16 --oran 20

Ayar DOSYALARI değiştirilmez; pay yüklenmiş sözlükte ezilir. Motor kararı
Faz 12/13'ün işidir (PROJE.md §14, 2026-09-06) — bu araç ölçer, seçmez.
"""

from __future__ import annotations

import argparse
import logging
import itertools
import statistics
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app.carpisma_olcum import OrneklenenKol, UretimOkuyucu  # noqa: E402
from common import ayarlar, fabrika, parca_modeli  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import Poz, SurucuHatasi  # noqa: E402
from kinematics import cerceveler, urdf_uret  # noqa: E402
from yetenek import cevrim  # noqa: E402
from yetenek.hucre import Hucre  # noqa: E402

_kayitci = logging.getLogger("app.tork_dinamik")

# Süpürmenin varsayılan noktaları §3'teki ESKİ tabloyla aynı seçildi
# (0.40 / 0.80 / 1.00 / 1.40 / 2.00 / 3.00) — yeni sayılar eskisinin tam
# karşısına konabilsin diye. 0.80 bugünkü ayardır.
_VARSAYILAN_PAYLAR = (0.40, 0.80, 1.00, 1.40, 2.00, 3.00)


class TorkOkuyucu(UretimOkuyucu):
    """Üretim sahnesinden uygulanan motor torkunu da okur — adım atmadan.

    UretimOkuyucu'nun alt sınıfı çünkü okunacak yer, gövdenin bulunma yolu ve
    "ilerletme" yasağı birebir aynı; değişen yalnız hangi alanın alındığı.
    `getJointStates` her eklem için (konum, hız, tepki kuvvetleri, UYGULANAN
    MOTOR TORKU) döndürür ve dördüncüsü POSITION_CONTROL'de tavana kırpılmış
    hâldedir — doyum tam olarak o kırpmanın gerçekleştiği andır.

    TAVAN BURADA YENİDEN HESAPLANIR, sürücünün özel alanından okunmaz:
    URDF'in eklem başına `effort` değeri (getJointInfo[10]) çarpı ayardaki
    `kuvvet_pay_orani`. Kural sim/pybullet_driver.py'deki ile aynı satırdır;
    ikinci kez yazılmasının sebebi, ölçüm aracının sürücünün içine uzanmaması
    (app/carpisma_olcum.py'deki "gövde ADIYLA bulunur" ilkesi). Ayrışma
    ihtimali _kendini_sina() ile kapatılır.
    """

    def __init__(
        self, istemci: Any, robot_adi: str, uc_link_adi: str, kuvvet_pay_orani: float
    ) -> None:
        super().__init__(istemci, robot_adi, uc_link_adi)
        self.eklem_adlari = tuple(
            istemci.getJointInfo(self._govde, indeks)[1].decode()
            for indeks in self._eklem_indeksleri
        )
        self.kuvvet_tavanlari_nm = tuple(
            float(istemci.getJointInfo(self._govde, indeks)[10]) * kuvvet_pay_orani
            for indeks in self._eklem_indeksleri
        )
        # HIZ DA URDF'TEN OKUNUYOR (getJointInfo[11]) ve raporda torkun
        # YANINDA duruyor. Reduksiyonla alinan her Nm ayni oranda rad/s
        # odemesidir; tavani yazip hizi yazmamak torku bedava gostermek olur.
        # PAY UYGULANMADAN yaziliyor: surucunun hiz_pay_orani'ni raporu okuyan
        # kisi bilir ve iki farkli pay ayni sutunda karisirdi.
        self.hiz_tavanlari_rad_s = tuple(
            float(istemci.getJointInfo(self._govde, indeks)[11])
            for indeks in self._eklem_indeksleri
        )

    def tork_ve_durus(self) -> tuple[tuple[float, ...], Any]:
        """Uygulanan motor torkları ve flanşın DÜNYA pozu. İlerletmez."""
        durumlar = self._istemci.getJointStates(self._govde, self._eklem_indeksleri)
        torklar = tuple(abs(float(durum[3])) for durum in durumlar)
        link = self._istemci.getLinkState(
            self._govde, self._flans_indeksi, computeForwardKinematics=1
        )
        return torklar, Poz(konum_m=tuple(link[4]), yonelim_quat=tuple(link[5]))


class DoyumOlcumu:
    """Her sim adımında bir örnek: doyum bayrakları ve TCP yüksekliği.

    AŞMA "DÜZLEM ALTI GEZİ" OLARAK GRUPLANIR, segmente göre değil. Bir iniş,
    ucun komutlanan düzlemin altına indiği ve geri çıktığı KESİNTİSİZ bir
    örnek dizisidir; hareket segmentine göre gruplanırsa aynı iniş ikiye
    bölünür (iniş segmenti derin, kalkış segmenti oturmuş hatayı gösterir) ve
    ortalama sulanır. Gezi başına tek bir en derin nokta alınır.
    """

    # Tavan türetmesinin SINAVI. PyBullet POSITION_CONTROL'de uygulanan
    # torku maxForce'a kırpar; tavan doğru türetildiyse hiçbir örnek onu
    # aşamaz. Aşarsa türetme (URDF effort x kuvvet_pay_orani) sürücünün
    # fiilen uyguladığından ayrışmış demektir ve doyum oranı sessizce yanlış
    # çıkardı — bu yüzden ölçüm durur, uyarıyla geçilmez.
    _TAVAN_TOLERANSI = 1.001

    def __init__(
        self,
        hedef_z_m: float,
        tavanlar_nm: Sequence[float],
        doyum_esigi: float,
        birlesme_yaricapi_m: float = 0.0,
    ):
        self._hedef_z_m = float(hedef_z_m)
        self._tavanlar_nm = list(tavanlar_nm)
        self._doyum_sinirlari_nm = [tavan * doyum_esigi for tavan in tavanlar_nm]
        self._birlesme_yaricapi_m = float(birlesme_yaricapi_m)

        self.ornek = 0
        self.doyum_ornegi = [0] * len(tavanlar_nm)
        self.en_buyuk_tork_nm = [0.0] * len(tavanlar_nm)
        # Düzlem altındaki her inişin en derin noktası (m, pozitif = girme).
        self.geziler_m: list[float] = []
        self._gezi_en_derin_m: Optional[float] = None
        self._gezi_xy_m: Optional[tuple[float, float]] = None
        self._son_kapanan_xy_m: Optional[tuple[float, float]] = None

    def ornekle(
        self,
        torklar_nm: Sequence[float],
        tcp_z_m: float,
        tcp_xy_m: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        self.ornek += 1
        for sira, tork in enumerate(torklar_nm):
            if tork > self._tavanlar_nm[sira] * self._TAVAN_TOLERANSI:
                raise SurucuHatasi(
                    f"uygulanan tork turetilen tavani asti (eklem {sira}): "
                    f"{tork:.4f} > {self._tavanlar_nm[sira]:.4f} Nm"
                )
            if tork >= self._doyum_sinirlari_nm[sira]:
                self.doyum_ornegi[sira] += 1
            if tork > self.en_buyuk_tork_nm[sira]:
                self.en_buyuk_tork_nm[sira] = tork

        girme_m = self._hedef_z_m - tcp_z_m
        if girme_m > 0.0:
            if self._gezi_en_derin_m is None or girme_m > self._gezi_en_derin_m:
                self._gezi_en_derin_m = girme_m
                self._gezi_xy_m = tcp_xy_m
        elif self._gezi_en_derin_m is not None:
            self._geziyi_kapat()

    def _geziyi_kapat(self) -> None:
        """AYNI HEDEFTEKİ ardışık dalışlar TEK iniş sayılır.

        Ölçüldü: kol hedefe dalıp düzlemin üstüne çıkıyor ve oturmadan önce
        bir kez daha dalabiliyor. Ham gruplama bunu iki iniş sayıyordu
        (20 turda 77 gezi / 60 iniş) ve her fazladan küçük gezi ortalamayı
        aşağı çekiyordu — yani ölçüm, ölçtüğü şeyi olduğundan iyi
        gösteriyordu.

        Birleştirme ölçütü bir ZAMAN SABİTİ DEĞİL, fiziksel bir uzunluktur:
        varış konum toleransı (`hareket.konum_tolerans_m`). İki dalışın yatay
        yeri o toleransın içindeyse kol AYNI komutlanan noktadadır, yani aynı
        iniştir. Ayrı deliklere ait dalışlar delik aralığı kadar uzaktır ve
        hiçbir zaman birleşmez.
        """
        derinlik_m = self._gezi_en_derin_m
        xy_m = self._gezi_xy_m
        self._gezi_en_derin_m = None
        self._gezi_xy_m = None
        if derinlik_m is None:
            return

        ayni_hedef = (
            self.geziler_m
            and xy_m is not None
            and self._son_kapanan_xy_m is not None
            and self._yatay_uzaklik_m(xy_m, self._son_kapanan_xy_m)
            <= self._birlesme_yaricapi_m
        )
        if ayni_hedef:
            self.geziler_m[-1] = max(self.geziler_m[-1], derinlik_m)
        else:
            self.geziler_m.append(derinlik_m)
        self._son_kapanan_xy_m = xy_m

    @staticmethod
    def _yatay_uzaklik_m(sol: tuple[float, float], sag: tuple[float, float]) -> float:
        return ((sol[0] - sag[0]) ** 2 + (sol[1] - sag[1]) ** 2) ** 0.5

    def kapat(self) -> None:
        """Koşu bittiğinde açık kalan geziyi kaydeder (son iniş)."""
        if self._gezi_en_derin_m is not None:
            self._geziyi_kapat()

    def doyum_orani(self, sira: int) -> Optional[float]:
        return self.doyum_ornegi[sira] / self.ornek if self.ornek else None


class TorkOrneklenenKol(OrneklenenKol):
    """OrneklenenKol'un tork kardeşi — aynı noktada, aynı anda örnekler.

    Alt sınıf olmasının sebebi örnekleme NOKTASININ aynı olması: `bitti_mi()`
    hareket döngüsünün içinde her sim adımında tam bir kez çağrılır
    (yetenek/hareket.py). Sürücünün geri kalanını aynen aktarma işi de bir
    kez yazılmış durumda. Değişen yalnız NE okunduğudur: geometri yerine
    uygulanan motor torku ve TCP'nin yüksekliği.
    """

    def bitti_mi(self) -> bool:
        bitti = self._kol.bitti_mi()
        torklar_nm, flans_dunyada = self._okuyucu.tork_ve_durus()
        alet_dunyada = cerceveler.carp(flans_dunyada, self._alet_ofseti_flansta)
        konum_m = alet_dunyada.konum_m
        self._olcum.ornekle(torklar_nm, konum_m[2], (konum_m[0], konum_m[1]))
        return bitti


def hedef_yuksekligi_m(
    hucre_cfg: dict[str, Any], parca_cfg: dict[str, Any], senaryo_cfg: dict[str, Any]
) -> float:
    """Komutlanan iniş düzleminin dünya z'si — aşmanın ölçüldüğü sıfır noktası.

    Plaka çalışma yüzeyinin üstünde durur; delik ağzı plakanın ÜST yüzeyidir
    (PROJE.md §3: dedektör pozu ağız düzleminde raporlar). İniş derinliği
    tarifte 0.0 olduğu için düzlem tam olarak o yüzeydir — bulunan her girme
    kolun KOMUTUNU AŞMASIDIR, komutun kendisi değil.

    Türetilen sayı koşu sonunda gerçek hedeflere karşı SINANIR
    (`_hedefi_dogrula`); ayrışırsa ölçüm durur.
    """
    yuzey_m = float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))
    kalinlik_m = float(ayarlar.al(parca_cfg, "parca.govde.boyut_m")[2])
    dokun_cfg = _dokun_ayari(senaryo_cfg)
    inis_derinligi_m = float(ayarlar.al(dokun_cfg, "inis_derinligi_m"))
    return yuzey_m + kalinlik_m - inis_derinligi_m


def _dokun_ayari(senaryo_cfg: dict[str, Any]) -> dict[str, Any]:
    """Tarifteki `dokun` adımının ayarı — app/tork_olcum.py ile aynı arama."""
    for adim in ayarlar.al(senaryo_cfg, "senaryo.adimlar"):
        her_hedefte = ayarlar.varsa(adim, "her_hedefte")
        if her_hedefte and str(ayarlar.al(her_hedefte, "yetenek")) == "dokun":
            return her_hedefte
    raise SurucuHatasi("tarifte 'dokun' adimi yok; asma olculemez")


def _hedefi_dogrula(dokunuslar: Sequence[Any], hedef_z_m: float, tolerans_m: float) -> None:
    """Ayardan türetilen düzlem, kola FİİLEN verilen hedeflerle aynı mı.

    Ayrışırsa aşma sessizce yanlış bir sıfır noktasına göre ölçülürdü ve sayı
    "ölçülmüş" görünmesine rağmen anlamsız olurdu.
    """
    for dokunus in dokunuslar:
        if dokunus.hedef_poz_dunyada is None:
            continue
        fark_m = abs(dokunus.hedef_poz_dunyada.konum_m[2] - hedef_z_m)
        if fark_m > tolerans_m:
            raise SurucuHatasi(
                "turetilen inis duzlemi komutlanan hedefle uyusmuyor: "
                f"fark {fark_m * 1000.0:.3f} mm > {tolerans_m * 1000.0:.3f} mm"
            )


def _oranlari_ayristir(metin: str) -> tuple[str, dict[str, float]]:
    """"16" -> bütün eklemler 16:1 · "j2=16,j3=12" -> yalnız adı geçenler.

    "ayardan" config'dekini kullanır. Etiket ham metnin kendisidir: raporu
    okuyan kişi hangi oranın ölçüldüğünü tahmin etmemeli.
    """
    ham = metin.strip()
    if ham in ("", "ayardan"):
        return ("ayardan", {})
    if "=" not in ham:
        oran = float(ham)
        return (f"hepsi-{ham}", {ad: oran for ad in ("j1", "j2", "j3", "j4", "j5", "j6")})
    oranlar: dict[str, float] = {}
    for parca in ham.split(","):
        eklem, deger = (p.strip() for p in parca.split("=", 1))
        oranlar[eklem] = float(deger)
    return (ham.replace(",", "_").replace("=", "-"), oranlar)


def _oranli_urdf_yaz(oranlar: dict[str, float], etiket: str, klasor: Path) -> str:
    """Verilen redüksiyonla geçici URDF üretir — depodaki dosyaya DOKUNMAZ.

    Oran, URDF'in KENDİ üreticisinden geçer (kinematics/urdf_uret): tork ve
    hız orada tek bir formülden türetiliyor, yani bu araç ikinci bir tahrik
    modeli taşımıyor. Aksi hâlde araç ile üretici ayrışabilir ve süpürme,
    inşa edilmeyecek bir kolu ölçerdi.
    """
    cfg = ayarlar.yukle("kol_tasarimi.yaml")
    if oranlar:
        cfg["tasarim"]["tahrik"]["reduksiyon"].update(oranlar)
    yol = klasor / f"kol_oran_{etiket}.urdf"
    yol.write_text(urdf_uret.uret(cfg), encoding="utf-8")
    return str(yol)


def bir_payi_kos(
    kuvvet_pay_orani: float,
    secenekler: argparse.Namespace,
    oran_etiketi: str = "ayardan",
    urdf_yolu: Optional[str] = None,
) -> dict[str, Any]:
    """Tek bir `kuvvet_pay_orani` değeriyle koşar ve üç sayıyı döndürür.

    SAHNE HER DEĞER İÇİN YENİDEN KURULUR. Zorunlu: eklem kuvvet tavanları
    bağlanma anında bir kez okunuyor (sim/pybullet_driver.py, `_limitleri_oku`),
    yani payı koşu ortasında değiştirmek hiçbir şeyi değiştirmezdi. Yeniden
    kurmanın yan faydası var: parça yerleştirme üreteci de tarif dosyasındaki
    tohumdan yeniden kuruluyor (sim/sahne.py), yani her pay AYNI yerleşim
    dizisini görüyor ve sayılar karşılaştırılabilir kalıyor.
    """
    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    senaryo_cfg = ayarlar.yukle(secenekler.senaryo)

    # Ayar DOSYASI değil, yüklenmiş sözlük ezilir — koşu bittiğinde depoda
    # değişmiş bir dosya kalmaz (app/carpisma_olcum.py'deki `--ayar` ilkesi).
    robot_cfg["limitler"]["kuvvet_pay_orani"] = float(kuvvet_pay_orani)
    if urdf_yolu is not None:
        # Mutlak yol: sim/pybullet_driver._urdf_yolunu_coz DEPO_KOKU ile
        # birleştiriyor ve mutlak yol birleştirmeyi kendiliğinden yutuyor.
        robot_cfg["robot"]["urdf"]["yol"] = urdf_yolu
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    parca_cfg = ayarlar.yukle(
        secenekler.parca or ayarlar.al(senaryo_cfg, "senaryo.parca")
    )
    hedef_z_m = hedef_yuksekligi_m(hucre_cfg, parca_cfg, senaryo_cfg)

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is None:
        kamera.kes()
        kol.kes()
        raise SurucuHatasi("gercek hucrede bu olcum yapilamaz: parca sahnesi yok")

    okuyucu = TorkOkuyucu(
        kol.istemci(),
        str(ayarlar.al(robot_cfg, "robot.ad")),
        str(ayarlar.al(robot_cfg, "robot.uc_link_adi")),
        float(kuvvet_pay_orani),
    )
    olcum = DoyumOlcumu(
        hedef_z_m,
        okuyucu.kuvvet_tavanlari_nm,
        secenekler.doyum_esigi,
        # Aynı hedefteki ardışık dalışları birleştirme yarıçapı: kolun varış
        # konum toleransı. Ayrı deliklere ait dalışlar bundan çok daha uzaktır.
        float(ayarlar.al(robot_cfg, "hareket.konum_tolerans_m")),
    )

    hucre = Hucre(
        kol=TorkOrneklenenKol(kol, olcum, okuyucu, fabrika.alet_ofseti(hucre_cfg)),
        kamera=kamera,
        dedektor=fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg),
        model=parca_modeli.yukle(parca_cfg),
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
    )

    dokunuslar: list[Any] = []
    turlar: list[Any] = []
    try:
        for _ in range(secenekler.tur):
            parca_sahnesi.yerlestir()
            tur = cevrim.bir_tur_kos(hucre, senaryo_cfg)
            turlar.append(tur)
            for kayit in tur.dolasmalar:
                dokunuslar.extend(kayit.dolasma.dokunuslar)
    finally:
        olcum.kapat()
        kamera.kes()
        kol.kes()

    _hedefi_dogrula(dokunuslar, hedef_z_m, secenekler.hedef_toleransi_m)
    return _rapor(
        kuvvet_pay_orani, okuyucu, olcum, dokunuslar, secenekler.izlenen_eklem,
        oran_etiketi, turlar,
    )


def _rapor(
    kuvvet_pay_orani: float,
    okuyucu: TorkOkuyucu,
    olcum: DoyumOlcumu,
    dokunuslar: Sequence[Any],
    izlenen_eklem: str,
    oran_etiketi: str = "ayardan",
    turlar: Sequence[Any] = (),
) -> dict[str, Any]:
    """Bir payın üç sayısı — mekanizma, geçici bedel, oturmuş bedel.

    AŞMA, HİÇ İNİŞ TAMAMLANMADIYSA RAPORLANMAZ ve bu bir titizlik değil,
    ölçülerek bulunmuş bir tuzaktır. Tavan çok düşükken (pay 0.40, yani
    1.0 Nm) kol kendi ağırlığını tutamıyor: tarama pozuna gidemiyor, hedef
    üretilmiyor, hiçbir iniş olmuyor — ama ÇÖKEN kol düzlemin altına
    geçtiği için örnekleyici bunu bir "gezi" olarak görüyor ve 12.46 mm'lik
    bir aşma raporluyordu. O sayı bir bastırma değil, kolun düşmesidir;
    aşma sütununa yazılırsa torkun etkisi olduğundan büyük görünür.

    §3'teki ESKİ tablonun `0.40 -> 25.703 mm` satırı aynı sınıftandır ve o
    tabloda böyle bir uyarı yoktur.
    """
    sira = okuyucu.eklem_adlari.index(izlenen_eklem)
    basarililar = [d for d in dokunuslar if d.basarili]
    # İşaret KORUNUR (yetenek/sonuclar.py): negatif = bastırıyor. Mutlak
    # değer alınsaydı bastırma ile hedefe hiç değmemek aynı sayıya düşerdi.
    oturmus_mm = [d.dikey_sapma_m * 1000.0 for d in basarililar]
    geziler_mm = [gezi * 1000.0 for gezi in olcum.geziler_m]
    olculebilir = bool(basarililar)

    # HIZIN BEDELİ AYNI SATIRDA DURUYOR. Redüksiyonla alınan her Nm, aynı
    # oranda rad/s ödemesidir; tavanı yazıp hızı yazmamak, torku bedava
    # göstermek olurdu — §5'in 2026-09-07'de düzeltilen hatası tam buydu.
    tamamlanan = [t for t in turlar if t.tamamlandi]
    rapor = {
        "reduksiyon": oran_etiketi,
        "kuvvet_pay_orani": round(kuvvet_pay_orani, 3),
        f"{izlenen_eklem}_tavani_nm": round(okuyucu.kuvvet_tavanlari_nm[sira], 4),
        f"{izlenen_eklem}_hizi_rad_s": round(okuyucu.hiz_tavanlari_rad_s[sira], 4),
        "tur": len(turlar),
        "tamamlanan_tur": len(tamamlanan),
        "basarisiz_tarama": sum(1 for t in turlar if t.basarisiz_tarama is not None),
        "tur_suresi_s": (
            round(statistics.mean([t.tur_suresi_s for t in tamamlanan]), 2)
            if tamamlanan else None
        ),
        f"{izlenen_eklem}_en_buyuk_tork_nm": round(olcum.en_buyuk_tork_nm[sira], 4),
        f"{izlenen_eklem}_doyum_ornegi": olcum.doyum_ornegi[sira],
        f"{izlenen_eklem}_doyum_orani": _yuvarla_tek(olcum.doyum_orani(sira)),
        "ornek": olcum.ornek,
        "inis": len(dokunuslar),
        "basarili_inis": len(basarililar),
        "basarisiz_inis": len(dokunuslar) - len(basarililar),
        # --- geçici aşma: düzlem altı gezilerin en derin noktaları ---
        "gezi_sayisi": len(geziler_mm) if olculebilir else None,
        "asma_ortalama_mm": _yuvarla(geziler_mm, statistics.mean) if olculebilir else None,
        "asma_en_derin_mm": _yuvarla(geziler_mm, max) if olculebilir else None,
        # --- oturmuş sapma: iniş bittiğinde okunan (işaretli) ---
        "oturmus_ortalama_mm": _yuvarla(oturmus_mm, statistics.mean),
        "oturmus_en_derin_mm": _yuvarla(oturmus_mm, min),
        # "yalnız J2 doyuyor" iddiası her koşuda yeniden yazılır, varsayılmaz.
        "doyum_tum_eklemler": _bagimli_eklemler(okuyucu, olcum),
    }
    if not olculebilir:
        rapor["olculemedi"] = "hicbir_inis_tamamlanmadi"
    elif len(geziler_mm) != len(basarililar):
        # Her başarılı iniş tam bir gezi üretmeli. Ayrışma, gruplamanın
        # ya da yörüngenin beklenmedik olduğunu söyler; sayı yine yazılır
        # ama işaretlenir — sessizce ortalamaya karışmaz.
        rapor["gezi_inis_uyusmazligi"] = len(geziler_mm) - len(basarililar)
    return rapor


def _bagimli_eklemler(okuyucu: TorkOkuyucu, olcum: DoyumOlcumu) -> dict[str, float]:
    """Doyan BAŞKA eklem var mı — "yalnız J2 doyuyor" iddiasının sınavı.

    §3 bunu 2026-09-06'da ölçmüştü ("J3 en fazla %74, J4 %7, J1 ve J5 sıfır").
    Düzeltmeden sonra hâlâ öyle mi, varsayılmaz: her koşuda yeniden yazılır.
    """
    return {
        ad: round(olcum.doyum_orani(sira) or 0.0, 4)
        for sira, ad in enumerate(okuyucu.eklem_adlari)
    }


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)
    loglama.kur(ayarlar.al(ayarlar.yukle("cell.yaml"), "log"))

    loglama.olay(
        _kayitci, "tork_supurmesi_basladi",
        pay=list(secenekler.pay), oran=list(secenekler.oran), tur=secenekler.tur,
        izlenen_eklem=secenekler.izlenen_eklem,
    )

    raporlar: list[dict[str, Any]] = []
    oranlar = [_oranlari_ayristir(o) for o in secenekler.oran]
    with tempfile.TemporaryDirectory(prefix="tork_dinamik_") as gecici:
        klasor = Path(gecici)
        for pay, (oran_etiketi, oran) in itertools.product(secenekler.pay, oranlar):
            urdf_yolu = _oranli_urdf_yaz(oran, oran_etiketi, klasor) if oran else None
            try:
                rapor = bir_payi_kos(pay, secenekler, oran_etiketi, urdf_yolu)
            except SurucuHatasi as hatasi:
                loglama.hata(
                    _kayitci, "pay_olculemedi",
                    kuvvet_pay_orani=pay, reduksiyon=oran_etiketi,
                    sebep=type(hatasi).__name__, mesaj=str(hatasi),
                )
                return 1
            raporlar.append(rapor)
            loglama.olay(_kayitci, "pay_olculdu", **rapor)

    _dizi_raporu(raporlar, secenekler.izlenen_eklem)
    return 0


def _dizi_raporu(raporlar: Sequence[dict[str, Any]], izlenen_eklem: str) -> None:
    """Süpürmenin kendisi — dizin nerede olduğu ancak yan yana görülür.

    "Diz" diye tek bir eşik ilan EDİLMEZ: doyumun sıfırlandığı ve aşmanın
    doyduğu pay yazılır, yorumu §5'e insan yazar. Araç ölçer, karar vermez.
    """
    doyumsuz = [r for r in raporlar if r[f"{izlenen_eklem}_doyum_ornegi"] == 0]
    loglama.olay(
        _kayitci, "supurme_bitti",
        olculen_pay=len(raporlar),
        ilk_doyumsuz_pay=doyumsuz[0]["kuvvet_pay_orani"] if doyumsuz else None,
        ilk_doyumsuz_tavan_nm=(
            doyumsuz[0][f"{izlenen_eklem}_tavani_nm"] if doyumsuz else None
        ),
        asma_en_kucuk_mm=min(
            (r["asma_en_derin_mm"] for r in raporlar if r["asma_en_derin_mm"] is not None),
            default=None,
        ),
    )


def _yuvarla(degerler: Sequence[float], islev, basamak: int = 4):
    """Boş listede None — "ölçülmedi" ile "sıfır çıktı" karışmasın."""
    return round(islev(degerler), basamak) if degerler else None


def _yuvarla_tek(deger: Optional[float], basamak: int = 4):
    return round(deger, basamak) if deger is not None else None


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="J2 doyumu ve bastirma — §5'in tork alt sinirinin olcum araci"
    )
    ayristirici.add_argument(
        "--pay", type=float, action="append",
        help="taranacak kuvvet_pay_orani; birden cok kez verilebilir "
             f"(varsayilan: {' '.join(str(p) for p in _VARSAYILAN_PAYLAR)})",
    )
    ayristirici.add_argument(
        "--oran", action="append",
        help="taranacak REDUKSIYON: '16' (butun eklemler) ya da 'j2=16,j3=12'; "
             "birden cok kez verilebilir. 'ayardan' config'dekini kullanir "
             "(varsayilan). --pay'den farki fizikseldir: oran torku VE hizi "
             "birlikte degistirir, --pay yalniz torku",
    )
    ayristirici.add_argument(
        "--tur", type=int, default=5, help="her pay/oran icin kac tur kosulacak",
    )
    ayristirici.add_argument(
        "--senaryo", default="senaryo/delik_dolasma.yaml", help="senaryo tarif dosyasi",
    )
    ayristirici.add_argument("--parca", help="parca tarifini buradan al")
    ayristirici.add_argument(
        "--izlenen-eklem", default="j2", dest="izlenen_eklem",
        help="doyumu raporlanan eklem (URDF'teki ad)",
    )
    ayristirici.add_argument(
        "--doyum-esigi", type=float, default=0.999, dest="doyum_esigi",
        help="uygulanan tork tavanin bu katini gecerse doyum sayilir",
    )
    ayristirici.add_argument(
        "--hedef-toleransi-m", type=float, default=0.001, dest="hedef_toleransi_m",
        help="ayardan turetilen inis duzleminin komutlanan hedeften "
             "ayrilabilecegi azami fark",
    )
    secenekler = ayristirici.parse_args(argv)
    if not secenekler.oran:
        secenekler.oran = ["ayardan"]
    if not secenekler.pay:
        secenekler.pay = list(_VARSAYILAN_PAYLAR)
    return secenekler


if __name__ == "__main__":
    sys.exit(main())
