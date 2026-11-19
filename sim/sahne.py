"""Simülasyon sahnesine parça yerleştirme.

Sürücü bu modülü tanımaz. PROJE.md §4'ün yasak kalıplarından biri "robot
kodunun parçayı tanıması"dır: PyBulletDriver hangi ürünün işlendiğini bilmez,
yalnız hücre mobilyasını (zemin, masa) kurar. Parça buraya aittir.

Modül iki iş yapar:
  1. config/parts/*.yaml tarifinden gövdeyi prosedürel üretir
  2. parçayı rastgele bir poza koyar ve **gerçek** delik konumlarını bildirir

İkinci madde ölçümün temelidir: dedektörün bulduğu delik ile buradan dönen
gerçek delik arasındaki fark, PROJE.md §3'teki birincil başarı ölçütüdür.
Bu değerler yalnızca test ve ölçüm içindir — dedektör bunlara bakmaz.
"""

from __future__ import annotations

import logging
import random
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np
import pybullet as pb
from pybullet_utils import bullet_client

from common import ayarlar, kalibrasyon
from common import log as loglama
from common import parca_modeli as parca_modeli_modulu
from common.parca_modeli import DelikModeli, ParcaModeli
from driver.base import Poz, SurucuHatasi
from kinematics import cerceveler

_kayitci = logging.getLogger(__name__)

DURUM_BOS = "bos"
DURUM_DOLU = "dolu"


@dataclass(frozen=True)
class Delik:
    """Bir deliğin gerçek (ground truth) tanımı.

    merkez_pozu_dunyada: delik ağzının merkezi, plaka üst yüzeyinde. Uç bu
        noktanın üstüne inecek; sapma buna göre ölçülür.
    merkez_pozu_parcada: aynı nokta, parça çerçevesinde. Parça nereye konursa
        konsun değişmez — dedektörün bulması gereken plaka pozuyla birleşince
        dünya koordinatını verir.
    tip: vida | pim | gecis. Modelden gelir. Dedektör bunu ÜRETEMEZ (optik
        olarak aynı görünürler); eşleştirmeyle atanır. Burada gerçek değer
        olarak durur ki kimlik atamanın doğruluğu ölçülebilsin.
    durum: bos | dolu
    satir/sutun: ızgaradan gelen delikler için doludur, ek delikler için None.
    """

    ad: str
    satir: Optional[int]
    sutun: Optional[int]
    merkez_pozu_dunyada: Poz
    merkez_pozu_parcada: Poz
    cap_m: float
    tip: str
    durum: str


KUSUR_ACILMAMIS = "acilmamis"
KUSUR_KAYMIS = "kaymis"  # değer: parça x ekseninde metre cinsinden kayma
KUSUR_BUYUK = "buyuk"  # değer: yarıçap çarpanı


def _kusurlari_oku(
    kayitlar: Sequence[dict[str, Any]],
) -> dict[tuple[int, int], tuple[str, float]]:
    """[{satir_sutun: [r, c], tur: ..., deger: ...}] -> {(r, c): (tur, deger)}."""
    sonuc: dict[tuple[int, int], tuple[str, float]] = {}
    for kayit in kayitlar:
        tur = str(kayit["tur"])
        if tur not in (KUSUR_ACILMAMIS, KUSUR_KAYMIS, KUSUR_BUYUK):
            raise ValueError(f"bilinmeyen kusur turu: {tur}")
        satir, sutun = kayit["satir_sutun"]
        sonuc[(int(satir), int(sutun))] = (tur, float(kayit.get("deger", 0.0)))
    return sonuc


class ParcaSahnesi:
    """Simülasyona parça koyar ve gerçek konumlarını bildirir."""

    def __init__(
        self,
        parca_cfg: dict[str, Any],
        hucre_cfg: dict[str, Any],
        istemci: bullet_client.BulletClient,
    ) -> None:
        # İki ayrı ayar okunur ve karıştırılmaz:
        #   parca_cfg  parçanın fiziksel gerçeği + simulasyon.* çizim bölümü
        #   hucre_cfg  çalışma yüzeyinin yüksekliği (parçanın değil hücrenin
        #              bilgisi; aynı plaka başka masaya konabilir)
        self._cfg = parca_cfg
        self._hucre_cfg = hucre_cfg
        self._istemci = istemci
        # Model tek yerden okunur (common/parca_modeli.py); eşleştirici ve
        # görev katmanı da aynı modeli görür. Sahne onun üzerine yalnız
        # sim'e özgü gerçek değerleri (durum, dünya pozu) ekler.
        self._model = parca_modeli_modulu.yukle(parca_cfg)
        self._dolu_kume = {
            (int(satir), int(sutun))
            for satir, sutun in ayarlar.varsa(
                parca_cfg, "simulasyon.delikler.dolu_olanlar", []
            )
        }
        # Kasıtlı kusurlar: kalite kontrolün yakalaması gereken test verisi.
        # `dolu_olanlar` gibi yalnız simülasyona aittir; gerçek hücrede
        # kusuru parça getirir, biz çizmeyiz.
        self._kusurlar = _kusurlari_oku(
            ayarlar.varsa(parca_cfg, "simulasyon.kusurlar", []) or []
        )
        self._govde_kimligi: Optional[int] = None
        self._parca_pozu_dunyada: Optional[Poz] = None
        self._delikler: list[Delik] = []

        # Üreteç bir kez kurulur. Her yerlestir() çağrısında yeniden tohumlansaydı
        # parça her seferinde aynı yere konardı ve arka arkaya yüz tur çeviren
        # ölçüm tek bir yerleşimi yüz kez ölçmüş olurdu. Tohum burada verildiği
        # için tekrarlanabilirlik korunur: aynı tohum aynı **diziyi** üretir.
        self._secici = random.Random(
            ayarlar.varsa(parca_cfg, "simulasyon.yerlesim.tohum")
        )

    # --- sim ayarları -----------------------------------------------------

    def _sim_ayari(self, yol: str):
        """Tarifin simulasyon.* alanı; yoksa hücrenin varsayılanı.

        ÖĞRETİLEN TARİFTE BU BÖLÜM YOKTUR ve olmaması doğrudur: öğretme
        gerçek bir parçayı ölçer, sahne süslemesi üretmez (vision/ogretme.py).
        Operatör kumpasla renk ya da kütle ölçemez.

        Ama zorunlu okunduğu sürece öğretilen tarif sahnenin parçası
        YAPILAMIYORDU: altı alanın altısı da AyarHatasi veriyordu ve
        operatörün YAML'ı elle düzenlemesi gerekiyordu — §2 madde 8'in
        "programcılık bilmeyen operatör" şartıyla açıkça çelişir.

        Varsayılanların HÜCREDE durması kasıtlı: bunlar parçanın değil
        simülatörün bilgisidir. Gezinme zarfı da öyle — kolun nereye
        uzanabildiği hücrenin gerçeğidir, plakanın değil. Sayılar koda
        gömülmez; eksikse cell.yaml'dan AyarHatasi gelir, sessiz varsayılan
        yoktur.
        """
        deger = ayarlar.varsa(self._cfg, f"simulasyon.{yol}")
        if deger is not None:
            return deger
        return ayarlar.al(
            self._hucre_cfg, f"hucre.parca.simulasyon_varsayilanlari.{yol}"
        )

    def kusur_ayarla(
        self,
        dolu_olanlar: Sequence[tuple[int, int]],
        kusurlar: Sequence[dict[str, Any]] = (),
    ) -> None:
        """Bir sonraki `yerlestir()` için hangi deliklerin dolu/kusurlu çizileceği.

        Ölçüm araçları içindir: kusurlu parçayı tarif dosyasını düzenlemeden
        kurar. Gerçek konumlar (`delikler()`) tarifteki yerinde kalır; kusur
        yalnız ÇİZİMİ değiştirir, yani sahne kusuru dedektöre hiç söylemez.
        """
        self._dolu_kume = {(int(r), int(c)) for r, c in dolu_olanlar}
        self._kusurlar = _kusurlari_oku(kusurlar)

    # --- kurulum ----------------------------------------------------------

    def yerlestir(self, poz_dunyada: Optional[Poz] = None) -> Poz:
        """Parçayı sahneye koyar ve dünya çerçevesindeki pozunu döndürür.

        Poz verilmezse ayar dosyasındaki aralıklardan rastgele seçilir —
        parçanın masaya elle, her seferinde farklı konması budur.
        Yeniden çağrılırsa önceki gövde kaldırılır.
        """
        self.kaldir()

        self._parca_pozu_dunyada = poz_dunyada or self._rastgele_poz()
        self._govde_kimligi = self._govdeyi_uret(self._parca_pozu_dunyada)
        self._delikler = self._delikleri_uret(self._parca_pozu_dunyada)

        loglama.olay(
            _kayitci,
            "parca_yerlesti",
            ad=ayarlar.al(self._cfg, "parca.ad"),
            konum_m=self._parca_pozu_dunyada.konum_m,
            delik_sayisi=len(self._delikler),
            bos_delik=len(self.bos_delikler()),
        )
        return self._parca_pozu_dunyada

    def kaldir(self) -> None:
        """Parçayı sahneden çıkarır. Konmamışsa hata değildir."""
        if self._govde_kimligi is not None:
            self._istemci.removeBody(self._govde_kimligi)
            self._govde_kimligi = None
        self._parca_pozu_dunyada = None
        self._delikler = []

    # --- gerçek değerler (ölçüm için) -------------------------------------

    def parca_pozu_dunyada(self) -> Poz:
        """Parçanın gerçek pozu. Dedektörün bulduğu pozla karşılaştırılır."""
        if self._parca_pozu_dunyada is None:
            raise SurucuHatasi("parca henuz yerlestirilmedi")
        return self._parca_pozu_dunyada

    def model(self) -> ParcaModeli:
        """Parçanın tarifi — eşleştiricinin oturtacağı model.

        Bu gerçek değer DEĞİLDİR: üretimde de bilinen bilgidir (tarif
        dosyasından gelir), o yüzden dedektör hattına verilmesi meşrudur.
        Gerçek değerler delikler() ve parca_pozu_dunyada()'dır.
        """
        return self._model

    def delikler(self) -> tuple[Delik, ...]:
        """Bütün deliklerin gerçek tanımı."""
        return tuple(self._delikler)

    def bos_delikler(self) -> tuple[Delik, ...]:
        """Kolun gitmesi beklenen delikler."""
        return tuple(delik for delik in self._delikler if delik.durum == DURUM_BOS)

    # --- üretim -----------------------------------------------------------

    def _rastgele_poz(self) -> Poz:
        """Ayardaki aralıklardan bir yerleşim seçer.

        Ardışık çağrılar farklı yerleşimler üretir; tohum sabitse üretilen
        dizi tekrarlanabilirdir. Plaka yüzeyin üstüne oturur, z kalınlıktan
        türetilir — ayarda ikinci kez yazılmaz.
        """
        secici = self._secici

        x_min, x_max = self._sim_ayari("yerlesim.rastgele.x_araligi_m")
        y_min, y_max = self._sim_ayari("yerlesim.rastgele.y_araligi_m")
        # Yaw aralığı yerleşimin değil PARÇANIN bilgisidir (besleme yönü) ve
        # eşleştirici de aynı aralığı öncel olarak kullanır. Aynı sayı iki
        # yerde durursa biri güncellenip diğeri unutulur, ölçüm sessizce
        # anlamsızlaşır.
        yaw_min, yaw_max = ayarlar.al(self._cfg, "parca.yonelim_onceli.yaw_araligi_rad")

        return Poz.rpy_den(
            [
                secici.uniform(float(x_min), float(x_max)),
                secici.uniform(float(y_min), float(y_max)),
                self._merkez_yuksekligi_m(),
            ],
            [0.0, 0.0, secici.uniform(float(yaw_min), float(yaw_max))],
        )

    def _govdeyi_uret(self, poz_dunyada: Poz) -> int:
        yari_boyut = [olcu / 2.0 for olcu in ayarlar.al(self._cfg, "parca.govde.boyut_m")]
        carpisma = self._istemci.createCollisionShape(pb.GEOM_BOX, halfExtents=yari_boyut)
        gorsel = self._istemci.createVisualShape(
            pb.GEOM_BOX,
            halfExtents=yari_boyut,
            rgbaColor=self._sim_ayari("govde.renk_rgba"),
        )

        # Delikler ve vida başları gövdenin çocuk şekilleridir; tek gövde
        # olarak yerleştirilince parça hareket ettiğinde birlikte hareket eder.
        cocuk_gorseller, cocuk_konumlar = self._delik_gorselleri()

        return self._istemci.createMultiBody(
            baseMass=float(self._sim_ayari("govde.kutle_kg")),
            baseCollisionShapeIndex=carpisma,
            baseVisualShapeIndex=gorsel,
            basePosition=poz_dunyada.konum_m,
            baseOrientation=poz_dunyada.yonelim_quat,
            linkMasses=[0.0] * len(cocuk_gorseller),
            linkCollisionShapeIndices=[-1] * len(cocuk_gorseller),
            linkVisualShapeIndices=cocuk_gorseller,
            linkPositions=cocuk_konumlar,
            linkOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(cocuk_gorseller),
            linkInertialFramePositions=[(0.0, 0.0, 0.0)] * len(cocuk_gorseller),
            linkInertialFrameOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(cocuk_gorseller),
            linkParentIndices=[0] * len(cocuk_gorseller),
            linkJointTypes=[pb.JOINT_FIXED] * len(cocuk_gorseller),
            linkJointAxis=[(0.0, 0.0, 0.0)] * len(cocuk_gorseller),
        )

    def _delik_gorselleri(self) -> tuple[list[int], list[tuple[float, float, float]]]:
        """Her delik için görsel şekil ve parça çerçevesindeki yerini üretir.

        Boş delik: yüzeye gömülü koyu silindir (delik ağzı gibi görünür).
        Dolu delik: yüzeyden çıkan açık renkli silindir (vida başı).

        DİKKAT: pim deliği ile vida deliği AYNI çizilir. Bu kasıtlıdır —
        gerçekte de optik olarak ayırt edilemezler; ayrımı yapan şey görüntü
        değil parça modelidir. Sahne ikisini farklı renkte çizseydi dedektöre
        gerçek hayatta olmayan bir ipucu vermiş olurduk ve kimlik atamayı
        test etmek yerine kandırırdık.
        """
        derinlik = float(ayarlar.al(self._cfg, "parca.delikler.derinlik_m"))
        cikinti = float(ayarlar.al(self._cfg, "parca.delikler.dolu_cikinti_m"))
        bos_renk = self._sim_ayari("delikler.renk_rgba")
        dolu_renk = self._sim_ayari("delikler.dolu_renk_rgba")
        ust_yuzey_z = self._govde_kalinligi_m() / 2.0

        gorseller: list[int] = []
        konumlar: list[tuple[float, float, float]] = []
        for tarif in self._model.delikler:
            dolu = self._durum(tarif) == DURUM_DOLU
            yukseklik = cikinti if dolu else derinlik
            kusur = self._kusurlar.get((tarif.satir, tarif.sutun))
            yaricap = tarif.cap_m / 2.0
            renk = dolu_renk if dolu else bos_renk
            kayma_x = 0.0
            if kusur is not None:
                tur, deger = kusur
                if tur == KUSUR_ACILMAMIS:
                    # Delik hiç açılmamış. Gövde renginde tam boy silindir
                    # denendi: gölgeleme yüzeyde koyu bir halka bırakıyor ve
                    # dedektör yarım bir delik görüyordu (ölçüldü, 8.3 mm,
                    # 'hatali'). Çocuk şekil listesi hizalı kalmak zorunda
                    # olduğu için şekil duruyor ama binde bir yarıçapta.
                    renk = self._sim_ayari("govde.renk_rgba")
                    dolu = False
                    yukseklik = derinlik
                    yaricap *= 0.001
                elif tur == KUSUR_BUYUK:
                    yaricap *= deger
                elif tur == KUSUR_KAYMIS:
                    kayma_x = deger
            gorseller.append(
                self._istemci.createVisualShape(
                    pb.GEOM_CYLINDER,
                    radius=yaricap,
                    length=yukseklik,
                    rgbaColor=renk,
                )
            )
            # Boş delik yüzeyin altına gömülür, dolu delik üstüne çıkar.
            merkez_z = ust_yuzey_z + (yukseklik / 2.0 if dolu else -yukseklik / 2.0)
            konumlar.append(
                (
                    tarif.merkez_xy_parcada_m[0] + kayma_x,
                    tarif.merkez_xy_parcada_m[1],
                    merkez_z,
                )
            )
        return gorseller, konumlar

    def _delikleri_uret(self, parca_pozu_dunyada: Poz) -> list[Delik]:
        """Deliklerin gerçek konumlarını hesaplar.

        Delik ağzı plakanın üst yüzeyindedir; uç oraya inecek. Yönelim parçanın
        yönelimidir — delik ekseni plaka normaliyle aynıdır.
        """
        ust_yuzey_z = self._govde_kalinligi_m() / 2.0

        delikler: list[Delik] = []
        for tarif in self._model.delikler:
            merkez_pozu_parcada = Poz(
                konum_m=(
                    tarif.merkez_xy_parcada_m[0],
                    tarif.merkez_xy_parcada_m[1],
                    ust_yuzey_z,
                ),
                yonelim_quat=(0.0, 0.0, 0.0, 1.0),
            )
            delikler.append(
                Delik(
                    ad=tarif.ad,
                    satir=tarif.satir,
                    sutun=tarif.sutun,
                    merkez_pozu_dunyada=cerceveler.carp(
                        parca_pozu_dunyada, merkez_pozu_parcada
                    ),
                    merkez_pozu_parcada=merkez_pozu_parcada,
                    cap_m=tarif.cap_m,
                    tip=tarif.tip,
                    durum=self._durum(tarif),
                )
            )
        return delikler

    def _durum(self, delik: DelikModeli) -> str:
        """Deliğin sim'deki gerçek durumu: bos | dolu.

        Durum MODELE AİT DEĞİLDİR ve bilerek orada tutulmaz: gerçek üretimde
        hangi deliğin dolu olduğu önceden bilinmez, görüntüden gelir.
        simulasyon.delikler.dolu_olanlar sahnenin test verisidir — gerçek
        hücrede karşılığı yoktur, tıpkı parçayı ışınlamak gibi. Parça
        tarifinin simulasyon.* bölümünde durmasının sebebi budur.
        """
        if delik.satir is None or delik.sutun is None:
            return DURUM_BOS
        return DURUM_DOLU if (delik.satir, delik.sutun) in self._dolu_kume else DURUM_BOS

    # --- küçük yardımcılar ------------------------------------------------

    def _govde_kalinligi_m(self) -> float:
        return float(ayarlar.al(self._cfg, "parca.govde.boyut_m")[2])

    def _merkez_yuksekligi_m(self) -> float:
        """Plaka merkezinin dünya z'si: çalışma yüzeyi + yarım kalınlık.

        Yüzey yüksekliği HÜCRE ayarından gelir, parça tarifinden değil: aynı
        plaka başka yükseklikteki bir masaya konabilir. Dedektör de ışını
        aynı anahtardan okuduğu düzlemle keser (vision/plaka_dedektoru.py);
        sayı tek yerde durduğu için ikisi ayrışamaz.
        """
        yuzey = float(
            ayarlar.al(self._hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m")
        )
        return yuzey + self._govde_kalinligi_m() / 2.0

    def ust_yuzey_yuksekligi_m(self) -> float:
        """Plakanın üst yüzeyinin dünya z'si.

        Piksel→dünya projeksiyonunda ışının kesileceği düzlem budur
        (vision/projeksiyon.py). Ayardan türetilir, kodda sabit değildir.
        """
        return self._merkez_yuksekligi_m() + self._govde_kalinligi_m() / 2.0


class SatrancTahtasi:
    """Kalibrasyon hedefini simülasyona koyar — yalnız simülasyonda.

    Gerçek hücrede operatör basılı bir tahtayı masaya koyar; orada bu işin
    yazılım karşılığı yoktur. `app/kalibrasyon_ic.py` iki ortamda da aynı
    kodu koşar: kareyi alır, köşeleri bulur, cv2.calibrateCamera'ya verir.
    Değişen tek şey tahtanın nereden geldiğidir.

    Tahta beyaz bir taban ve üstüne oturan koyu karelerden üretilir. Doku
    dosyası kullanılmaz: prosedürel üretim, kare boyutunun ayar dosyasındaki
    METRE değeriyle birebir aynı olmasını garanti eder. Doku kullanılsaydı
    gerçek kare boyutu dokunun ölçeğine bağlı kalırdı ve kalibrasyonun
    referans uzunluğu sessizce yanlış olabilirdi — kalibrasyonda ölçek
    hatası doğrudan mesafe hatasıdır.
    """

    def __init__(
        self,
        kalibrasyon_cfg: dict[str, Any],
        istemci: bullet_client.BulletClient,
    ) -> None:
        self._cfg = kalibrasyon_cfg
        self._istemci = istemci
        self._kimlik: Optional[int] = None

        ic_kose = ayarlar.al(kalibrasyon_cfg, "ic_kose")
        self._ic_kose = (int(ic_kose[0]), int(ic_kose[1]))
        self._kare_m = float(ayarlar.al(kalibrasyon_cfg, "kare_m"))
        # İç köşe sayısı kare sayısının bir eksiğidir: 9x6 iç köşe = 10x7 kare.
        self._kare_sayisi = (self._ic_kose[0] + 1, self._ic_kose[1] + 1)

    # --- arayüz ----------------------------------------------------------

    def ic_kose(self) -> tuple[int, int]:
        """cv2.findChessboardCorners'ın beklediği (sutun, satir) iç köşe sayısı."""
        return self._ic_kose

    def kare_m(self) -> float:
        return self._kare_m

    def nesne_noktalari(self) -> np.ndarray:
        """İç köşelerin tahta çerçevesindeki 3B konumları (z = 0).

        Hesap common/kalibrasyon.py'de: gerçek hücrede tahta NESNESİ yoktur
        (operatör masaya koyar) ve ölçüm araçları aynı sayıları oradan alır.
        İki kopya olsaydı ayrışabilirlerdi ve sonuç metre mertebesinde hata
        olurdu (o dosyadaki açıklama).
        """
        return kalibrasyon.nesne_noktalari(self._cfg)

    def yerlestir(self, poz_dunyada: Poz) -> Poz:
        """Tahtayı sahneye koyar. Yeniden çağrılırsa öncekini kaldırır."""
        self.kaldir()

        gen = self._kare_sayisi[0] * self._kare_m
        yuk = self._kare_sayisi[1] * self._kare_m
        kalinlik = float(ayarlar.al(self._cfg, "taban_kalinligi_m"))

        taban = self._istemci.createVisualShape(
            pb.GEOM_BOX,
            halfExtents=[gen / 2.0, yuk / 2.0, kalinlik / 2.0],
            rgbaColor=ayarlar.al(self._cfg, "acik_renk_rgba"),
        )
        gorseller, konumlar = self._kare_gorselleri(gen, yuk, kalinlik)

        self._kimlik = self._istemci.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=-1,
            baseVisualShapeIndex=taban,
            basePosition=poz_dunyada.konum_m,
            baseOrientation=poz_dunyada.yonelim_quat,
            linkMasses=[0.0] * len(gorseller),
            linkCollisionShapeIndices=[-1] * len(gorseller),
            linkVisualShapeIndices=gorseller,
            linkPositions=konumlar,
            linkOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(gorseller),
            linkInertialFramePositions=[(0.0, 0.0, 0.0)] * len(gorseller),
            linkInertialFrameOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(gorseller),
            linkParentIndices=[0] * len(gorseller),
            linkJointTypes=[pb.JOINT_FIXED] * len(gorseller),
            linkJointAxis=[(0.0, 0.0, 0.0)] * len(gorseller),
        )
        loglama.olay(
            _kayitci,
            "kalibrasyon_hedefi_konuldu",
            ic_kose=list(self._ic_kose),
            kare_m=self._kare_m,
            konum_m=poz_dunyada.konum_m,
        )
        return poz_dunyada

    def kaldir(self) -> None:
        if self._kimlik is not None:
            self._istemci.removeBody(self._kimlik)
            self._kimlik = None

    # --- üretim ----------------------------------------------------------

    def _kare_gorselleri(
        self, gen: float, yuk: float, kalinlik: float
    ) -> tuple[list[int], list[tuple[float, float, float]]]:
        """Koyu kareler tabanın üstüne, satranç düzeninde oturur."""
        koyu_renk = ayarlar.al(self._cfg, "koyu_renk_rgba")
        kabartma = float(ayarlar.al(self._cfg, "kare_kabartmasi_m"))

        gorseller: list[int] = []
        konumlar: list[tuple[float, float, float]] = []
        for sutun in range(self._kare_sayisi[0]):
            for satir in range(self._kare_sayisi[1]):
                if (sutun + satir) % 2 == 0:
                    continue
                gorseller.append(
                    self._istemci.createVisualShape(
                        pb.GEOM_BOX,
                        halfExtents=[
                            self._kare_m / 2.0,
                            self._kare_m / 2.0,
                            kabartma / 2.0,
                        ],
                        rgbaColor=koyu_renk,
                    )
                )
                konumlar.append(
                    (
                        (sutun + 0.5) * self._kare_m - gen / 2.0,
                        (satir + 0.5) * self._kare_m - yuk / 2.0,
                        (kalinlik + kabartma) / 2.0,
                    )
                )
        return gorseller, konumlar
