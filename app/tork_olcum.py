"""J2 yerçekimi torku — §5'in "yük" satırının ölçüm aracı (Faz 10, adım 1c).

NEDEN VAR. §5'teki yük tablosu (0.00 / 0.09 / 0.20 kg) ölçülerek yazıldı ama
**ölçen araç depoya girmedi**. Kamera braketi URDF'e girince o tablonun
yeniden ölçülmesi gerekti ve elde tekrarlanabilir hiçbir şey yoktu. Ölçümün
kendisi kadar, ölçümü tekrarlayabilmek de sonucun parçasıdır.

--- BİLEŞİK YÜK: İKİ KÜTLE, İKİ AYRI MOMENT KOLU ---

Flanşta iki şey var ve **ağırlık merkezleri farklı yerlerde**:

  kamera braketi   URDF'in uzvu (2026-09-06'dan beri). Alet ekseninden 70 mm
                   RADYAL uzakta; moment kolu bilek açısıyla DÖNER.
  tornavida ucu    URDF'te YOK ve bilinçli olarak yok: alet geometrisi robotun
                   tarifinde bulunmaz (config/tools/*.yaml). Ağırlık merkezi
                   alet ekseni boyunca flanştan boy/2 kadar ileridedir.

Braketin katkısını PyBullet'in ters dinamiği kendiliğinden hesaplar. Aletinki
buraya AÇIK bir nokta kütle terimi olarak eklenir:

    tau_j2 = ((r_yuk - r_j2) x m*g) . j2_ekseni

**Bu terim uydurulmuş değil, SINANIYOR** (`--kendini-sina`): braketin torka
katkısı iki bağımsız yoldan hesaplanır — (a) URDF'te kütlesi varken ve
yokken alınan ters dinamik farkı, (b) yukarıdaki analitik formül braketin
kendi pozunda. İkisi tutmuyorsa aletin terimi de yanlıştır ve araç durur.

--- İKİ PYBULLET TUZAĞI (ikisi de ölçülerek bulundu) ---

1. `changeDynamics` ile kütle değiştirmek, YENİDEN YÜKLEME OLMADAN
   `calculateInverseDynamics`e yansımıyor. Bu yüzden her kütle için taze bir
   istemci ve taze bir URDF kurulur.
2. `setGravity` çağrılmazsa yerçekimi torku SIFIR çıkar — ve sıfır, "yük yok"
   diye okunabilecek kadar makul görünür.

--- DURUŞLAR NEREDEN GELİYOR ---

İki küme, ikisi de kolun fiilen gittiği yerler:

  tarama pozları    config/cell.yaml (her turda gidilir)
  iniş/yaklaşma     plakanın yerleşim zarfı taranır, her yerleşimde modelin
                    HEDEF delikleri alınır; uç yönelimi çevrimin kendi
                    kuralıyla hesaplanır (yetenek.hareket.uc_yonelimi) —
                    ikinci bir kopya yazılsaydı ölçüm bir duruşu, çevrim
                    başkasını kullanırdı ve yaw braketin moment kolunu
                    doğrudan döndürdüğü için fark torka geçerdi.

Kuramsal en kötü duruş AYRICA aranır: görev zarfı kolun en zorlandığı yeri
kullanmak zorunda değildir, tahrik seçimi ise ona göre yapılır.

--- IZGARA SIKLIĞI YAKINSAMAYA GÖRE SEÇİLDİ (2026-09-07) ---

En kötü duruş bir IZGARA taramasıyla aranıyor, yani sonuç ızgaranın
sıklığına bağlı: seyrek ızgara en kötü duruşu ıskalayıp torku olduğundan
KÜÇÜK raporlar. Varsayılan 9'du ve yakınsamamıştı — §5'in kayıtlı sayısını
(2.252 Nm, marj 0.888) üretmiyordu:

    izgara  9 -> 2.2432 Nm   marj 0.892   <- eski varsayilan, YAKINSAMAMIS
    izgara 13 -> 2.2534 Nm   marj 0.888   <- secilen
    izgara 17 -> 2.2512 Nm   marj 0.888
    izgara 21 -> 2.2522 Nm   marj 0.888

13'ten sonra sayı 0.002 Nm'lik bir bantta duruyor (arama bir ızgara
MAKSİMUMU olduğu için tek yönlü yakınsamaz, farklı noktalar örneklenir).
Sonuç bir kalite iyileştirmesi değil: aracı, belgenin ondan üretildiğini
söylediği sayıyla yeniden buluşturuyor. Eski varsayılanla koşan biri
2.2432 görür ve §5'e bakıp "bir şey kaymış" derdi — oysa kayan yalnızca
aramanın çözünürlüğüydü.

Koşumu:
    .venv/bin/python app/tork_olcum.py
    .venv/bin/python app/tork_olcum.py --braket-kutlesi-kg 0.04 \\
        --braket-kutlesi-kg 0.08 --braket-kutlesi-kg 0.12
    .venv/bin/python app/tork_olcum.py --motor-yerlesimi ayardan \\
        --motor-yerlesimi j3=j2 --motor-yerlesimi j3=j2,j4=j2

--- MOTORUN DURDUĞU YER (Faz 12 adım 0a) ---

`--motor-yerlesimi` motorları geriye alıp J2'nin ne kazandığını ölçer.
PROJE.md §5 "motorlar mümkün olduğunca tabana yakın, kayış redüksiyonla
sürülür" diyor; model 2026-09-07'ye kadar her motoru kendi ekleminin
merkezine koyuyordu, yani **şartnamenin yasakladığı montajı** ölçüyordu.
Yerleşim URDF'in kendi üreticisinden geçer (config/kol_tasarimi.yaml,
tasarim.tahrik.motor_yerlesimi); burada ikinci bir kütle modeli yoktur.
"""

from __future__ import annotations

import argparse
import itertools
import logging
import math
import statistics
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np  # noqa: E402
import pybullet as pb  # noqa: E402
import pybullet_data  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

from common import ayarlar, parca_modeli  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import Poz  # noqa: E402
from kinematics import analitik, cerceveler, urdf_uret  # noqa: E402
from yetenek.hareket import uc_yonelimi  # noqa: E402

_kayitci = logging.getLogger("app.tork_olcum")

# Analitik alet terimi ile PyBullet'in ters dinamiği arasında kabul edilen
# fark. ÖLÇÜLEN büyüklük 1e-16 mertebesinde (aynı fizik, aynı çift duyarlık);
# eşik onun çok üstünde ama fiziksel olarak anlamsız kalacak kadar küçük —
# 1e-9 Nm, ölçülen torkların milyarda biri.
_KENDINI_SINA_NM = 1e-9


def _istemci_kur(urdf_yolu: str, hucre_cfg: dict[str, Any], robot_cfg: dict[str, Any]):
    """Taze DIRECT istemci + robot. Her kütle için yeniden çağrılır.

    `setGravity` burada, robot yüklendikten SONRA değil önce çağrılıyor;
    sırası önemsiz ama ÇAĞRILMASI şart (dosya başlığı, tuzak 2).
    """
    istemci = bullet_client.BulletClient(pb.DIRECT)
    istemci.setAdditionalSearchPath(pybullet_data.getDataPath())
    istemci.setGravity(*ayarlar.al(hucre_cfg, "simulasyon.yercekimi_m_s2"))
    taban = ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada")
    taban_pozu = Poz.rpy_den(ayarlar.al(taban, "konum_m"), ayarlar.al(taban, "rpy_rad"))
    robot = istemci.loadURDF(
        urdf_yolu,
        basePosition=taban_pozu.konum_m,
        baseOrientation=taban_pozu.yonelim_quat,
        useFixedBase=bool(ayarlar.al(robot_cfg, "robot.urdf.taban_sabit")),
    )
    eklemler = [
        i
        for i in range(istemci.getNumJoints(robot))
        if istemci.getJointInfo(robot, i)[2] in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC)
    ]
    return istemci, robot, eklemler, taban_pozu


def _urdf_yaz(
    tasarim_cfg: dict[str, Any],
    braket_kutlesi_kg: float,
    klasor: Path,
    yerlesim: Optional[dict[str, str]] = None,
    etiket: str = "ayardan",
) -> str:
    """Verilen braket kütlesi ve motor yerleşimiyle URDF üretir.

    Depodaki dosyaya DOKUNMAZ: ölçüm aracı ölçtüğü şeyi değiştirmez,
    `urdf/kol.urdf` yerinde kalır ve taramanın her adımı geçici bir dosyaya
    yazılır. Ayar diskten taze okunuyor, çünkü tarama adımları birbirinin
    sözlüğünü kirletmemeli.
    """
    cfg = ayarlar.yukle("kol_tasarimi.yaml")
    cfg["tasarim"]["kamera_braketi"]["kutle_kg"] = float(braket_kutlesi_kg)
    if yerlesim:
        cfg["tasarim"]["tahrik"]["motor_yerlesimi"].update(yerlesim)
    yol = klasor / f"kol_braket_{braket_kutlesi_kg:.3f}_{etiket}.urdf"
    yol.write_text(urdf_uret.uret(cfg), encoding="utf-8")
    return str(yol)


def _yerlesimi_ayristir(metin: str) -> tuple[str, dict[str, str]]:
    """"j3=j2,j4=j2" -> (etiket, {"j3": "j2", "j4": "j2"}).

    Etiket dosya adında ve log satırında kullanılır; ham metnin kendisidir,
    çünkü raporu okuyan kişi hangi yerleşimin ölçüldüğünü tahmin etmemeli.
    Doğrulama BURADA YAPILMAZ: eklem adlarının geçerliliğini urdf_uret
    zaten sınıyor ve kural iki yerde durursa ayrışır.
    """
    if metin.strip() in ("", "ayardan"):
        return ("ayardan", {})
    yerlesim: dict[str, str] = {}
    for parca in metin.split(","):
        if "=" not in parca:
            raise ValueError(f"motor yerlesimi 'surulen=oturan' biciminde olmali: {parca!r}")
        surulen, oturan = (p.strip() for p in parca.split("=", 1))
        yerlesim[surulen] = oturan
    return (metin.strip().replace(",", "_").replace("=", "-"), yerlesim)


def _j2_torku_nm(istemci, robot, eklemler: Sequence[int], acilar: Sequence[float]) -> float:
    """Duruşu tutmak için J2'nin vermesi gereken tork (yalnız yerçekimi).

    Hız ve ivme sıfır verilir: aranan şey statik yerçekimi torkudur, dinamik
    değil. §5'in tablosu da öyle ölçülmüştü.
    """
    sifir = [0.0] * len(eklemler)
    tork = istemci.calculateInverseDynamics(robot, list(map(float, acilar)), sifir, sifir)
    return float(tork[1])


def _nokta_kutle_torku_nm(
    kutle_kg: float,
    konum_dunyada: Sequence[float],
    j2_merkezi_dunyada: Sequence[float],
    j2_ekseni_dunyada: Sequence[float],
    yercekimi_m_s2: Sequence[float],
) -> float:
    """Bir nokta kütlenin J2 eksenine uyguladığı yerçekimi torku.

    İşaret PyBullet'in ters dinamiğiyle AYNI yöndedir: ikisi de "bu duruşu
    tutmak için gereken eklem torku"dur, yükün uyguladığı tork değil — bu
    yüzden formülde eksi vardır.
    """
    kol = np.asarray(konum_dunyada, dtype=float) - np.asarray(j2_merkezi_dunyada, dtype=float)
    kuvvet = float(kutle_kg) * np.asarray(yercekimi_m_s2, dtype=float)
    return -float(np.dot(np.cross(kol, kuvvet), np.asarray(j2_ekseni_dunyada, dtype=float)))


def _j2_ekseni(
    geom: analitik.KolGeometrisi, taban_pozu: Poz, q1: float
) -> tuple[np.ndarray, np.ndarray]:
    """J2 ekseninin dünya çerçevesindeki merkezi ve birim yönü.

    J2, kaide sütununun tepesindedir ve ekseni j1 ile döner (URDF: eksen
    [0, 1, 0], ebeveyn link_1).
    """
    merkez_tabanda = np.array([0.0, 0.0, geom.kaide_m])
    merkez = np.asarray(cerceveler.nokta_donustur(taban_pozu, merkez_tabanda), dtype=float)
    eksen_tabanda = np.array([-math.sin(q1), math.cos(q1), 0.0])
    eksen = np.asarray(cerceveler.yon_donustur(taban_pozu, eksen_tabanda), dtype=float)
    return merkez, eksen


class TorkOlcer:
    """Tek bir braket kütlesi için kurulmuş ölçüm düzeneği."""

    def __init__(
        self,
        urdf_yolu: str,
        robot_cfg: dict[str, Any],
        hucre_cfg: dict[str, Any],
        tasarim_cfg: dict[str, Any],
        alet_kutlesi_kg: float,
        alet_agirlik_merkezi_flansta: Optional[Poz],
        ek_yuk_kg: float,
    ) -> None:
        self._istemci, self._robot, self._eklemler, self._taban = _istemci_kur(
            urdf_yolu, hucre_cfg, robot_cfg
        )
        self._geom = analitik.KolGeometrisi.ayardan(tasarim_cfg)
        self._yercekimi = ayarlar.al(hucre_cfg, "simulasyon.yercekimi_m_s2")
        self._alet_kutlesi_kg = alet_kutlesi_kg
        self._alet_agirlik_merkezi = alet_agirlik_merkezi_flansta
        self._ek_yuk_kg = ek_yuk_kg

    def kuvvet_tavani_nm(self, eklem_adi: str) -> float:
        """URDF'in o eklem için yazdığı ham `effort` (ayar payı UYGULANMADAN).

        `getJointInfo[10]` URDF'teki değeri birebir döndürür; sürücünün
        `kuvvet_pay_orani` ile daralttığı sayı çağıranın işidir.
        """
        for indeks in self._eklemler:
            if self._istemci.getJointInfo(self._robot, indeks)[1].decode() == eklem_adi:
                return float(self._istemci.getJointInfo(self._robot, indeks)[10])
        raise KeyError(f"URDF'te {eklem_adi!r} adli doner eklem yok")

    def kes(self) -> None:
        self._istemci.disconnect()

    def tork_nm(self, acilar: Sequence[float]) -> float:
        """Kolun + braketin (URDF'ten) + aletin (analitik) toplam J2 torku."""
        toplam = _j2_torku_nm(self._istemci, self._robot, self._eklemler, acilar)
        yuk = self._alet_kutlesi_kg + self._ek_yuk_kg
        if yuk <= 0.0 or self._alet_agirlik_merkezi is None:
            return toplam

        flans_tabanda = analitik.ileri(self._geom, acilar)
        flans_dunyada = cerceveler.carp(self._taban, flans_tabanda)
        agirlik_merkezi = cerceveler.carp(flans_dunyada, self._alet_agirlik_merkezi)
        merkez, eksen = self._j2_ekseni(acilar[0])
        return toplam + _nokta_kutle_torku_nm(
            yuk, agirlik_merkezi.konum_m, merkez, eksen, self._yercekimi
        )

    def _j2_ekseni(self, q1: float) -> tuple[np.ndarray, np.ndarray]:
        return _j2_ekseni(self._geom, self._taban, q1)

    def braket_katkisi_nm(self, acilar: Sequence[float]) -> float:
        """Yalnız URDF'ten gelen braket katkısı — kendini sınama için."""
        return _j2_torku_nm(self._istemci, self._robot, self._eklemler, acilar)

    def braket_pozu_dunyada(self, acilar: Sequence[float], yaricap_m: float) -> Poz:
        flans_dunyada = cerceveler.carp(self._taban, analitik.ileri(self._geom, acilar))
        return cerceveler.carp(
            flans_dunyada, Poz.rpy_den([yaricap_m, 0.0, 0.0], [0.0, 0.0, 0.0])
        )

    def analitik_nokta_torku_nm(self, acilar: Sequence[float], kutle_kg: float, poz: Poz) -> float:
        merkez, eksen = self._j2_ekseni(acilar[0])
        return _nokta_kutle_torku_nm(kutle_kg, poz.konum_m, merkez, eksen, self._yercekimi)


# --- duruşlar -------------------------------------------------------------


def gorev_duruslari(
    kol,
    hucre_cfg: dict[str, Any],
    parca_cfg: dict[str, Any],
    senaryo_cfg: dict[str, Any],
    izgara: int,
) -> list[tuple[str, tuple[float, ...]]]:
    """Kolun görevde fiilen aldığı duruşlar.

    İki küme: tarama pozları (her turda gidilir) ve iniş/yaklaşma pozları
    (plakanın yerleşim zarfı taranır, her yerleşimde modelin HEDEF delikleri).

    IK sürücüden istenir, elle çözülmez: sürücü eklem limitlerini
    `konum_pay_orani` ile daraltıyor ve TCP -> flanş dönüşümünü yapıyor.
    Burada ikinci bir çözücü kurmak, ölçümün çevrimin gitmediği duruşları
    ölçmesi demek olurdu.

    Çözülemeyen hedefler ATLANIR ve sayılır: zarfın köşeleri kolun erişiminin
    dışında olabilir ve bu bir hata değildir (PROJE.md §3, çözümsüz bölge).
    """
    duruslar: list[tuple[str, tuple[float, ...]]] = []

    for poz_kaydi in ayarlar.al(hucre_cfg, "tarama.pozlar"):
        hedef = Poz.rpy_den(
            ayarlar.al(poz_kaydi, "konum_m"), ayarlar.al(poz_kaydi, "rpy_rad")
        )
        try:
            duruslar.append(
                (f"tarama:{ayarlar.al(poz_kaydi, 'ad')}", tuple(kol.ters_kinematik(hedef)))
            )
        except Exception:  # noqa: BLE001 - cozumsuz poz olcumu durdurmaz
            loglama.uyari(_kayitci, "tarama_pozu_cozulemedi", poz=ayarlar.al(poz_kaydi, "ad"))

    model = parca_modeli.yukle(parca_cfg)
    dokun_cfg = _dokun_ayari(senaryo_cfg)
    yaklasma_m = float(ayarlar.al(dokun_cfg, "yaklasma_yuksekligi_m"))
    inis_m = float(ayarlar.al(dokun_cfg, "inis_derinligi_m"))
    yuzey_z = float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))
    taban_kaydi = ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada")
    taban = Poz.rpy_den(
        ayarlar.al(taban_kaydi, "konum_m"), ayarlar.al(taban_kaydi, "rpy_rad")
    )

    yerlesim = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele")
    x_araligi = [float(v) for v in ayarlar.al(yerlesim, "x_araligi_m")]
    y_araligi = [float(v) for v in ayarlar.al(yerlesim, "y_araligi_m")]
    yaw_araligi = [float(v) for v in ayarlar.al(parca_cfg, "parca.yonelim_onceli.yaw_araligi_rad")]

    cozumsuz = 0
    for x, y, yaw in itertools.product(
        np.linspace(x_araligi[0], x_araligi[1], izgara),
        np.linspace(y_araligi[0], y_araligi[1], izgara),
        np.linspace(yaw_araligi[0], yaw_araligi[1], izgara),
    ):
        for delik in model.hedef_delikler():
            dx, dy = delik.merkez_xy_parcada_m
            hedef_dunyada = Poz.rpy_den(
                [
                    float(x) + dx * math.cos(yaw) - dy * math.sin(yaw),
                    float(y) + dx * math.sin(yaw) + dy * math.cos(yaw),
                    yuzey_z - inis_m,
                ],
                [math.pi, 0.0, 0.0],
            )
            hizalanmis = uc_yonelimi(hedef_dunyada, taban, dokun_cfg)
            for etiket, dz in (("inis", 0.0), ("yaklasma", yaklasma_m)):
                hedef = cerceveler.cerceveye_al(
                    Poz(
                        konum_m=(
                            hizalanmis.konum_m[0],
                            hizalanmis.konum_m[1],
                            hizalanmis.konum_m[2] + dz,
                        ),
                        yonelim_quat=hizalanmis.yonelim_quat,
                    ),
                    taban,
                )
                try:
                    duruslar.append((etiket, tuple(kol.ters_kinematik(hedef))))
                except Exception:  # noqa: BLE001
                    cozumsuz += 1

    loglama.olay(
        _kayitci, "gorev_duruslari_toplandi",
        durus=len(duruslar), cozumsuz=cozumsuz, izgara=izgara,
    )
    return duruslar


def _dokun_ayari(senaryo_cfg: dict[str, Any]) -> dict[str, Any]:
    """Senaryodaki `dokun` yeteneğinin ayarı — elle yazılmaz, tariften okunur."""
    for adim in ayarlar.al(senaryo_cfg, "senaryo.adimlar"):
        her_hedefte = ayarlar.varsa(adim, "her_hedefte")
        if her_hedefte is not None and str(ayarlar.al(her_hedefte, "yetenek")) == "dokun":
            return her_hedefte
    raise SystemExit("senaryoda 'dokun' adimi yok; tork olcumu gorev duruslarini kuramaz")


def kuramsal_en_kotu(
    olcer: TorkOlcer, limitler: Sequence[tuple[float, float]], izgara: int
) -> tuple[float, tuple[float, ...]]:
    """Eklem limitleri içinde J2'yi en çok zorlayan duruş — aranır, varsayılmaz.

    "Kol tam yatay" bir SEZGİDİR ve kamera braketiyle birlikte artık yetmez:
    braketin 70 mm'lik kolu bilek açısıyla döndüğü için en kötü duruş bileğin
    de nerede olduğuna bağlıdır. Bu yüzden bütün eklemler taranır.

    j1 taranmaz ve bu bir varsayım değil: yerçekimi z eksenindedir ve J2
    ekseni j1 ile birlikte döner, yani tork j1'den bağımsızdır. `main`
    bunu ölçerek doğrular (j1_etkisi_nm).
    """
    izgaralar = [
        np.linspace(alt, ust, izgara) for alt, ust in limitler[1:]
    ]
    en_buyuk = -math.inf
    en_kotu: tuple[float, ...] = ()
    for kombinasyon in itertools.product(*izgaralar):
        acilar = (0.0,) + tuple(float(a) for a in kombinasyon)
        tork = abs(olcer.tork_nm(acilar))
        if tork > en_buyuk:
            en_buyuk, en_kotu = tork, acilar
    return en_buyuk, en_kotu


# --- koşum ----------------------------------------------------------------


def _kendini_sina(
    tasarim_cfg: dict[str, Any],
    robot_cfg: dict[str, Any],
    hucre_cfg: dict[str, Any],
    klasor: Path,
    duruslar: Sequence[tuple[str, tuple[float, ...]]],
) -> None:
    """Analitik nokta kütle terimini PyBullet'e karşı sınar.

    Braketin katkısı iki bağımsız yoldan hesaplanır: (a) URDF'te kütlesi
    varken ve yokken alınan ters dinamik FARKI, (b) aletin torkunu hesaplayan
    formül, braketin kendi pozunda. Tutmuyorsa aletin terimi de yanlıştır —
    ve alet URDF'te olmadığı için o yanlışlık başka hiçbir yerde görünmezdi.
    """
    braket = ayarlar.al(tasarim_cfg, "tasarim.kamera_braketi")
    kutle = float(ayarlar.al(braket, "kutle_kg"))
    yaricap = float(ayarlar.al(braket, "yanal_yaricap_m"))
    if kutle <= 0.0:
        loglama.uyari(_kayitci, "kendini_sinama_atlandi", sebep="braket_kutlesi_sifir")
        return

    yuklu = TorkOlcer(
        _urdf_yaz(tasarim_cfg, kutle, klasor), robot_cfg, hucre_cfg, tasarim_cfg, 0.0, None, 0.0
    )
    bos = TorkOlcer(
        _urdf_yaz(tasarim_cfg, 0.0, klasor), robot_cfg, hucre_cfg, tasarim_cfg, 0.0, None, 0.0
    )
    try:
        en_buyuk_fark = 0.0
        for _, acilar in duruslar[: min(len(duruslar), 50)]:
            pybullet_farki = yuklu.braket_katkisi_nm(acilar) - bos.braket_katkisi_nm(acilar)
            analitik_terim = yuklu.analitik_nokta_torku_nm(
                acilar, kutle, yuklu.braket_pozu_dunyada(acilar, yaricap)
            )
            en_buyuk_fark = max(en_buyuk_fark, abs(pybullet_farki - analitik_terim))
        loglama.olay(
            _kayitci, "kendini_sinama",
            en_buyuk_fark_nm=f"{en_buyuk_fark:.3e}", sinir_nm=f"{_KENDINI_SINA_NM:.0e}",
            ornek=min(len(duruslar), 50),
        )
        if en_buyuk_fark > _KENDINI_SINA_NM:
            raise SystemExit(
                f"analitik nokta kutle terimi PyBullet ile tutmuyor: "
                f"{en_buyuk_fark:.3e} Nm > {_KENDINI_SINA_NM:.0e}. "
                "Aletin tork katkisi guvenilmez, olcum durduruldu."
            )
    finally:
        yuklu.kes()
        bos.kes()


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    tasarim_cfg = ayarlar.yukle(str(ayarlar.al(robot_cfg, "robot.tasarim_dosyasi")))
    senaryo_cfg = ayarlar.yukle(secenekler.senaryo)
    parca_cfg = ayarlar.yukle(str(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi")))
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    from common import fabrika  # noqa: PLC0415 - PyBullet'i erken yuklememek icin

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    try:
        duruslar = gorev_duruslari(kol, hucre_cfg, parca_cfg, senaryo_cfg, secenekler.izgara)
        limitler = kol.eklem_limitleri_rad()
    finally:
        kol.kes()

    if not duruslar:
        loglama.hata(_kayitci, "olcum_yapilamaz", sebep="hicbir_gorev_durusu_cozulemedi")
        return 1

    alet_kutlesi, alet_agirlik_merkezi = _alet_yuku(hucre_cfg)
    kuvvet_pay_orani = float(ayarlar.al(robot_cfg, "limitler.kuvvet_pay_orani"))

    with tempfile.TemporaryDirectory(prefix="tork_olcum_") as gecici:
        klasor = Path(gecici)
        _kendini_sina(tasarim_cfg, robot_cfg, hucre_cfg, klasor, duruslar)

        yerlesimler = [_yerlesimi_ayristir(y) for y in secenekler.motor_yerlesimi]
        for braket_kg, (etiket, yerlesim) in itertools.product(
            secenekler.braket_kutlesi_kg, yerlesimler
        ):
            urdf_yolu = _urdf_yaz(tasarim_cfg, braket_kg, klasor, yerlesim, etiket)
            olcer = TorkOlcer(
                urdf_yolu, robot_cfg, hucre_cfg, tasarim_cfg,
                alet_kutlesi, alet_agirlik_merkezi, secenekler.ek_yuk_kg,
            )
            # TAVAN URDF'TEN OKUNUYOR, AYARDAN DEGIL (2026-09-07). Tahrik artik
            # eklem basina TURETILIYOR (kinematics/urdf_uret._tahrik_limitleri),
            # yani "tasarim.tahrik.azami_kuvvet_nm" diye tek bir sayi yok.
            # URDF'ten okumak ayrica dogru olani: olculen kol, URDF'ten kurulan
            # koldur — app/tork_dinamik_olcum.py da tavani oradan turetiyor.
            # "j2" burada sabit cunku ARACIN TAMAMI J2'ye ozeldir
            # (_j2_torku_nm, _j2_ekseni); baska eklem secenegi vermek,
            # olcmedigi bir eklemin tavanini raporlamak olurdu.
            tavan_nm = olcer.kuvvet_tavani_nm("j2") * kuvvet_pay_orani
            try:
                torklar = [abs(olcer.tork_nm(acilar)) for _, acilar in duruslar]
                en_kotu_nm, en_kotu_durus = kuramsal_en_kotu(
                    olcer, limitler, secenekler.en_kotu_izgara
                )
                j1_etkisi = _j1_etkisi_nm(olcer, duruslar[0][1])
                loglama.olay(
                    _kayitci, "j2_torku",
                    braket_kg=braket_kg,
                    motor_yerlesimi=etiket,
                    alet_kg=alet_kutlesi,
                    ek_yuk_kg=secenekler.ek_yuk_kg,
                    gorev_en_buyuk_nm=round(max(torklar), 4),
                    gorev_ortalama_nm=round(statistics.mean(torklar), 4),
                    kuramsal_en_kotu_nm=round(en_kotu_nm, 4),
                    tavan_nm=round(tavan_nm, 4),
                    gorev_marji=round(tavan_nm / max(torklar), 3) if max(torklar) else None,
                    kuramsal_marji=round(tavan_nm / en_kotu_nm, 3) if en_kotu_nm else None,
                    en_kotu_durus_rad=[round(a, 4) for a in en_kotu_durus],
                    j1_etkisi_nm=f"{j1_etkisi:.3e}",
                    durus=len(duruslar),
                )
            finally:
                olcer.kes()
    return 0


def _alet_yuku(hucre_cfg: dict[str, Any]) -> tuple[float, Optional[Poz]]:
    """Aletin kütlesi ve FLANŞ çerçevesindeki ağırlık merkezi.

    Ağırlık merkezi silindirin ortasıdır (flanştan `boy_m/2` ileride), TCP
    değil: TCP ucun UCUDUR ve oraya kütle koymak moment kolunu iki katına
    çıkarırdı. Bu ayrım §5'in eski sayısında kontrol edilmeli.
    """
    alet_yolu = ayarlar.varsa(hucre_cfg, "alet.tanim_dosyasi")
    if alet_yolu is None:
        return 0.0, None
    alet_cfg = ayarlar.yukle(str(alet_yolu))
    kutle = float(ayarlar.varsa(alet_cfg, "alet.kutle_kg", 0.0) or 0.0)
    carpisma = ayarlar.varsa(alet_cfg, "alet.carpisma")
    if kutle <= 0.0 or carpisma is None:
        return kutle, None
    boy = float(ayarlar.al(carpisma, "boy_m"))
    return kutle, Poz.rpy_den([0.0, 0.0, boy / 2.0], [0.0, 0.0, 0.0])


def _j1_etkisi_nm(olcer: TorkOlcer, acilar: Sequence[float]) -> float:
    """j1 döndürülünce J2 torku değişiyor mu — ÖLÇÜLÜR, varsayılmaz.

    Kuramsal en kötü araması j1'i taramıyor; gerekçesi "yerçekimi z'de, J2
    ekseni j1 ile döner, tork j1'den bağımsız". Bu doğru ama kanıtı burada
    duruyor: aynı duruş üç farklı j1'de ölçülür, fark raporlanır.
    """
    degerler = []
    for q1 in (-1.0, 0.0, 1.0):
        degerler.append(olcer.tork_nm((q1,) + tuple(acilar[1:])))
    return max(degerler) - min(degerler)


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="J2 yercekimi torku — §5'in yuk satirinin olcum araci"
    )
    ayristirici.add_argument(
        "--braket-kutlesi-kg", type=float, action="append", dest="braket_kutlesi_kg",
        help="taranacak braket kutlesi; birden cok kez verilebilir "
             "(varsayilan: config/kol_tasarimi.yaml'daki deger)",
    )
    ayristirici.add_argument(
        "--ek-yuk-kg", type=float, default=0.0, dest="ek_yuk_kg",
        help="flansta tasinan EK yuk (aletin ustune)",
    )
    ayristirici.add_argument(
        "--motor-yerlesimi", action="append", dest="motor_yerlesimi",
        help="taranacak motor yerlesimi, 'j3=j2,j4=j2' biciminde; birden cok "
             "kez verilebilir. 'ayardan' config'dekini kullanir (varsayilan)",
    )
    ayristirici.add_argument(
        "--senaryo", default="senaryo/delik_dolasma.yaml",
        help="gorev duruslarinin turetildigi senaryo tarifi",
    )
    ayristirici.add_argument(
        "--izgara", type=int, default=3,
        help="plaka yerlesim zarfi kac adima bolunsun (x, y ve yaw icin ayni)",
    )
    ayristirici.add_argument(
        "--en-kotu-izgara", type=int, default=13,
        help="kuramsal en kotu duruş aramasinda eklem basina adim sayisi",
    )
    secenekler = ayristirici.parse_args(argv)
    if not secenekler.motor_yerlesimi:
        secenekler.motor_yerlesimi = ["ayardan"]
    if not secenekler.braket_kutlesi_kg:
        tasarim = ayarlar.yukle("kol_tasarimi.yaml")
        secenekler.braket_kutlesi_kg = [
            float(ayarlar.al(tasarim, "tasarim.kamera_braketi.kutle_kg"))
        ]
    return secenekler


if __name__ == "__main__":
    sys.exit(main())
