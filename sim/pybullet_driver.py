"""RobotDriver arayüzünün PyBullet uygulaması.

Bu sınıfı üst katmanlar doğrudan tanımaz; common.fabrika üzerinden alınır.
Simülatöre özgü hiçbir kavram (adım sayısı, gövde kimliği) arayüze sızmaz.

Sim adımı, durum_al() ve bitti_mi() çağrıldığında sürücünün kendi içinde
ilerletilir. Böylece uygulama katmanı "simülasyonu bir adım ilerlet" gibi
yalnız simülasyonda anlamı olan bir metot çağırmak zorunda kalmaz.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Sequence

import pybullet as pb
import pybullet_data
from pybullet_utils import bullet_client

from common import ayarlar
from common import log as loglama
from driver import base as temel
from driver.base import (
    DurumKodu,
    IKCozumsuz,
    LimitIhlali,
    Poz,
    RobotDriver,
    RobotDurumu,
    SurucuHatasi,
)
from kinematics import analitik, cerceveler

_kayitci = logging.getLogger(__name__)

# URDF kaynak adları -> çözümleme biçimi. Ayar değeri değil, isim tablosudur.
_KAYNAK_PYBULLET_DATA = "pybullet_data"
_KAYNAK_DEPO = "depo"


class PyBulletDriver(RobotDriver):
    """Kolun simülasyondaki uygulaması.

    Kurucu ayrıştırılmış ayar sözlüklerini alır (dosya yolu değil) — böylece
    testler ayarları bellekte değiştirip sürücüyü kurabilir.
    """

    def __init__(self, robot_cfg: dict[str, Any], hucre_cfg: dict[str, Any]) -> None:
        self._robot_cfg = robot_cfg
        self._hucre_cfg = hucre_cfg

        self._istemci: bullet_client.BulletClient | None = None
        self._robot_kimligi: int | None = None

        # Kinematik ikizi: yalnız FK/IK hesabı için tutulan, görüntülenmeyen
        # ikinci bir simülasyon. Hesap yapmak için kolu geçici olarak çözüm
        # duruşuna ışınlamak gerekiyor; bu canlı sahnede yapılırsa fizik
        # bozulur ve GUI'de kol titrer. İkiz sayesinde canlı sahneye hiç
        # dokunulmaz.
        self._kinematik_istemci: bullet_client.BulletClient | None = None
        self._kinematik_robot: int | None = None
        self._eklem_indeksleri: list[int] = []
        self._eklem_adlari: list[str] = []
        self._eklem_doner_mi: list[bool] = []
        self._uc_link_indeksi: int = -1

        # Limitler bağlanırken URDF'ten okunup ayar dosyasıyla daraltılır.
        self._alt_limitler_rad: list[float] = []
        self._ust_limitler_rad: list[float] = []
        self._maks_hizlar_rad_s: list[float] = []
        self._maks_kuvvetler: list[float] = []
        self._kutu_kimlikleri: dict[str, int] = {}

        self._durum = DurumKodu.KAPALI
        self._sim_zamani_s = 0.0
        self._sim_adim_s = float(ayarlar.al(hucre_cfg, "simulasyon.sim_adim_s"))
        self._gercek_zamanli = bool(ayarlar.al(hucre_cfg, "simulasyon.gercek_zamanli"))
        self._son_duvar_saati_s: float | None = None

        # Aktif hareket komutunun durumu.
        self._hedef_eklem_acilari_rad: list[float] | None = None
        self._hedef_poz_robot_tabaninda: Poz | None = None

        # Kartezyen yol: dogrusal_git'in ürettiği ara noktalar ve yolun
        # zamana bağlı ilerleyişi. Yol, yoklama sıklığından bağımsız olarak
        # sim zamanına göre tüketilir; böylece kamera yavaş çizse de hareket
        # aynı sürede tamamlanır.
        self._yol: list[Poz] = []
        self._yol_indeksi = 0
        self._yol_baslangic_s = 0.0
        self._yol_hizi_m_s = 0.0
        # Yolun son ara noktası için bulunan çözüm; bir sonrakinin tohumu.
        self._yol_son_cozum: list[float] | None = None
        self._komut_baslangic_s: float = 0.0
        self._hareket_var = False
        self._hiz_olcegi = float(ayarlar.al(robot_cfg, "hareket.varsayilan_hiz_olcegi"))

        self._uc_ofseti = self._ofset_ayardan()
        self._kol_geometrisi = self._geometri_ayardan(robot_cfg)

    # --- yaşam döngüsü ---------------------------------------------------

    def baglan(self) -> None:
        if self._istemci is not None:
            return

        # Bağlantı KAYDEDİLİYOR (driver/base.py): gerçek hücrede tek kol var
        # ve simülasyon bunu gizliyor -- her BulletClient kendi evrenini
        # açtığı için iki sürücü de sorunsuz çalışıyor.
        #
        # Kayıt, istemci açılmadan ÖNCE: katı kipte yükselteceği için, hiç
        # açılmamış bir istemciyi kapatma sorunu doğmasın.
        temel.baglanti_kaydet(
            self,
            "sim/pybullet",
            kati=bool(ayarlar.varsa(self._hucre_cfg, "hucre.tek_kol_baglantisi", False)),
        )

        gui = bool(ayarlar.al(self._hucre_cfg, "simulasyon.gui"))
        self._istemci = bullet_client.BulletClient(pb.GUI if gui else pb.DIRECT)
        self._istemci.setAdditionalSearchPath(pybullet_data.getDataPath())
        self._istemci.setGravity(*ayarlar.al(self._hucre_cfg, "simulasyon.yercekimi_m_s2"))
        self._istemci.setTimeStep(self._sim_adim_s)
        if gui:
            self._gui_gorunumu_ayarla()

        self._sahneyi_kur()
        self._robotu_yukle()
        self._civatali_temaslari_ele()
        self._kinematik_ikizi_kur()
        self._limitleri_oku()
        self._baslangic_durusuna_git()

        self._sim_zamani_s = 0.0
        self._son_duvar_saati_s = None
        self._durum = DurumKodu.HAZIR
        loglama.olay(
            _kayitci,
            "surucu_baglandi",
            uygulama="pybullet",
            gui=gui,
            eklem_sayisi=len(self._eklem_indeksleri),
        )

    def kes(self) -> None:
        if self._istemci is None:
            # Kayıt yine de düşürülüyor: `baglan()` katı kipte istemci
            # açmadan yükselebilir ve o yolda kayıt hiç kurulmamış olur,
            # ama çağıranın `kes()` demesi sözleşme gereği hatasızdır.
            temel.baglanti_birak(self)
            return
        self._istemci.disconnect()
        self._istemci = None
        self._robot_kimligi = None
        if self._kinematik_istemci is not None:
            self._kinematik_istemci.disconnect()
            self._kinematik_istemci = None
            self._kinematik_robot = None
        self._hareket_var = False
        self._durum = DurumKodu.KAPALI
        temel.baglanti_birak(self)
        loglama.olay(_kayitci, "surucu_kesildi", uygulama="pybullet")

    # --- durum -----------------------------------------------------------

    def durum_al(self) -> RobotDurumu:
        self._ilerlet()
        acilar, hizlar = self._eklem_durumlari()
        return RobotDurumu(
            eklem_acilari_rad=acilar,
            eklem_hizlari_rad_s=hizlar,
            uc_pozu_robot_tabaninda=self._uc_pozu(),
            flans_pozu_robot_tabaninda=self._flans_pozu(),
            durum=self._durum,
            zaman_damgasi_s=self._sim_zamani_s,
        )

    # --- hareket ---------------------------------------------------------

    def eklem_git(
        self,
        hedef_eklem_acilari_rad: Sequence[float],
        hiz_olcegi: float | None = None,
    ) -> None:
        self._baglanti_kontrolu()
        hedef = [float(aci) for aci in hedef_eklem_acilari_rad]
        if len(hedef) != len(self._eklem_indeksleri):
            self._durum = DurumKodu.HATA
            raise SurucuHatasi(
                f"eklem sayisi uyusmuyor: beklenen"
                f" {len(self._eklem_indeksleri)}, gelen {len(hedef)}"
            )
        self._limit_kontrolu(hedef)

        self._yolu_sifirla()
        self._hedef_poz_robot_tabaninda = None
        self._eklem_hedefi_uygula(hedef, hiz_olcegi)
        loglama.olay(_kayitci, "eklem_git", hedef_rad=hedef)

    def poz_git(
        self,
        hedef_poz_robot_tabaninda: Poz,
        hiz_olcegi: float | None = None,
    ) -> None:
        self._baglanti_kontrolu()
        hedef_eklem = self._ters_kinematik(hedef_poz_robot_tabaninda)

        self._yolu_sifirla()
        self._hedef_poz_robot_tabaninda = hedef_poz_robot_tabaninda
        self._eklem_hedefi_uygula(hedef_eklem, hiz_olcegi)
        loglama.olay(
            _kayitci,
            "poz_git",
            konum_m=hedef_poz_robot_tabaninda.konum_m,
        )

    def dogrusal_git(
        self,
        hedef_poz_robot_tabaninda: Poz,
        hiz_olcegi: float | None = None,
    ) -> None:
        self._baglanti_kontrolu()
        baslangic = self._uc_pozu()
        yol = self._dogru_uzerinde_ornekle(baslangic, hedef_poz_robot_tabaninda)

        # İlk ara nokta hemen komutlanır; kalanlar sim zamanı ilerledikçe
        # _yolu_ilerlet() tarafından sırayla verilir.
        ilk_hedef_eklem = self._ters_kinematik(yol[0])
        self._yol = yol
        self._yol_indeksi = 0
        self._yol_son_cozum = ilk_hedef_eklem
        self._yol_baslangic_s = self._sim_zamani_s
        self._yol_hizi_m_s = float(
            ayarlar.al(self._robot_cfg, "hareket.dogrusal_hiz_m_s")
        ) * self._hiz_olcegini_coz(hiz_olcegi)
        self._hedef_poz_robot_tabaninda = hedef_poz_robot_tabaninda
        self._eklem_hedefi_uygula(ilk_hedef_eklem, hiz_olcegi)
        loglama.olay(
            _kayitci,
            "dogrusal_git",
            konum_m=hedef_poz_robot_tabaninda.konum_m,
            ara_nokta_sayisi=len(yol),
            yol_hizi_m_s=self._yol_hizi_m_s,
        )

    def dur(self) -> None:
        self._baglanti_kontrolu()
        acilar, _ = self._eklem_durumlari()
        self._yolu_sifirla()
        self._hedef_poz_robot_tabaninda = None
        self._hedef_eklem_acilari_rad = list(acilar)
        self._motor_hedefi_gonder(list(acilar), self._hiz_olcegini_coz(None))
        self._hareket_var = False
        if self._durum is DurumKodu.CALISIYOR:
            self._durum = DurumKodu.HAZIR
        loglama.olay(_kayitci, "dur", eklem_rad=list(acilar))

    def bitti_mi(self) -> bool:
        """Sözleşme için driver.base.RobotDriver.bitti_mi docstring'ine bakınız."""
        self._ilerlet()
        if not self._hareket_var:
            return True

        if self._zaman_asimi_doldu():
            self._hareketi_sonlandir(DurumKodu.HATA)
            loglama.hata(
                _kayitci,
                "hareket_zaman_asimi",
                gecen_s=self._sim_zamani_s - self._komut_baslangic_s,
            )
            return True

        # Kartezyen yol henüz tüketilmediyse hareket sürüyor demektir.
        if self._yol and self._yol_indeksi < len(self._yol) - 1:
            return False

        if not self._hedefte_mi():
            return False

        self._hareketi_sonlandir(DurumKodu.HAZIR)
        return True

    # --- uç elemanı ------------------------------------------------------

    def uc_ofseti_ayarla(self, ofset_poz_flans_cercevesinde: Poz) -> None:
        self._uc_ofseti = ofset_poz_flans_cercevesinde
        loglama.olay(
            _kayitci,
            "uc_ofseti_ayarlandi",
            konum_m=ofset_poz_flans_cercevesinde.konum_m,
        )

    # --- kinematik hesap -------------------------------------------------
    #
    # Hiçbiri kolu hareket ettirmez ve durum değiştirmez. Hesap kinematik
    # ikiz üzerinde yapılır; canlı sahnedeki kol yerinden oynamaz.

    def ileri_kinematik(self, eklem_acilari_rad: Sequence[float]) -> Poz:
        self._baglanti_kontrolu()
        acilar = [float(aci) for aci in eklem_acilari_rad]
        if len(acilar) != len(self._eklem_indeksleri):
            raise SurucuHatasi(
                f"eklem sayisi uyusmuyor: beklenen {len(self._eklem_indeksleri)}, "
                f"gelen {len(acilar)}"
            )
        assert self._kinematik_istemci is not None
        self._ikizi_esitle(acilar)
        durum = self._kinematik_istemci.getLinkState(
            self._kinematik_robot, self._uc_link_indeksi, computeForwardKinematics=True
        )
        flans_dunyada = Poz(konum_m=tuple(durum[4]), yonelim_quat=tuple(durum[5]))
        return self._dunyadan_tabana(self._ofseti_ekle(flans_dunyada))

    def ters_kinematik(
        self,
        hedef_poz_robot_tabaninda: Poz,
        tohum_acilar_rad: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        self._baglanti_kontrolu()
        cozum = self._ters_kinematik(
            hedef_poz_robot_tabaninda,
            tohum_acilar=tohum_acilar_rad,
            hareket_denemesi=False,
        )
        return tuple(cozum)

    def eklem_limitleri_rad(self) -> tuple[tuple[float, float], ...]:
        self._baglanti_kontrolu()
        return tuple(zip(self._alt_limitler_rad, self._ust_limitler_rad))

    # --- simülasyona özgü, arayüz dışı -----------------------------------

    def istemci(self) -> bullet_client.BulletClient:
        """Aynı simülasyonu paylaşan diğer sim bileşenleri (kamera) içindir.

        Uygulama katmanı bu metodu çağırmaz; yalnızca sim/ içindeki sınıflar
        ve fabrika kullanır.
        """
        self._baglanti_kontrolu()
        assert self._istemci is not None
        return self._istemci

    # --- kurulum yardımcıları -------------------------------------------

    def _sahneyi_kur(self) -> None:
        assert self._istemci is not None
        self._istemci.loadURDF(
            self._urdf_yolunu_coz(
                ayarlar.al(self._hucre_cfg, "hucre.zemin.kaynak"),
                ayarlar.al(self._hucre_cfg, "hucre.zemin.yol"),
            )
        )

        for kutu in ayarlar.varsa(self._hucre_cfg, "hucre.kutular", []):
            yari_boyut = [olcu / 2.0 for olcu in ayarlar.al(kutu, "boyut_m")]
            poz = self._poz_ayardan(ayarlar.al(kutu, "poz_dunyada"))
            carpisma = self._istemci.createCollisionShape(pb.GEOM_BOX, halfExtents=yari_boyut)
            gorsel = self._istemci.createVisualShape(
                pb.GEOM_BOX,
                halfExtents=yari_boyut,
                rgbaColor=ayarlar.al(kutu, "renk_rgba"),
            )
            self._kutu_kimlikleri[str(ayarlar.al(kutu, "ad"))] = self._istemci.createMultiBody(
                baseMass=0.0,  # sabit mobilya
                baseCollisionShapeIndex=carpisma,
                baseVisualShapeIndex=gorsel,
                basePosition=poz.konum_m,
                baseOrientation=poz.yonelim_quat,
            )

    def _civatali_temaslari_ele(self) -> None:
        """Robotun CIVATALI olduğu mobilyayla arasındaki teması kapatır.

        NEDEN — ölçülerek bulundu (2026-09-06, Faz 10 adım 1c) ve bulunana
        kadar bambaşka bir şey sanıldı:

        Kaide sütunu (silindir) çalışma yüzeyine tam oturur, ama PyBullet
        URDF silindirlerine 1 mm marj koyuyor (PROJE.md §3, ölçüldü). Sonuç,
        robotun cıvatalandığı masaya SÜREKLİ 1 mm gömülü durmasıdır. Temasın
        kuvveti sıfır görünür, `getContactPoints` onu zararsız gösterir —
        ama kalıcı temas kısıtı, motor kısıtlarıyla aynı çözücüde çözülür ve
        çözücünün artığını büyütür. Artık, flanştaki YÜKLE ÖLÇEKLENİR.

        Ölçüm (aynı hedef, aynı kazanç, kamera braketi takılı):
            masa sahnede, süzgeç yok    -> j4 hedefin 71.87 mrad gerisinde,
                                           uçta 5.2-9.7 mm, varış hiç olmuyor
            masa <-> link_1 süzüldü     -> 0.00 mrad, 0.000 mm
            masa sahnede değil          -> 0.000 mm
        Yani "kol kamerasını taşıyamıyor" görüntüsü tork ya da servo
        yetersizliği DEĞİLDİ: hiçbir eklem doymuyordu (en yüksek %52.5),
        kazancı ve süreyi artırmak da düzeltmiyordu.

        FİZİKSEL GEREKÇE: cıvatalı bağlantı bir temas çifti değildir. Gerçek
        hücrede kaide plakası masaya cıvatalanır; orada sürtünen, çarpan,
        ayrılan bir yüzey yoktur. Temas modellemek fazladan gerçekçilik değil,
        YANLIŞ modelleme.

        HANGİ UZUVLARIN SÜZÜLECEĞİ ELLE YAZILMAZ, ÖLÇÜLÜR: başlangıç
        duruşunda montaj kutusuna değen uzuvlar taranır. Kol tasarımı
        değişirse (başka kaide, başka yükseklik) liste kendiliğinden değişir
        ve loga yazılır — sessizce yanlış uzuv süzülmez.
        """
        assert self._istemci is not None
        kutu_adi = ayarlar.varsa(
            self._hucre_cfg, "hucre.robot_tabani_dunyada.monte_edildigi_kutu"
        )
        if kutu_adi is None:
            return
        kutu = self._kutu_kimlikleri.get(str(kutu_adi))
        if kutu is None:
            raise SurucuHatasi(
                f"robotun monte edildigi kutu sahnede yok: {kutu_adi}. "
                "hucre.kutular icindeki bir ad olmali."
            )

        elenen: list[str] = []
        for indeks in range(-1, self._istemci.getNumJoints(self._robot_kimligi)):
            if not self._istemci.getClosestPoints(
                self._robot_kimligi, kutu, 0.0, linkIndexA=indeks
            ):
                continue
            self._istemci.setCollisionFilterPair(
                self._robot_kimligi, kutu, indeks, -1, 0
            )
            elenen.append(self._link_adi(indeks))

        loglama.olay(
            _kayitci, "civatali_temas_elendi", kutu=str(kutu_adi), uzuv=elenen
        )

    def _link_adi(self, indeks: int) -> str:
        assert self._istemci is not None
        if indeks < 0:
            return self._istemci.getBodyInfo(self._robot_kimligi)[0].decode()
        return self._istemci.getJointInfo(self._robot_kimligi, indeks)[12].decode()

    def _robotu_yukle(self) -> None:
        assert self._istemci is not None
        taban = self._poz_ayardan(ayarlar.al(self._hucre_cfg, "hucre.robot_tabani_dunyada"))
        self._robot_kimligi = self._istemci.loadURDF(
            self._urdf_yolunu_coz(
                ayarlar.al(self._robot_cfg, "robot.urdf.kaynak"),
                ayarlar.al(self._robot_cfg, "robot.urdf.yol"),
            ),
            basePosition=taban.konum_m,
            baseOrientation=taban.yonelim_quat,
            useFixedBase=bool(ayarlar.al(self._robot_cfg, "robot.urdf.taban_sabit")),
        )

        uc_link_adi = str(ayarlar.al(self._robot_cfg, "robot.uc_link_adi"))
        self._eklem_indeksleri = []
        self._eklem_adlari = []
        self._eklem_doner_mi = []
        self._uc_link_indeksi = -1
        for indeks in range(self._istemci.getNumJoints(self._robot_kimligi)):
            bilgi = self._istemci.getJointInfo(self._robot_kimligi, indeks)
            if bilgi[2] in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC):
                self._eklem_indeksleri.append(indeks)
                self._eklem_adlari.append(bilgi[1].decode())
                self._eklem_doner_mi.append(bilgi[2] == pb.JOINT_REVOLUTE)
            if bilgi[12].decode() == uc_link_adi:
                self._uc_link_indeksi = indeks

        if self._uc_link_indeksi < 0:
            raise SurucuHatasi(f"uc link URDF icinde bulunamadi: {uc_link_adi}")

    def _kinematik_ikizi_kur(self) -> None:
        """Aynı robotu görüntülenmeyen ayrı bir simülasyona yükler.

        Aynı URDF, aynı taban pozu; zemin, masa ve yerçekimi yok — bu ikiz
        yalnız kinematik hesap içindir, adımlanmaz.
        """
        taban = self._poz_ayardan(ayarlar.al(self._hucre_cfg, "hucre.robot_tabani_dunyada"))
        self._kinematik_istemci = bullet_client.BulletClient(pb.DIRECT)
        self._kinematik_istemci.setAdditionalSearchPath(pybullet_data.getDataPath())
        self._kinematik_robot = self._kinematik_istemci.loadURDF(
            self._urdf_yolunu_coz(
                ayarlar.al(self._robot_cfg, "robot.urdf.kaynak"),
                ayarlar.al(self._robot_cfg, "robot.urdf.yol"),
            ),
            basePosition=taban.konum_m,
            baseOrientation=taban.yonelim_quat,
            useFixedBase=bool(ayarlar.al(self._robot_cfg, "robot.urdf.taban_sabit")),
        )

    def _ikizi_esitle(self, eklem_acilari: Sequence[float]) -> None:
        """Kinematik ikizi verilen duruşa getirir."""
        assert self._kinematik_istemci is not None
        for indeks, aci in zip(self._eklem_indeksleri, eklem_acilari):
            self._kinematik_istemci.resetJointState(self._kinematik_robot, indeks, aci)

    def _limitleri_oku(self) -> None:
        """Limitler URDF'ten okunur, ayar dosyasındaki paylarla daraltılır.

        Aynı sayı iki yerde durmasın diye limitler ayar dosyasına kopyalanmaz;
        ayar dosyası yalnızca güvenlik payını ve gerekiyorsa eklem başına
        daraltmayı söyler.
        """
        assert self._istemci is not None
        konum_payi = float(ayarlar.al(self._robot_cfg, "limitler.konum_pay_orani"))
        hiz_payi = float(ayarlar.al(self._robot_cfg, "limitler.hiz_pay_orani"))
        kuvvet_payi = float(ayarlar.al(self._robot_cfg, "limitler.kuvvet_pay_orani"))
        ozel = ayarlar.varsa(self._robot_cfg, "limitler.eklem_ozel", {}) or {}

        self._alt_limitler_rad = []
        self._ust_limitler_rad = []
        self._maks_hizlar_rad_s = []
        self._maks_kuvvetler = []

        for indeks, ad in zip(self._eklem_indeksleri, self._eklem_adlari):
            bilgi = self._istemci.getJointInfo(self._robot_kimligi, indeks)
            alt, ust, maks_kuvvet, maks_hiz = bilgi[8], bilgi[9], bilgi[10], bilgi[11]

            alt *= konum_payi
            ust *= konum_payi
            eklem_ozel = ozel.get(ad, {}) or {}
            alt = max(alt, float(eklem_ozel.get("alt_limit_rad", alt)))
            ust = min(ust, float(eklem_ozel.get("ust_limit_rad", ust)))

            self._alt_limitler_rad.append(alt)
            self._ust_limitler_rad.append(ust)
            self._maks_hizlar_rad_s.append(maks_hiz * hiz_payi)
            self._maks_kuvvetler.append(maks_kuvvet * kuvvet_payi)

    def _baslangic_durusuna_git(self) -> None:
        assert self._istemci is not None
        baslangic = [
            float(aci)
            for aci in ayarlar.al(self._robot_cfg, "robot.baslangic_eklem_acilari_rad")
        ]
        if len(baslangic) != len(self._eklem_indeksleri):
            raise SurucuHatasi(
                "baslangic_eklem_acilari_rad uzunlugu URDF eklem sayisiyla uyusmuyor: "
                f"{len(baslangic)} != {len(self._eklem_indeksleri)}"
            )
        for indeks, aci in zip(self._eklem_indeksleri, baslangic):
            self._istemci.resetJointState(self._robot_kimligi, indeks, aci)
        self._hedef_eklem_acilari_rad = list(baslangic)
        self._motor_hedefi_gonder(baslangic, self._hiz_olcegini_coz(None))

    def _gui_gorunumu_ayarla(self) -> None:
        assert self._istemci is not None
        gorunum = ayarlar.al(self._hucre_cfg, "simulasyon.gorunum")
        self._istemci.resetDebugVisualizerCamera(
            cameraDistance=float(ayarlar.al(gorunum, "mesafe_m")),
            cameraYaw=math.degrees(float(ayarlar.al(gorunum, "yaw_rad"))),
            cameraPitch=math.degrees(float(ayarlar.al(gorunum, "pitch_rad"))),
            cameraTargetPosition=ayarlar.al(gorunum, "odak_m"),
        )

    # --- hareket yardımcıları -------------------------------------------

    def _eklem_hedefi_uygula(
        self,
        hedef: list[float],
        hiz_olcegi: float | None,
        zamani_sifirla: bool = True,
    ) -> None:
        self._hedef_eklem_acilari_rad = hedef
        self._hiz_olcegi = self._hiz_olcegini_coz(hiz_olcegi)
        self._motor_hedefi_gonder(hedef, self._hiz_olcegi)
        self._hareket_var = True
        self._durum = DurumKodu.CALISIYOR
        if zamani_sifirla:
            self._komut_baslangic_s = self._sim_zamani_s

    def _motor_hedefi_gonder(self, hedef: list[float], hiz_olcegi: float) -> None:
        """Eklem hedeflerini motor kontrolcüsüne verir.

        Hız sınırı eklem başına uygulanır: PyBullet'in dizi hâlindeki çağrısı
        maxVelocity kabul etmediği için eklemler tek tek sürülür. Eklem sayısı
        küçük olduğundan maliyeti önemsizdir.

        Konum kazancı AÇIKÇA verilir. Bildirilmediğinde PyBullet'in varsayılanı
        düşük kalıyor ve servo hedefin 0.7 derece gerisinde dengeye oturuyordu;
        j4 ile TCP arasındaki 0.130 m kaldıraç bunu 2.5 mm'ye büyütüyordu —
        3.0 mm'lik hata bütçesinin %83'ü. Ölçüm günlüğü config/robot.yaml'da.
        """
        assert self._istemci is not None
        kazanc = float(ayarlar.al(self._robot_cfg, "hareket.konum_kazanci"))
        for indeks, aci, maks_hiz, maks_kuvvet in zip(
            self._eklem_indeksleri, hedef, self._maks_hizlar_rad_s, self._maks_kuvvetler
        ):
            self._istemci.setJointMotorControl2(
                bodyUniqueId=self._robot_kimligi,
                jointIndex=indeks,
                controlMode=pb.POSITION_CONTROL,
                targetPosition=aci,
                force=maks_kuvvet,
                maxVelocity=maks_hiz * hiz_olcegi,
                positionGain=kazanc,
            )

    def _hiz_olcegini_coz(self, hiz_olcegi: float | None) -> float:
        if hiz_olcegi is None:
            return float(ayarlar.al(self._robot_cfg, "hareket.varsayilan_hiz_olcegi"))
        return float(hiz_olcegi)

    def _dogru_uzerinde_ornekle(self, baslangic: Poz, hedef: Poz) -> list[Poz]:
        """Düz çizgiyi ayar dosyasındaki adım aralığıyla ara noktalara böler."""
        adim_m = float(ayarlar.al(self._robot_cfg, "hareket.dogrusal_adim_m"))
        mesafe_m = baslangic.konum_farki_m(hedef)
        adet = max(1, int(math.ceil(mesafe_m / adim_m)))

        noktalar: list[Poz] = []
        for sira in range(1, adet + 1):
            oran = sira / adet
            konum = tuple(
                bas + (son - bas) * oran
                for bas, son in zip(baslangic.konum_m, hedef.konum_m)
            )
            # Yönelim ara noktalarda hedefe eşitlenir; yaklaşma hareketlerinde
            # uç yönelimi zaten sabittir.
            noktalar.append(Poz(konum_m=konum, yonelim_quat=hedef.yonelim_quat))
        return noktalar

    def _ters_kinematik(
        self,
        hedef_poz_robot_tabaninda: Poz,
        tohum_acilar: Sequence[float] | None = None,
        hareket_denemesi: bool = True,
    ) -> list[float]:
        """Hedef poz için eklem açılarını çözer.

        hareket_denemesi=False ise çağrı saf sorgudur: hedef erişilemez
        çıkarsa IKCozumsuz yine yükseltilir ama sürücü durumu bozulmaz.
        Kol yerinden oynamamıştır; "bu poz çözülemiyor" cevabı bir arıza
        değil, sorulan sorunun cevabıdır.

        tohum_acilar verilirse çözücü oradan başlatılır. Kartezyen yollarda
        her ara nokta bir öncekinin çözümünden tohumlanır; böylece yol boyunca
        tek bir duruş ailesinde kalınır. Ölçülen duruştan tohumlamak, yol
        ortasında çözümün başka bir dala atlamasına ve kolun savrulmasına
        yol açabilir.
        """
        assert self._istemci is not None
        flans_hedefi = self._ofseti_dus(hedef_poz_robot_tabaninda)
        hedef_dunyada = self._tabandan_dunyaya(flans_hedefi)

        if tohum_acilar is None:
            tohum_acilar, _ = self._eklem_durumlari()

        if self._kol_geometrisi is not None:
            hedef_eklem = self._analitik_cozum(flans_hedefi, tohum_acilar)
        else:
            hedef_eklem = self._sayisal_cozum(hedef_dunyada, tohum_acilar)

        if hedef_eklem is None:
            sapma_m = sapma_rad = float("inf")
        else:
            # KONTROL TCP ÜZERİNDEN YAPILIR, FLANŞ ÜZERİNDEN DEĞİL.
            # 2026-09-05'te (Faz 8) düzeltildi. Eskiden flanşa bakılıyordu ve
            # bu, uç ofseti uzadıkça büyüyen gizli bir tavan yaratıyordu:
            # flanştaki açı hatası ofset boyunca kaldıraçla ucun konumuna
            # yansıyor. Yapısal tavan kabul_mesafesi_m + |ofset| * kabul_acisi_rad
            # idi; 60 mm'lik tornavida ucunda 2.2 mm (3.0 mm bütçenin %73'ü),
            # 200 mm'lik bir tutkal memesinde 5.0 mm — bütçenin tamamından
            # büyük. Modülerlik (config/tools/) bu düzeltmeyi isteğe bağlı
            # olmaktan çıkardı: ofset artık ayar dosyasından değişiyor.
            sapma_m, sapma_rad = self._cozum_hatasi(
                hedef_eklem, self._tabandan_dunyaya(hedef_poz_robot_tabaninda)
            )

        kabul_m = float(ayarlar.al(self._robot_cfg, "ik.kabul_mesafesi_m"))
        kabul_rad = float(ayarlar.al(self._robot_cfg, "ik.kabul_acisi_rad"))
        if hedef_eklem is None or sapma_m > kabul_m or sapma_rad > kabul_rad:
            # Durum bozulması ve HATA logu yalnız gerçek bir hareket
            # denemesine aittir. Saf sorguda kol yerinden oynamamıştır ve
            # çağıran taraf (ör. app/kinematik_olcum.py) bu cevabı binlerce
            # kez alıp kendisi sayar; her birine hata satırı basmak gerçek
            # arızaları gürültüde boğar.
            if hareket_denemesi:
                self._durum = DurumKodu.HATA
                loglama.hata(
                    _kayitci,
                    "ik_cozumsuz",
                    konum_m=hedef_poz_robot_tabaninda.konum_m,
                    sapma_m=sapma_m,
                    sapma_rad=sapma_rad,
                    kabul_m=kabul_m,
                    kabul_rad=kabul_rad,
                )
            if hedef_eklem is None:
                raise IKCozumsuz(
                    "hedef erisilemiyor: kapali form cozum uretmedi "
                    "(alet ekseni kol duzleminin disinda, erisim disinda "
                    "ya da butun dallar eklem limitlerinin disinda)"
                )
            raise IKCozumsuz(
                f"hedef erisilemiyor: konum sapmasi {sapma_m:.4f} m (sinir {kabul_m:.4f}), "
                f"yonelim sapmasi {sapma_rad:.4f} rad (sinir {kabul_rad:.4f})"
            )

        # Kırpma sonrası limit ihlali kalamaz; ayrıca kontrol edilmez.
        return hedef_eklem

    def _analitik_cozum(
        self, flans_hedefi_tabanda: Poz, tohum_acilar: Sequence[float]
    ) -> list[float] | None:
        """Kapalı form çözüm. Ya doğru cevabı verir ya hedefin erişilemez
        olduğunu söyler; "çözücü pes etti" diye üçüncü bir hâl yoktur.

        Dönen dallar tohuma yakınlığa göre sıralıdır; en yakını seçmek kolun
        ardışık hareketlerde aynı duruş ailesinde kalmasını sağlar.
        """
        assert self._kol_geometrisi is not None
        cozumler = analitik.ters(
            self._kol_geometrisi,
            flans_hedefi_tabanda,
            limitler_rad=self.eklem_limitleri_rad(),
            tohum_acilar_rad=tohum_acilar,
        )
        return list(cozumler[0]) if cozumler else None

    def _sayisal_cozum(
        self, hedef_dunyada: Poz, tohum_acilar: Sequence[float]
    ) -> list[float]:
        """PyBullet'in sönümlü en küçük kareler çözücüsü — yedek yol.

        Kendi kolumuz için kullanılmaz (kapalı formu var). Duruyor ki hazır
        bir URDF ile (ör. eski KUKA iiwa) karşılaştırma koşusu yapılabilsin;
        PROJE.md §3'teki %47.5 çözümsüzlük ölçümü bu yolla alınmıştı.

        Limitler çözücüye kısıt olarak verilmez. Ölçüldü: PyBullet'in limit
        kısıtlı (null-space) IK'i ~1.8 mm'de tıkanıyor, kısıtsız çözüm
        ~0.09 mm'ye iniyor.
        """
        self._ikizi_esitle(tohum_acilar)
        assert self._kinematik_istemci is not None
        cozum = self._kinematik_istemci.calculateInverseKinematics(
            self._kinematik_robot,
            self._uc_link_indeksi,
            targetPosition=hedef_dunyada.konum_m,
            targetOrientation=hedef_dunyada.yonelim_quat,
            maxNumIterations=int(ayarlar.al(self._robot_cfg, "ik.maks_iterasyon")),
            residualThreshold=float(ayarlar.al(self._robot_cfg, "ik.kalinti_esigi_m")),
        )
        return self._limitlere_oturt(
            [float(aci) for aci in cozum[: len(self._eklem_indeksleri)]], tohum_acilar
        )

    @staticmethod
    def _geometri_ayardan(robot_cfg: dict[str, Any]) -> "analitik.KolGeometrisi | None":
        """Kapalı form çözücünün geometrisi — bildirilmemişse sayısala düşülür.

        Bildirim ayar dosyasında AÇIKÇA durur (robot.tasarim_dosyasi). Sessiz
        bir varsayılan olsaydı, başka bir URDF yüklendiğinde çözücü yanlış bir
        geometriyle cevap üretir ve bu hiçbir yerde görünmezdi.
        """
        yol = ayarlar.varsa(robot_cfg, "robot.tasarim_dosyasi")
        if yol is None:
            return None
        return analitik.KolGeometrisi.ayardan(ayarlar.yukle(str(yol)))

    def _limitlere_oturt(
        self, cozum: list[float], tohum_acilar: Sequence[float]
    ) -> list[float]:
        """Çözümü eklem limitlerinin içine alır.

        Döner eklemlerde bir açıya 2*pi eklemek aynı fiziksel duruşu verir;
        limit dışı kalan açı böyle bir eşdeğerle limite sokulabilir. Eşdeğer
        seçilirken **tohuma en yakın** olan alınır: aksi hâlde bilek, aynı
        duruşa varmak için 360 derece dönmek zorunda kalır ve kol savrulur.

        Hiçbir eşdeğer limite girmiyorsa açı kırpılır; çözümün gerçekten işe
        yarayıp yaramadığına çağıran taraf ileri kinematikle karar verir.
        """
        oturtulmus: list[float] = []
        for aci, tohum, alt, ust, doner in zip(
            cozum,
            tohum_acilar,
            self._alt_limitler_rad,
            self._ust_limitler_rad,
            self._eklem_doner_mi,
        ):
            adaylar = [aci]
            if doner:
                adaylar += [aci - 2.0 * math.pi, aci + 2.0 * math.pi]

            limit_icinde = [aday for aday in adaylar if alt <= aday <= ust]
            if limit_icinde:
                oturtulmus.append(min(limit_icinde, key=lambda a: abs(a - tohum)))
            else:
                en_yakin = min(adaylar, key=lambda a: abs(a - tohum))
                oturtulmus.append(min(max(en_yakin, alt), ust))
        return oturtulmus

    def _cozum_hatasi(
        self, eklem_acilari: list[float], hedef_tcp_dunyada: Poz
    ) -> tuple[float, float]:
        """IK çözümünün UCU ile hedef uç arasındaki konum ve açı farkı.

        KARŞILAŞTIRMA TCP ÜZERİNDENDİR. Flanş üzerinden yapıldığında ölçülen
        şey önemli olan şey değildi: flanştaki açı hatası uç ofseti boyunca
        kaldıraçla büyüyor ve asıl sapma ucun sapmasıdır.

        PyBullet'in IK'i çözüm bulamadığında da bir sonuç döndürür; erişilemez
        hedefi ancak bu kontrol yakalar.

        Hesap kinematik ikiz üzerinde yapılır: çözüm duruşuna orada gidilir,
        canlı sahnedeki kol yerinden oynamaz.
        """
        assert self._kinematik_istemci is not None
        self._ikizi_esitle(eklem_acilari)
        cozum_durumu = self._kinematik_istemci.getLinkState(
            self._kinematik_robot, self._uc_link_indeksi, computeForwardKinematics=True
        )

        flans_pozu = Poz(konum_m=tuple(cozum_durumu[4]), yonelim_quat=tuple(cozum_durumu[5]))
        tcp_pozu = self._ofseti_ekle(flans_pozu)
        return (
            tcp_pozu.konum_farki_m(hedef_tcp_dunyada),
            tcp_pozu.aci_farki_rad(hedef_tcp_dunyada),
        )

    def _limit_kontrolu(self, hedef: list[float]) -> None:
        for ad, aci, alt, ust in zip(
            self._eklem_adlari, hedef, self._alt_limitler_rad, self._ust_limitler_rad
        ):
            if aci < alt or aci > ust:
                self._durum = DurumKodu.HATA
                loglama.hata(
                    _kayitci, "limit_ihlali", eklem=ad, istenen_rad=aci, alt=alt, ust=ust
                )
                raise LimitIhlali(
                    f"{ad} limit disinda: {aci:.4f} rad, izin verilen [{alt:.4f}, {ust:.4f}]"
                )

    def _hedefte_mi(self) -> bool:
        """Aktif hedefe varıldı mı? Ölçüt hedefin cinsine göre değişir.

        Ara noktalarda sükûnet aranmaz: yol akıcı kalsın diye kol yaklaşınca
        bir sonrakine geçilir. Yalnızca son hedefte kolun durması beklenir.
        Kartezyen hareketlerde ölçüt ucun pozudur, ters kinematiğin ürettiği
        eklem açıları değil; ikisini birden aramak gereksiz sıkı olur.
        """
        acilar, hizlar = self._eklem_durumlari()
        sukunet_esigi = float(ayarlar.al(self._robot_cfg, "hareket.sukunet_hiz_esigi_rad_s"))
        if any(abs(hiz) > sukunet_esigi for hiz in hizlar):
            return False

        if self._hedef_poz_robot_tabaninda is not None:
            konum_tolerans_m = float(ayarlar.al(self._robot_cfg, "hareket.konum_tolerans_m"))
            aci_tolerans_rad = float(
                ayarlar.al(self._robot_cfg, "hareket.yonelim_tolerans_rad")
            )
            uc = self._uc_pozu()
            if uc.konum_farki_m(self._hedef_poz_robot_tabaninda) > konum_tolerans_m:
                return False
            return uc.aci_farki_rad(self._hedef_poz_robot_tabaninda) <= aci_tolerans_rad

        if self._hedef_eklem_acilari_rad is not None:
            eklem_tolerans = float(ayarlar.al(self._robot_cfg, "hareket.eklem_tolerans_rad"))
            return all(
                abs(anlik - hedef) <= eklem_tolerans
                for anlik, hedef in zip(acilar, self._hedef_eklem_acilari_rad)
            )

        return True

    def _yolu_sifirla(self) -> None:
        """Varsa yürüyen kartezyen yolu iptal eder."""
        self._yol = []
        self._yol_indeksi = 0
        self._yol_son_cozum = None

    def _zaman_asimi_doldu(self) -> bool:
        sinir_s = float(ayarlar.al(self._robot_cfg, "hareket.zaman_asimi_s"))
        return (self._sim_zamani_s - self._komut_baslangic_s) > sinir_s

    def _hareketi_sonlandir(self, durum: DurumKodu) -> None:
        """Aktif hareketi kapatır.

        Hata ile sonlanıyorsa kol olduğu yerde tutulur. Aksi hâlde motorlar
        son verilen (ve hatalı olduğu anlaşılan) hedefe sürmeye devam eder;
        hatayı fark edip kolu yürümeye bırakmak kabul edilemez.
        """
        self._hareket_var = False
        self._yolu_sifirla()
        self._durum = durum
        if durum is not DurumKodu.HAZIR:
            acilar, _ = self._eklem_durumlari()
            self._hedef_eklem_acilari_rad = list(acilar)
            self._hedef_poz_robot_tabaninda = None
            self._motor_hedefi_gonder(list(acilar), self._hiz_olcegi)

    # --- simülasyon ilerletme -------------------------------------------

    def _ilerlet(self) -> None:
        """Simülasyonu duvar saatiyle uyumlu biçimde ilerletir.

        gercek_zamanli kapalıysa her çağrıda tek adım atılır — testler böylece
        hızlı ve belirlenimci koşar.
        """
        if self._istemci is None:
            return

        if not self._gercek_zamanli:
            self._tek_adim()
            return

        simdi = time.monotonic()
        if self._son_duvar_saati_s is None:
            self._son_duvar_saati_s = simdi
            self._tek_adim()
            return

        gecen_s = simdi - self._son_duvar_saati_s
        self._son_duvar_saati_s = simdi
        # Yakalama adımı sınırlanır. Sınırsız bırakılırsa yavaş bir yoklama
        # daha çok adım attırır, bu da bir sonraki yoklamayı daha da
        # yavaşlatır ve simülasyon kısır döngüye girer. Sınıra takılınca
        # sim zamanı duvar saatinin gerisinde kalır; doğru davranış budur.
        adim_sayisi = min(
            max(1, int(gecen_s / self._sim_adim_s)),
            int(ayarlar.al(self._hucre_cfg, "simulasyon.azami_yakalama_adimi")),
        )
        for _ in range(adim_sayisi):
            self._tek_adim()

    def _tek_adim(self) -> None:
        assert self._istemci is not None
        self._istemci.stepSimulation()
        self._sim_zamani_s += self._sim_adim_s
        self._yolu_ilerlet()

    def _yolu_ilerlet(self) -> None:
        """Kartezyen yolun sırası gelen ara noktasını komutlar.

        İlerleme sim zamanına bağlıdır, bitti_mi() ne sıklıkla çağrıldığına
        değil. Aksi hâlde kamera yavaş çizdiğinde hareket de yavaşlar ve
        zaman aşımına düşer.
        """
        if not self._yol or not self._hareket_var:
            return

        adim_m = float(ayarlar.al(self._robot_cfg, "hareket.dogrusal_adim_m"))
        gecen_s = self._sim_zamani_s - self._yol_baslangic_s
        istenen_indeks = min(
            len(self._yol) - 1, int(gecen_s * self._yol_hizi_m_s / adim_m)
        )
        if istenen_indeks <= self._yol_indeksi:
            return

        # Kol komutlanan noktanın çok gerisinde kaldıysa yol takip edilemiyor
        # demektir; sessizce sürüklenmek yerine hata verilir.
        geri_kalma_m = self._uc_pozu().konum_farki_m(self._yol[self._yol_indeksi])
        azami_geri_kalma_m = float(
            ayarlar.al(self._robot_cfg, "hareket.dogrusal_ara_tolerans_m")
        )
        if geri_kalma_m > azami_geri_kalma_m:
            loglama.hata(
                _kayitci,
                "yol_takip_edilemedi",
                geri_kalma_m=geri_kalma_m,
                sinir_m=azami_geri_kalma_m,
            )
            self._hareketi_sonlandir(DurumKodu.HATA)
            return

        self._yol_indeksi = istenen_indeks
        try:
            cozum = self._ters_kinematik(
                self._yol[self._yol_indeksi], tohum_acilar=self._yol_son_cozum
            )
        except IKCozumsuz:
            self._hareketi_sonlandir(DurumKodu.HATA)
            return
        self._yol_son_cozum = cozum
        self._eklem_hedefi_uygula(cozum, self._hiz_olcegi, zamani_sifirla=False)

    # --- çerçeve dönüşümleri ---------------------------------------------

    def _uc_pozu(self) -> Poz:
        """TCP pozu, robot tabanı çerçevesinde (uç ofseti uygulanmış)."""
        return self._dunyadan_tabana(self._ofseti_ekle(self._flans_dunyada()))

    def _flans_pozu(self) -> Poz:
        """tool0'ın pozu, robot tabanı çerçevesinde. Uç ofseti UYGULANMAZ.

        Alet değişse de bu poz değişmez; flanşa cıvatalanan kamera braketi
        bunu kullanır (driver/base.py, RobotDurumu açıklaması).
        """
        return self._dunyadan_tabana(self._flans_dunyada())

    def _flans_dunyada(self) -> Poz:
        assert self._istemci is not None
        durum = self._istemci.getLinkState(
            self._robot_kimligi, self._uc_link_indeksi, computeForwardKinematics=True
        )
        return Poz(konum_m=tuple(durum[4]), yonelim_quat=tuple(durum[5]))

    def _ofseti_ekle(self, flans_pozu: Poz) -> Poz:
        return cerceveler.carp(flans_pozu, self._uc_ofseti)

    def _ofseti_dus(self, tcp_pozu: Poz) -> Poz:
        """TCP hedefinden flanş hedefini çıkarır (ofsetin tersi uygulanır)."""
        return cerceveler.carp(tcp_pozu, cerceveler.ters(self._uc_ofseti))

    def _tabandan_dunyaya(self, poz_robot_tabaninda: Poz) -> Poz:
        return cerceveler.carp(self._robot_tabani_dunyada(), poz_robot_tabaninda)

    def _dunyadan_tabana(self, poz_dunyada: Poz) -> Poz:
        return cerceveler.cerceveye_al(poz_dunyada, self._robot_tabani_dunyada())

    def _robot_tabani_dunyada(self) -> Poz:
        return self._poz_ayardan(ayarlar.al(self._hucre_cfg, "hucre.robot_tabani_dunyada"))

    # --- küçük yardımcılar ------------------------------------------------

    def _eklem_durumlari(self) -> tuple[tuple[float, ...], tuple[float, ...]]:
        assert self._istemci is not None
        durumlar = self._istemci.getJointStates(self._robot_kimligi, self._eklem_indeksleri)
        return (
            tuple(float(durum[0]) for durum in durumlar),
            tuple(float(durum[1]) for durum in durumlar),
        )

    @staticmethod
    def _ofset_ayardan() -> Poz:
        """Başlangıç uç ofseti: SIFIR, yani TCP flanşla çakışır.

        Ofset artık robotun tarifinden GELMEZ. Tornavida ucu robotun bir
        özelliği değildir — aynı kola yarın vantuz takılacaktır — bu yüzden
        config/tools/*.yaml'da durur ve common/fabrika.py yükler. Sürücü
        aleti tanımaz, yalnız kendisine söylenen ofseti uygular.
        """
        return Poz(konum_m=(0.0, 0.0, 0.0), yonelim_quat=(0.0, 0.0, 0.0, 1.0))

    @staticmethod
    def _poz_ayardan(poz_cfg: dict[str, Any]) -> Poz:
        return Poz.rpy_den(ayarlar.al(poz_cfg, "konum_m"), ayarlar.al(poz_cfg, "rpy_rad"))

    @staticmethod
    def _urdf_yolunu_coz(kaynak: str, yol: str) -> str:
        if kaynak == _KAYNAK_PYBULLET_DATA:
            return yol  # arama yoluna pybullet_data eklendi
        if kaynak == _KAYNAK_DEPO:
            return str(ayarlar.DEPO_KOKU / yol)
        raise SurucuHatasi(f"bilinmeyen urdf kaynagi: {kaynak}")

    def _baglanti_kontrolu(self) -> None:
        if self._istemci is None:
            raise SurucuHatasi("surucu bagli degil; once baglan() cagirilmali")
