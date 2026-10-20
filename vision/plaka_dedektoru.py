"""Delikli plaka dedektörü — klasik OpenCV.

Detector arayüzünün ilk uygulaması. Görüntüden plakayı ve delikleri bulur,
her birini dünya koordinatına taşıyıp Tespit olarak döndürür.

İki kural bu dosyanın biçimini belirledi (PROJE.md §4):

  - Dönen hiçbir şeyde piksel yok. Piksel bu modülün içinde kalır.
  - Burada robotun ne yapacağına dair bilgi yok. Hangi deliğe gidileceği,
    hangi sırayla gidileceği bu modülün konusu değildir.

Dedektörün parçayı tanıması ise gereklidir ve serbesttir: ne aradığını
bilmeyen dedektör olmaz. Parça ölçüleri config/parts/*.yaml'dan gelir.

TASARIM NOTU — neden delik konumları plaka konturundan türetilmiyor:
Plaka 6 mm kalındır. Eğik bakışta yan duvarı da siluete girer ve kontur uzak
kenarda ~2.5 mm dışarı kayar. Bu yanlılık plakadan deliklere taşınmasın diye
plaka konturu yalnızca "nerede delik arayayım" maskesi olarak kullanılır;
her delik kendi ışınıyla, bağımsız olarak dünyaya taşınır.
"""

from __future__ import annotations

import logging
import math
from typing import Any, NamedTuple, Optional

import cv2
import numpy as np

from common import ayarlar
from common import log as loglama
from driver.base import Poz
from driver.camera import IcParametreler, Kare
from vision import projeksiyon
from vision.detector import (
    DURUM_BOS,
    DURUM_DOLU,
    DURUM_HATALI,
    TIP_DELIK,
    TIP_PARCA,
    DedektorHatasi,
    Detector,
    Tespit,
)
from vision.tani import DelikElemesi, Tani

_kayitci = logging.getLogger(__name__)

_DUZLEM_DIP = "dip"
_DUZLEM_AGIZ = "agiz"

_ESIKLEME_OTSU = "otsu"


class _PlakaAramasi(NamedTuple):
    """Plaka aramasının sonucu — bulunan kutu ve aramanın kendisi.

    elenen_kutu, kutu None iken doludur: alan süzgecine takılan EN BÜYÜK
    kontur. İkisi aynı anda dolu olmaz.
    """

    kutu: Optional[np.ndarray]
    plaka_adayi_sayisi: int
    elenen_kutu: Optional[np.ndarray]


def _bos_eleme() -> DelikElemesi:
    """Delik aramasının hiç başlamadığı hâl — yüzey parlaklığı ölçülemedi."""
    return DelikElemesi(
        kontur=0, alan_disi=0, kirpilan=0, merkez_yok=0,
        projeksiyon_hatasi=0, kabul=0,
    )


class _DelikAramasi(NamedTuple):
    """Delik aramasının sonucu — bulunanlar VE elenenler.

    `_PlakaAramasi`'nın ikizi ve aynı sebeple var: arama kendini
    raporlamazsa "neden bulunamadı" sorusunun cevabı fonksiyonun içinde
    kalır. Faz 18 PR 6a'ya kadar dört eleme kapısının üçü hiçbir iz
    bırakmıyordu.
    """

    tespitler: list
    eleme: DelikElemesi


class PlakaDedektoru(Detector):
    """Açık renkli plaka üzerindeki koyu delikleri bulan klasik dedektör."""

    def __init__(
        self,
        vision_cfg: dict[str, Any],
        parca_cfg: dict[str, Any],
        hucre_cfg: dict[str, Any],
    ) -> None:
        # Üç ayar üç ayrı soruyu cevaplar ve karıştırılmazlar:
        #   vision_cfg  ALGILAMA eşikleri (nasıl bakılır)
        #   parca_cfg   parçanın FİZİKSEL ölçüleri (ne aranır) — yalnız
        #               parca.* okunur, simulasyon.* bölümüne BAKILMAZ
        #   hucre_cfg   çalışma yüzeyinin yüksekliği (nereye bakılır)
        self._cfg = vision_cfg
        self._parca_cfg = parca_cfg
        self._hucre_cfg = hucre_cfg

        self._izdusum_duzlemi = str(
            ayarlar.al(vision_cfg, "dedektor.delik.izdusum_duzlemi")
        )
        if self._izdusum_duzlemi not in (_DUZLEM_DIP, _DUZLEM_AGIZ):
            raise DedektorHatasi(
                f"bilinmeyen delik izdusum duzlemi: {self._izdusum_duzlemi}"
            )

        # Eşikleme yöntemi tek seçenekli ama ayardan DOĞRULANIR. Okunmasaydı
        # 'esikleme: adaptif' yazan biri sessizce Otsu ile koşar ve ayarın
        # yalan söylediğini ancak sonuçlar tutmayınca anlardı.
        self._esikleme = str(ayarlar.al(vision_cfg, "dedektor.plaka.esikleme"))
        if self._esikleme != _ESIKLEME_OTSU:
            raise DedektorHatasi(
                f"bilinmeyen plaka esikleme yontemi: {self._esikleme}"
            )

    # --- arayüz ----------------------------------------------------------

    def bul(
        self,
        kare: Kare,
        ic_parametreler: IcParametreler,
        kamera_pozu_dunyada: Poz,
    ) -> list[Tespit]:
        """Detector sözleşmesi — tanıyı atan ince sarmalayıcı.

        Asıl yol `bul_ve_tani`. Tanı isteğe bağlı bir yetenek olduğu için
        (vision/tani.py) arayüz metodu sade kalıyor.
        """
        return self.bul_ve_tani(kare, ic_parametreler, kamera_pozu_dunyada)[0]

    def bul_ve_tani(
        self,
        kare: Kare,
        ic_parametreler: IcParametreler,
        kamera_pozu_dunyada: Poz,
    ) -> tuple[list[Tespit], Tani]:
        """Tespitleri ve karenin teşhis sayılarını birlikte üretir.

        Tanı ÜRETİLİR AMA HİÇBİR KARARA GİRMEZ (Faz 18 PR 4). Buradan dönen
        `Tani` yalnız operatör ekranına gider; tek bir eşiği, elemeyi ya da
        sınıflandırmayı beslemez. Kararın değişmemesi, §3 rakamlarının bit
        düzeyinde kıpırdamamasının da sebebidir.
        """
        if kare.renk is None or kare.renk.size == 0:
            raise DedektorHatasi("bos kare")

        gri = cv2.cvtColor(kare.renk, cv2.COLOR_BGR2GRAY)
        ust_yuzey_z = self._ust_yuzey_yuksekligi_m()

        # Ölçek: bir pikselin plaka yüzeyinde kaç metreye denk geldiği. Bütün
        # boyut eşikleri buradan türetilir; ayarda piksel yazmıyoruz.
        olcek_m = projeksiyon.piksel_basina_metre(
            ic_parametreler, kamera_pozu_dunyada, ust_yuzey_z
        )

        arama = self._plakayi_bul(gri, olcek_m)
        plaka_kutusu = arama.kutu
        tespitler: list[Tespit] = []

        if plaka_kutusu is not None:
            tespitler.append(
                self._plaka_tespiti(
                    plaka_kutusu, ic_parametreler, kamera_pozu_dunyada, ust_yuzey_z
                )
            )
        elif not bool(ayarlar.al(self._cfg, "dedektor.plaka.bulunamazsa_tum_goruntu")):
            # Delik hiç aranmayacak; tanı yine de üretilir. Operatörün
            # sayılara en çok ihtiyaç duyduğu an tam olarak budur.
            return tespitler, self._tani_uret(
                gri, None, arama, olcek_m, ic_parametreler,
                kamera_pozu_dunyada, ust_yuzey_z,
            )

        maske = self._delik_arama_maskesi(gri.shape, plaka_kutusu, olcek_m)
        # Parlaklık REFERANSI arama bölgesinden AYRI bir maskeden gelir:
        # arama maskesi kenardaki deliği kırpmamak için plakanın dışına
        # bilerek taşıyor (`maske_payi_delik_capi_kati`), ama oradaki koyu
        # masa yüzeyin parlaklığını tarif etmez.
        referans_maske = self._plaka_maskesi(gri.shape, plaka_kutusu)
        # Yüzey parlaklığı `_delikleri_bul`dan BURAYA taşındı: tanının
        # bildirdiği sayı, dedektörün fiilen kullandığı sayı olmalı.
        # Argüman kimliği ve çağrı sırası korundu — arama maskesi, referans
        # maske değil (aşağıdaki iki kullanım için gerekçesi orada).
        yuzey_parlakligi = self._yuzey_parlakligi(gri, maske)
        delik_aramasi = self._delikleri_bul(
            gri, maske, referans_maske, yuzey_parlakligi, olcek_m,
            ic_parametreler, kamera_pozu_dunyada, ust_yuzey_z,
        )
        tespitler.extend(delik_aramasi.tespitler)

        # KARE BAŞINA TEK ÖZET SATIRI (Faz 18 PR 6a). Aday başına satır
        # yazmak günlüğü kullanılamaz hâle getirirdi: bozulmamış sahnede
        # bile kare başına onlarca leke eleniyor. Toplamlar ise elemenin
        # hangi KAPIDA yoğunlaştığını tek bakışta söylüyor.
        eleme = delik_aramasi.eleme
        loglama.olay(
            _kayitci, "delik_elemesi",
            kontur=eleme.kontur,
            alan_disi=eleme.alan_disi,
            kirpilan=eleme.kirpilan,
            merkez_yok=eleme.merkez_yok,
            projeksiyon_hatasi=eleme.projeksiyon_hatasi,
            kabul=eleme.kabul,
        )

        return tespitler, self._tani_uret(
            gri, referans_maske, arama, olcek_m, ic_parametreler,
            kamera_pozu_dunyada, ust_yuzey_z, yuzey_parlakligi, eleme,
        )

    # --- plaka -----------------------------------------------------------

    def _plakayi_bul(self, gri: np.ndarray, olcek_m: float) -> "_PlakaAramasi":
        """Plakanın köşe noktalarını (4x2 piksel) arar ve ARAMAYI raporlar.

        Plaka masadan açık renklidir; Otsu iki kümeyi ayırır.

        Bulunamadığında eskiden yalnız None dönüyordu ve alan süzgecine
        takılan en büyük kontur sessizce atılıyordu. Oysa operatörün beyan
        hatasını gösteren tek kanıt odur: plaka boyu 0.12 yerine 12 yazılınca
        beklenen alan 10000 kat büyür, gerçek plaka süzgece takılır ve
        sistem "plaka yok" demekten başka bir şey söyleyemez
        (arayuz/form.py:17-19). Aday artık atılmıyor, tanıya geçiyor.
        """
        _, ikili = cv2.threshold(gri, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        konturlar, _ = cv2.findContours(ikili, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not konturlar:
            return _PlakaAramasi(None, 0, None)

        boyut_m = ayarlar.al(self._parca_cfg, "parca.govde.boyut_m")
        beklenen_alan_px = (float(boyut_m[0]) / olcek_m) * (float(boyut_m[1]) / olcek_m)
        asgari = beklenen_alan_px * float(
            ayarlar.al(self._cfg, "dedektor.plaka.asgari_alan_orani")
        )
        azami = beklenen_alan_px * float(
            ayarlar.al(self._cfg, "dedektor.plaka.azami_alan_orani")
        )

        uygun = [k for k in konturlar if asgari <= cv2.contourArea(k) <= azami]
        if not uygun:
            _kayitci.debug("plaka konturu bulunamadi (aday %d)", len(konturlar))
            elenen = max(konturlar, key=cv2.contourArea)
            return _PlakaAramasi(
                None, 0, cv2.boxPoints(cv2.minAreaRect(elenen))
            )

        en_buyuk = max(uygun, key=cv2.contourArea)
        return _PlakaAramasi(
            cv2.boxPoints(cv2.minAreaRect(en_buyuk)), len(uygun), None
        )

    def _plaka_tespiti(
        self,
        kose_pikselleri: np.ndarray,
        ic_parametreler: IcParametreler,
        kamera_pozu_dunyada: Poz,
        ust_yuzey_z: float,
    ) -> Tespit:
        """Plaka pozunu dünya çerçevesinde üretir.

        Açı, OpenCV'nin minAreaRect açı gelenekleriyle uğraşmadan hesaplanır:
        dört köşe dünyaya taşınır, en uzun kenarın yönü yaw'ı verir. Böylece
        perspektif de doğru hesaba katılmış olur.
        """
        koseler_dunyada = [
            projeksiyon.duzleme_dusur(
                ic_parametreler, kamera_pozu_dunyada, kose, ust_yuzey_z
            )
            for kose in kose_pikselleri
        ]
        merkez = np.mean(np.array(koseler_dunyada), axis=0)

        en_uzun, en_uzun_boy = (1.0, 0.0), -1.0
        for indeks in range(4):
            bas = koseler_dunyada[indeks]
            son = koseler_dunyada[(indeks + 1) % 4]
            kenar = (son[0] - bas[0], son[1] - bas[1])
            boy = math.hypot(*kenar)
            if boy > en_uzun_boy:
                en_uzun, en_uzun_boy = kenar, boy

        yaw = math.atan2(en_uzun[1], en_uzun[0])
        # Plaka dikdörtgeni 180 derecede simetriktir; yaw yarım tura indirgenir
        # ki gerçek değerle karşılaştırma anlamlı olsun.
        yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0

        return Tespit(
            tip=TIP_PARCA,
            poz_dunyada=Poz.rpy_den(merkez, [0.0, 0.0, yaw]),
            guven=1.0,
            nitelikler={
                "uzun_kenar_m": en_uzun_boy,
                # Dört köşe DÜNYA çerçevesinde bildirilir — piksel değil,
                # yani dosya başındaki "dönen hiçbir şeyde piksel yok"
                # kuralı duruyor. Zaten yukarıda hesaplanıyordu ve atılıyordu.
                #
                # Merkez+yaw+kenar uzunluklarından yeniden kurulan dikdörtgen
                # YETMEZ: o, dünya düzleminde kusursuz bir dikdörtgen olur.
                # Gerçek kontur ise köşeleri tek tek ışınla düşürülmüş
                # perspektif dörtgenidir ve operatörün önizlemeden alması
                # gereken bilgi tam olarak aradaki farktır — plaka çarpık mı
                # duruyor, bir köşesi kadrajdan taşıyor mu.
                "koseler_dunyada": tuple(
                    (float(kose[0]), float(kose[1]), float(kose[2]))
                    for kose in koseler_dunyada
                ),
                # Plaka pozu bilgilendirme içindir; delik konumları buradan
                # türetilmez (dosya başındaki tasarım notu).
                "delik_hesabinda_kullanilmaz": True,
            },
        )

    @staticmethod
    def _plaka_maskesi(
        boyut: tuple[int, int], plaka_kutusu: Optional[np.ndarray]
    ) -> np.ndarray:
        """Yalnız plakanın kapladığı bölge — GENİŞLETİLMEMİŞ.

        Arama maskesinden ayrı durmasının sebebi ölçüldü (2026-09-22):
        parlaklık alanı genişletilmiş maskeden hesaplandığında kenar
        bloklarının persentili masa ile plaka arasına düşüyor, eskiden TEK
        PARÇA olup alan süzgecine takılan koyu masa halkası PARÇALANIYOR ve
        parçalar delik boyutuna iniyordu. Bozulmamış sahnede 10 turda 13
        yanlış tespit çıktı (merkeze 63-65 mm, yani plakanın dışında;
        solidity 0.92, parlaklık oranı 0.76 — gerçek delikler 0.09 / 0.55).

        Arama bölgesi ile parlaklık referansının farklı şeyler olduğu
        buradan görüldü: biri "nereye bakayım", diğeri "yüzey ne kadar
        parlak". Plaka bulunamadıysa referans yoktur ve None döner.
        """
        if plaka_kutusu is None:
            return None
        maske = np.zeros(boyut, dtype=np.uint8)
        cv2.fillPoly(maske, [plaka_kutusu.astype(np.int32)], 255)
        return maske

    def _delik_arama_maskesi(
        self,
        boyut: tuple[int, int],
        plaka_kutusu: Optional[np.ndarray],
        olcek_m: float,
    ) -> np.ndarray:
        """Deliklerin aranacağı bölge. Plaka yoksa tüm görüntü."""
        maske = np.zeros(boyut, dtype=np.uint8)
        if plaka_kutusu is None:
            maske[:] = 255
            return maske

        cv2.fillPoly(maske, [plaka_kutusu.astype(np.int32)], 255)

        # Kenara denk gelen delik kırpılmasın diye maske biraz genişletilir.
        cap_m = float(ayarlar.al(self._parca_cfg, "parca.delikler.cap_m"))
        pay_px = int(
            round(
                (cap_m / olcek_m)
                * float(ayarlar.al(self._cfg, "dedektor.plaka.maske_payi_delik_capi_kati"))
            )
        )
        if pay_px > 0:
            cekirdek = cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (2 * pay_px + 1, 2 * pay_px + 1)
            )
            maske = cv2.dilate(maske, cekirdek)
        return maske

    # --- delikler --------------------------------------------------------

    def _delikleri_bul(
        self,
        gri: np.ndarray,
        maske: np.ndarray,
        referans_maske: Optional[np.ndarray],
        yuzey_parlakligi: float,
        olcek_m: float,
        ic_parametreler: IcParametreler,
        kamera_pozu_dunyada: Poz,
        ust_yuzey_z: float,
    ) -> "_DelikAramasi":
        # `yuzey_parlakligi` artık çağırandan geliyor (bkz. `bul_ve_tani`);
        # hesabı ve kullanımı değişmedi.
        if yuzey_parlakligi <= 0.0:
            return _DelikAramasi([], _bos_eleme())

        # Yüzey parlaklığı TEK SAYI DEĞİL, uzamsal bir alandır. Gerekçesi ve
        # ölçümü `_yuzey_parlaklik_alani` docstring'inde.
        cap_px = float(ayarlar.al(self._parca_cfg, "parca.delikler.cap_m")) / olcek_m
        pencere_px = cap_px * float(
            ayarlar.al(self._cfg, "dedektor.delik.parlaklik_penceresi_delik_capi_kati")
        )
        # Alan PLAKADAN ölçülür, arama bölgesinden değil. Plaka bulunamadıysa
        # referans yok; o durumda eski davranış (tek sayı) korunur.
        yuzey_alani = self._yuzey_parlaklik_alani(
            gri,
            maske if referans_maske is None else referans_maske,
            pencere_px,
            yuzey_parlakligi,
        )

        leke_esigi = yuzey_alani * float(
            ayarlar.al(self._cfg, "dedektor.delik.leke_esik_orani")
        )
        # `leke_esigi` artık dizi; karşılaştırma piksel piksel yayılıyor.
        lekeler = ((gri < leke_esigi) & (maske > 0)).astype(np.uint8) * 255
        # RETR_LIST, RETR_EXTERNAL değil: maske plakanın biraz dışına taştığı
        # için etrafındaki koyu masa, plakayı çevreleyen bir halka lekesi
        # oluşturuyor. RETR_EXTERNAL yalnız en dıştaki konturu alır ve
        # halkanın İÇİNDE kalan bütün delikleri düşürür. RETR_LIST hepsini
        # verir; halkayı zaten alan süzgeci eler.
        konturlar, _ = cv2.findContours(lekeler, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

        # Kırpılmış lekeleri elemek için arama bölgesinin bir piksellik kenarı
        # çıkarılır; bu bölgeye değen kontur eksik görülmüş demektir.
        ic_bolge = self._kirpilmamis_bolge(maske)

        cap_m = float(ayarlar.al(self._parca_cfg, "parca.delikler.cap_m"))
        beklenen_alan_px = math.pi * (cap_m / 2.0 / olcek_m) ** 2
        asgari_alan = beklenen_alan_px * float(
            ayarlar.al(self._cfg, "dedektor.delik.asgari_alan_orani")
        )
        azami_alan = beklenen_alan_px * float(
            ayarlar.al(self._cfg, "dedektor.delik.azami_alan_orani")
        )
        asgari_solidity = float(ayarlar.al(self._cfg, "dedektor.delik.asgari_solidity"))
        bos_orani = float(ayarlar.al(self._cfg, "dedektor.delik.bos_parlaklik_orani"))

        tespitler: list[Tespit] = []
        # DÖRT ELEME KAPISI DA SAYILIYOR (Faz 18 PR 6a). Üçü buraya kadar
        # hiçbir iz bırakmıyordu; kırpılma sayılıyordu ama DEBUG'a
        # yazıldığı için INFO ayarında hiç basılmıyordu. Sayaçlar hiçbir
        # eşiğe girmez, sıra ve koşullar da değişmedi -- eleme davranışı
        # birebir eskisi.
        alan_disi = 0
        kirpilan = 0
        merkez_yok = 0
        projeksiyon_hatasi = 0
        for kontur in konturlar:
            alan = cv2.contourArea(kontur)
            if not asgari_alan <= alan <= azami_alan:
                alan_disi += 1
                continue

            # Kırpılmış leke alan süzgecini GEÇER ve merkezi kayar; eleme
            # burada, alan kontrolünden hemen sonra yapılır.
            if self._kirpilmis(kontur, ic_bolge):
                kirpilan += 1
                continue

            solidity = self._solidity(kontur, alan)
            merkez_piksel = self._agirlik_merkezi(kontur)
            if merkez_piksel is None:
                merkez_yok += 1
                continue

            # Payda da YEREL: lekenin durduğu yerdeki yüzey parlaklığı. Tek
            # sayı kullanılsaydı gradyanın karanlık ucundaki DOLU delik, boş
            # sanılırdı — kol vidanın üstüne inerdi (§3'ün en pahalı hatası).
            ornek_x = min(max(int(round(merkez_piksel[0])), 0), gri.shape[1] - 1)
            ornek_y = min(max(int(round(merkez_piksel[1])), 0), gri.shape[0] - 1)
            yerel_yuzey = float(yuzey_alani[ornek_y, ornek_x])
            if yerel_yuzey <= 0.0:
                yerel_yuzey = yuzey_parlakligi
            parlaklik_orani = self._leke_parlakligi(gri, kontur) / yerel_yuzey
            durum = self._durum(parlaklik_orani, solidity, asgari_solidity, bos_orani)

            duzlem_z = self._duzlem_yuksekligi_m(durum, ust_yuzey_z)
            try:
                kesisim = projeksiyon.duzleme_dusur(
                    ic_parametreler, kamera_pozu_dunyada, merkez_piksel, duzlem_z
                )
            except projeksiyon.ProjeksiyonHatasi:
                # BU SATIR 6a'NIN CIKIS NOKTASIYDI: aday hiçbir iz
                # bırakmadan düşüyordu ve gerçek hücrede "delik neden
                # bulunamadı" sorusunun cevabı burada kayboluyordu.
                projeksiyon_hatasi += 1
                continue

            # Işın hangi düzlemle kesilirse kesilsin, BİLDİRİLEN nokta deliğin
            # AĞZIDIR: kol oraya inecek, sapma oraya göre ölçülecek. Kesişim
            # düzlemi yalnız doğru x-y'yi elde etmek için kullanılan bir araçtır;
            # onun z'sini dışarı sızdırmak, üst katmanın deliği yüzeyin altında
            # sanmasına yol açardı.
            konum_dunyada = (kesisim[0], kesisim[1], ust_yuzey_z)

            tespitler.append(
                Tespit(
                    tip=TIP_DELIK,
                    poz_dunyada=Poz(
                        konum_m=konum_dunyada, yonelim_quat=(0.0, 0.0, 0.0, 1.0)
                    ),
                    guven=self._guven(alan, beklenen_alan_px, solidity),
                    nitelikler={
                        "durum": durum,
                        "cap_m": 2.0 * math.sqrt(alan / math.pi) * olcek_m,
                        "solidity": solidity,
                        "parlaklik_orani": parlaklik_orani,
                        # Dairesellik yalnız TEŞHİS için bildirilir, eleme
                        # yapmaz ve kapatılamaz: kontur çevresi ayrıklaştırma
                        # yüzünden fazla ölçülür, kusursuz bir dairede bile
                        # 0.8'e düşer. Eskiden bunu açıp kapatan bir ayar
                        # vardı ama kod onu hiç okumuyordu; ayar silindi,
                        # davranış olduğu gibi bırakıldı.
                        "dairesellik": self._dairesellik(kontur, alan),
                    },
                )
            )
        # Buradaki DEBUG satırı kalktı: aynı sayı artık kare başına tek
        # özet satırında, INFO seviyesinde ve diğer üç kapıyla YAN YANA
        # yazılıyor (`bul_ve_tani`). Tek kapının tek başına raporlanması,
        # elemenin hangi kapıda yoğunlaştığını zaten söyleyemiyordu.
        return _DelikAramasi(
            tespitler,
            DelikElemesi(
                kontur=len(konturlar),
                alan_disi=alan_disi,
                kirpilan=kirpilan,
                merkez_yok=merkez_yok,
                projeksiyon_hatasi=projeksiyon_hatasi,
                kabul=len(tespitler),
            ),
        )

    # --- kırpılma ---------------------------------------------------------

    @staticmethod
    def _kirpilmamis_bolge(maske: np.ndarray) -> np.ndarray:
        """Arama bölgesinin, kenarı çıkarılmış hâli.

        borderValue=0 kasıtlı: aşınma görüntü sınırını da bölgenin kenarı
        sayar, böylece kadraj dışına taşan leke de yakalanır. Maske tüm
        görüntüyken (plaka bulunamadı dalı) tek kenar zaten budur.
        """
        cekirdek = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        return cv2.erode(maske, cekirdek, borderValue=0)

    @staticmethod
    def _kirpilmis(kontur: np.ndarray, ic_bolge: np.ndarray) -> bool:
        """Kontur arama bölgesinin kenarına değiyor mu — yani eksik mi görüldü.

        NEDEN GEREKLİ: kırpılmış leke mevcut süzgeçlerin İKİSİNİ DE geçer.
        Alan süzgeci `asgari_alan_orani: 0.30` olduğu için lekenin %63'ü
        kesilene kadar eleme yapmaz; solidity ise hiç eleme YAPAMAZ, çünkü
        daireyi düz bir kenarla kesince kalan parça yine dışbükeydir.
        Ölçüldü (0.542 mm/piksel, 12 mm delik = 22.1 piksel):

            kırpma   alan oranı   solidity   ağırlık merkezi kayması
             %27        0.735       0.979           1.08 mm
             %45        0.525       0.976           2.17 mm
             %63        0.306       0.959           3.36 mm   <- hâlâ geçiyor

        3.36 mm, §3'ün TOPLAM hata bütçesinin (3.0 mm) tamamıdır. Daha
        sinsisi: kayma eşleştiricinin `azami_artik_m` (3 mm) sınırının
        altında kaldığı sürece tespit geçerli bir inlier sayılır, oturtmayı
        içeriden bozar ve sapma istatistiğinde HİÇ görünmez.

        EŞİK YOK, olmamalı da. vision.yaml'ın başındaki kural piksel cinsinden
        eşik yazmayı yasaklıyor; buradaki soru zaten bir büyüklük sorusu
        değil: kontur bölgenin kenarına ya değer ya değmez. Teğet geçen
        (kırpılmamış) bir delik de elenir ama bedeli sıfırdır — kayması
        0.02 mm'dir ve tarama pozları yerleşim zarfının köşesinde bile
        89 piksel kenar payı bırakıyor (cell.yaml, tarama.pozlar), yani
        sağlam bir delik kenara zaten değmiyor.
        """
        noktalar = kontur.reshape(-1, 2)
        return bool(np.any(ic_bolge[noktalar[:, 1], noktalar[:, 0]] == 0))

    # --- ölçüm yardımcıları ----------------------------------------------

    # --- tanı -------------------------------------------------------------

    def _tani_uret(
        self,
        gri: np.ndarray,
        referans_maske: Optional[np.ndarray],
        arama: "_PlakaAramasi",
        olcek_m: float,
        ic_parametreler: IcParametreler,
        kamera_pozu_dunyada: Poz,
        ust_yuzey_z: float,
        yuzey_parlakligi: Optional[float] = None,
        delik_elemesi: Optional[DelikElemesi] = None,
    ) -> Tani:
        """Karenin teşhis sayılarını toplar. Hiçbir karara girmez.

        `yuzey_parlakligi` verilmezse (delik hiç aranmadıysa) tüm kareden
        ölçülür. Bu yol yalnız plaka bulunamadığında koşar, yani ölçüm
        yoluna hiç değmez.
        """
        if yuzey_parlakligi is None:
            yuzey_parlakligi = self._yuzey_parlakligi(
                gri, np.ones(gri.shape[:2], dtype=np.uint8)
            )

        kenarlar_m = None
        if arama.elenen_kutu is not None:
            kenarlar_m = self._kutu_kenarlari_m(
                arama.elenen_kutu, ic_parametreler, kamera_pozu_dunyada, ust_yuzey_z
            )

        return Tani(
            yuzey_parlakligi=float(yuzey_parlakligi),
            doygunluk_orani=self._doygunluk_orani(gri, referans_maske),
            olcek_m=float(olcek_m),
            plaka_bulundu=arama.kutu is not None,
            plaka_adayi_sayisi=arama.plaka_adayi_sayisi,
            en_buyuk_aday_kenarlari_m=kenarlar_m,
            # Delik hiç aranmadıysa None kalır: "aranmadı" ile "arandı,
            # hepsi elendi" ayrı şeyler.
            delik_elemesi=delik_elemesi,
        )

    def _doygunluk_orani(
        self, gri: np.ndarray, referans_maske: Optional[np.ndarray]
    ) -> float:
        """Plaka yüzeyinin ne kadarının doygunluğa dayandığı, 0..1.

        MASKE GENİŞLETİLMEMİŞ PLAKA MASKESİDİR, arama maskesi değil. Ayrım
        `_plaka_maskesi`de ölçülmüş: arama maskesi kenardaki deliği kırpmamak
        için plakanın dışına bilerek taşıyor ve oradaki koyu masa pikselleri,
        PLAKADAKİ ışığın kırpılıp kırpılmadığı hakkında hiçbir şey söylemez.
        Maske yoksa (plaka bulunamadı) tüm kareden ölçülür ve `plaka_bulundu`
        bunu söyler — sessizce sıfır döndürmek yalan olurdu.

        ÖLÇÜLEN KANAL `gri`dir, yani dedektörün fiilen eşiklediği dizi. Tek
        kanalı kırpılmış bir piksel gri'nin içinde saklanabilir; bu asimetri
        gerçektir ama PR 3'ün (aydınlatmada oran sıkışması) sorusudur.
        Burada ölçülen şey dedektörün GÖRDÜĞÜDÜR.
        """
        esik = float(ayarlar.al(self._cfg, "dedektor.tani.doygunluk_esigi"))
        degerler = gri if referans_maske is None else gri[referans_maske > 0]
        if degerler.size == 0:
            return 0.0
        return float(np.count_nonzero(degerler >= esik)) / float(degerler.size)

    @staticmethod
    def _kutu_kenarlari_m(
        kutu: np.ndarray,
        ic_parametreler: IcParametreler,
        kamera_pozu_dunyada: Poz,
        ust_yuzey_z: float,
    ) -> Optional[tuple[float, float]]:
        """Piksel kutusunun dünya ölçüsündeki (uzun, kısa) kenarı.

        Piksel dışarı SIZMAZ: kenarlar burada metreye çevrilir, dönen şey
        iki fiziksel uzunluktur.
        """
        try:
            koseler = [
                projeksiyon.duzleme_dusur(
                    ic_parametreler, kamera_pozu_dunyada, kose, ust_yuzey_z
                )
                for kose in kutu
            ]
        except projeksiyon.ProjeksiyonHatasi:
            # Kamera düzleme paralel bakıyor; ölçek tanımsız. Teşhis
            # üretilemedi demek, teşhis çökertti demekten iyidir.
            return None

        kenarlar = sorted(
            math.hypot(
                koseler[(i + 1) % 4][0] - koseler[i][0],
                koseler[(i + 1) % 4][1] - koseler[i][1],
            )
            for i in range(4)
        )
        # Dikdörtgenin dört kenarı ikişer ikişer eşittir; ortadaki ikisi
        # kısa ve uzun kenarın birer örneğidir.
        return (float(kenarlar[3]), float(kenarlar[0]))

    @staticmethod
    def _yuzey_parlakligi(gri: np.ndarray, maske: np.ndarray) -> float:
        """Plaka yüzeyinin TEK SAYILIK referans parlaklığı.

        Medyan değil üst çeyrek kullanılır: maskenin içinde delikler de var,
        medyan onlardan etkilenir. Yüzey, maske içindeki açık kısımdır.

        Artık yalnız iki yerde kullanılıyor: alanın boş bloklarını doldurmak
        ve "plaka hiç görünmüyor" kontrolü. Eşikleme ve sınıflandırma
        `_yuzey_parlaklik_alani`na geçti — gerekçesi orada.
        """
        degerler = gri[maske > 0]
        if degerler.size == 0:
            return 0.0
        return float(np.percentile(degerler, 75))

    @staticmethod
    def _yuzey_parlaklik_alani(
        gri: np.ndarray, maske: np.ndarray, pencere_px: float, kuresel: float
    ) -> np.ndarray:
        """Yüzey parlaklığının UZAMSAL alanı — her piksel için ayrı değer.

        NEDEN TEK SAYI YETMİYOR (ölçüldü 2026-09-09, §3 dayanıklılık tablosu):
        parlaklık gradyanı 0.4'te — yani plakanın bir kenarı %40 karanlıkken —
        delik SAYISI doğru kalıyor ama konumlar **2.48 mm** kayıyor. Hata
        bütçesinin %83'ü, ve sayıya bakan operatör hiçbir şeyin bozulmadığını
        sanıyor. Sebep buydu: tek bir 75. persentil, bir ucu diğerinden
        belirgin koyu olan plakayı tarif edemez. Karanlık uçta eşik fazla
        yüksek kalıp leke şişer, aydınlık uçta fazla düşük kalıp leke incelir;
        ağırlık merkezi iki uçta iki yöne kayar.

        BU, BOZUNUMA ÖZEL BİR YAMA DEĞİL. "Plaka her yerde aynı parlaklıkta"
        varsayımı gerçek hücrede de yanlıştır: her aydınlatma bir miktar tek
        yönlüdür. Düzeltilen şey bozunum değil, modelin kendisi.

        YÖNTEM: görüntü `pencere_px` kenarlı bloklara bölünür, her blokta
        maske içindeki piksellerin 75. persentili alınır, kaba ızgara
        çift-doğrusal olarak tam boyuta yükseltilir. Yükseltme ŞART: blok
        sınırlarında basamak kalsaydı eşik orada sıçrar ve o sınıra denk gelen
        lekeyi ikiye bölerdi.

        Blokta hiç maske pikseli yoksa küresel değer konur (plakanın dışı).
        Ayrı bir "yeterli örnek" eşiği KONMADI ve konmaması bilinçli: 75.
        persentil koyu piksellere zaten dayanıklı, pencere birkaç delik çapı
        genişliğinde olduğu için blok alanının ancak beşte birini delik
        kaplayabiliyor. Eşik koymak, ölçülmemiş bir ayar daha demekti.
        """
        yukseklik, genislik = gri.shape[:2]
        blok_y = max(1, int(round(yukseklik / max(pencere_px, 1.0))))
        blok_x = max(1, int(round(genislik / max(pencere_px, 1.0))))

        y_sinir = np.linspace(0, yukseklik, blok_y + 1).astype(int)
        x_sinir = np.linspace(0, genislik, blok_x + 1).astype(int)

        kaba = np.full((blok_y, blok_x), kuresel, dtype=np.float32)
        icerde = maske > 0
        for iy in range(blok_y):
            for ix in range(blok_x):
                dilim = (
                    slice(y_sinir[iy], y_sinir[iy + 1]),
                    slice(x_sinir[ix], x_sinir[ix + 1]),
                )
                degerler = gri[dilim][icerde[dilim]]
                if degerler.size:
                    kaba[iy, ix] = np.percentile(degerler, 75)

        if kaba.shape == (yukseklik, genislik):
            return kaba
        return cv2.resize(
            kaba, (genislik, yukseklik), interpolation=cv2.INTER_LINEAR
        )

    @staticmethod
    def _solidity(kontur: np.ndarray, alan: float) -> float:
        zarf = cv2.convexHull(kontur)
        zarf_alani = cv2.contourArea(zarf)
        return float(alan / zarf_alani) if zarf_alani > 0 else 0.0

    @staticmethod
    def _dairesellik(kontur: np.ndarray, alan: float) -> float:
        cevre = cv2.arcLength(kontur, True)
        return float(4.0 * math.pi * alan / (cevre * cevre)) if cevre > 0 else 0.0

    @staticmethod
    def _agirlik_merkezi(kontur: np.ndarray) -> Optional[tuple[float, float]]:
        momentler = cv2.moments(kontur)
        if momentler["m00"] <= 0.0:
            return None
        return (
            momentler["m10"] / momentler["m00"],
            momentler["m01"] / momentler["m00"],
        )

    @staticmethod
    def _leke_parlakligi(gri: np.ndarray, kontur: np.ndarray) -> float:
        maske = np.zeros(gri.shape, dtype=np.uint8)
        cv2.drawContours(maske, [kontur], -1, 255, thickness=cv2.FILLED)
        degerler = gri[maske > 0]
        return float(np.mean(degerler)) if degerler.size else 0.0

    @staticmethod
    def _durum(
        parlaklik_orani: float,
        solidity: float,
        asgari_solidity: float,
        bos_orani: float,
    ) -> str:
        """Lekenin durumu. Şekil testini geçemeyen 'hatali' sayılır.

        Sınıflandıramadığı deliği 'boş' saymak kolu dolu deliğe gönderir;
        bilinmeyen durum güvenli tarafa yuvarlanır.
        """
        if solidity < asgari_solidity:
            return DURUM_HATALI
        return DURUM_BOS if parlaklik_orani < bos_orani else DURUM_DOLU

    def _duzlem_yuksekligi_m(self, durum: str, ust_yuzey_z: float) -> float:
        """Işının kesileceği düzlem — sistematik hatanın giderildiği yer.

        Görüntüdeki koyu leke deliğin ağzı değil DİBİDİR. Dip yüzeyden 4 mm
        aşağıda olduğu için eğik bakışta görüntü merkezine doğru kayar
        (eksenden 120 mm'de 1.73 mm). Ama dibin merkezi ağzın merkeziyle aynı
        x-y'dedir; ışını dip düzlemiyle kesince kayma tam olarak sıfırlanır.

        Dolu delikte görünen leke vida başının üstüdür, o da yüzeyin üstünde
        durur; aynı mantıkla kendi düzlemine düşürülür.
        """
        if durum == DURUM_DOLU:
            return ust_yuzey_z + float(
                ayarlar.al(self._parca_cfg, "parca.delikler.dolu_cikinti_m")
            )
        if self._izdusum_duzlemi == _DUZLEM_DIP:
            return ust_yuzey_z - float(
                ayarlar.al(self._parca_cfg, "parca.delikler.derinlik_m")
            )
        return ust_yuzey_z

    @staticmethod
    def _guven(alan: float, beklenen_alan: float, solidity: float) -> float:
        """0..1 arası güven: boyut ve şekil beklenene ne kadar uyuyor.

        Boyut oranı logaritmik değerlendirilir; iki katı büyük ile yarısı kadar
        küçük olmak aynı ağırlıkta sapmadır.
        """
        if beklenen_alan <= 0 or alan <= 0:
            return 0.0
        boyut_uyumu = max(0.0, 1.0 - abs(math.log(alan / beklenen_alan)) / math.log(3.0))
        return float(max(0.0, min(1.0, 0.5 * boyut_uyumu + 0.5 * solidity)))

    def _ust_yuzey_yuksekligi_m(self) -> float:
        """Plakanın üst yüzeyinin dünya z'si — ışının kesileceği ana düzlem.

        İki ayrı kaynaktan türetilir ve ayrım kasıtlıdır: yüzeyin yüksekliği
        HÜCRENİN bilgisidir (masa ne kadar yüksek), kalınlık ise PARÇANIN.
        Aynı plaka başka yükseklikteki bir masaya konabilir; o gün yalnız
        cell.yaml değişir, parça tarifi değişmez.

        sim/sahne.py parçayı aynı anahtardan okuduğu yüksekliğe koyar. Sayı
        tek yerde durduğu için ikisi ayrışamaz — ayrışsaydı ışın yanlış
        düzlemle kesilir ve bütün delik konumları sessizce kayardı.
        """
        yuzey = float(
            ayarlar.al(self._hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m")
        )
        kalinlik = float(ayarlar.al(self._parca_cfg, "parca.govde.boyut_m")[2])
        return yuzey + kalinlik
