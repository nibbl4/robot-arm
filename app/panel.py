"""Operatör paneli — Faz 11'in tek giriş noktası.

PROJE.md §10 (Faz 11 neden ayrı bir faz): *"Bugün bir ekran var, arayüz yok."*
Bu dosya o cümlenin karşılığıdır ve belgenin dört yerde söz verip yazmadığı
işi tek kapıda toplar:

    §4 katman şeması       en üstteki "Operatör arayüzü" katmanı burası
    §4 durum makinesi      seans durumu panelde, sürücününki yanında (app/seans.py)
    §4 müdahale sınıfı     hata operatöre SORULUR (yetenek/hatalar.py + kapı)
    §9 seans başı rutini   kalibrasyon kontrolü açılışta koşar

Buna §14'ün (2026-08-23) şartı ekleniyor: *"tarif yazacak kişinin programcı
olmaması gerekiyor."* Bir seans artık altı Python betiği değil, bu tek komut.

**cv2 YALNIZ BURADADIR.** Yetenek katmanı sunum bilmez (§4); kapı sözleşmesi
`yetenek/kapi.py`'de soyut durur, penceresi burada. FastAPI günü gelirse
değişecek tek dosya budur — ekran VERİSİ zaten `yetenek/ozet.py`'de sunumdan
ayrı (§10).

**KALİBRASYON VE ÖĞRETME BETİKLERİ YERİNDE KALIR.** Panelin kapattığı boşluk
"araç çok" değil, bir SEANSIN altı betik gerektirmesiydi (§10). Kalibrasyonun
kendisi mühendis işidir ve seans başında koşulmaz; koşulan şey kontrolüdür.
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path
from typing import Any, Optional

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import ekran, kalibrasyon_kontrol  # noqa: E402
from app.seans import Seans, SeansDurumu, surucu_satiri  # noqa: E402
from common import ayarlar, fabrika, parca_modeli  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import SurucuHatasi  # noqa: E402
from vision import cizim  # noqa: E402
from yetenek import cevrim  # noqa: E402
from yetenek import kapi as kapi_modulu  # noqa: E402
from yetenek import koruma as koruma_modulu  # noqa: E402
from yetenek import ozet as ozet_modulu
from yetenek.hucre import Hucre  # noqa: E402
from yetenek.kapi import Cevap, Karar, OperatorKapisi, Soru  # noqa: E402

_kayitci = logging.getLogger("app.panel")

# Tuş adı -> OpenCV kodu (app/demo.py ile aynı tablo).
_OZEL_TUSLAR = {"esc": 27, "bosluk": 32}


# --- cv2 kapısı -----------------------------------------------------------


class CviKapisi(OperatorKapisi):
    """`yetenek/kapi.py` sözleşmesinin cv2 penceresiyle uygulanması.

    **YOKLAMA KISILIR.** `yokla()` bekleme döngüsünün içinden çağrılır ve
    `cv2.waitKey(1)` çağrı başına ~1 ms sürer; her turda çağrılsaydı çevrim
    süresini domine ederdi. Kısma DUVAR SAATİNDEDİR, sürücünün zaman
    tabanında değil: operatörün parmağı duvar saatinde çalışıyor ve
    simülasyon gerçek zamansız koşabiliyor.

    Kısmanın bedeli gecikmedir ve ölçülebilir: tuşa basma ile kolun durması
    arasında en fazla `yoklama_araligi_s` geçer. Donanımsal acil stop bu
    gecikmeye tabi değildir — o zaten yazılımdan bağımsızdır (§5, §13).
    """

    def __init__(self, tuslar: dict[str, set], aralik_s: float, ciz, ogret=None) -> None:
        self._tuslar = tuslar
        self._aralik_s = aralik_s
        self._ciz = ciz
        # Öğretme penceresini açan geri çağrı. Kapı onu YALNIZ kol durmuş
        # hâlde bekliyorken çağırır (`devam_bekle`); yoklama yolunda
        # çağırsaydı çevrimin ortasında pencere açılır ve operatör kolu
        # göremeden ekrana bakardı.
        self._ogret = ogret
        self._son_yoklama = 0.0
        self.son_soru: Optional[Soru] = None
        self.son_cevap: str = ""
        self.cikis_istendi = False

    # --- sözleşme --------------------------------------------------------

    def yokla(self) -> Karar:
        simdi = time.monotonic()
        if simdi - self._son_yoklama < self._aralik_s:
            return Karar.DEVAM
        self._son_yoklama = simdi
        # EKRAN BURADA TAZELENİR ve bu bir süs değil ŞART: `cv2.waitKey`
        # ancak açık bir pencere varken tuş yakalar. Tazeleme olmasaydı
        # pencere ilk tur bitene kadar hiç açılmaz ve o tur boyunca
        # durdurma tuşu çalışmazdı — güvenlik şartının tam tersi.
        #
        # Tazelenen şey yalnız DURUM PANELİDİR, kamera karesi değil:
        # panel çizimi 0.66 ms, kare almak 565 ms (ölçüldü). Canlı
        # görüntü bu makinede bir kare = 5269 fizik adımı demek.
        self._ciz(None)
        # KOL HAREKET EDİYOR: karar yoksa yürümeye devam. `None`u burada
        # DEVAM'a çeviren şey bu bağlamdır, çevirinin kendisi değil.
        karar = self._tusu_karara_cevir(cv2.waitKey(1) & 0xFF, kol_durmus=False)
        return Karar.DEVAM if karar is None else karar

    def devam_bekle(self) -> Karar:
        """Kol durmuş hâlde bekler. BLOKLAR — ve bloklaması doğrudur.

        2026-09-21'e kadar BLOKLAMIYORDU ve duraklatma fiilen yoktu. Sebep
        tek satırdı: `cv2.waitKey` tuş basılmadığında -1 döner, `& 0xFF` onu
        255 yapar, çeviri de tanımadığı her tuş için DEVAM derdi. Yani
        operatör boşluğa basıp kolu duraklattığında bu döngü ~30 ms sonra
        DEVAM ile çıkıyor, hareket yeniden komutlanıyordu — "duraklat" fiilen
        "anlık dur-devam"dı ve operatör kola bakacak zaman bulamıyordu.
        İkinci etkisi daha kötüydü: panik anında basılan TANIMSIZ bir tuş da
        "devam" demekti.

        Kök sebep, aynı çevirinin iki ZIT bağlamda kullanılmasıydı. Kol
        hareket ederken "tuş yok = devam" DOĞRU; kol durmuşken "tuş yok =
        beklemeye devam" olmalı. Tek varsayılan ikisine birden hizmet edemez;
        bu yüzden çeviri artık "karar yok" diyebiliyor (`None`) ve kararı
        bağlam veriyor.
        """
        loglama.olay(_kayitci, "operator_bekleniyor")
        secenek = "devam / cik" + (" / ogret" if self._ogret is not None else "")
        while True:
            self._ciz(("DURDURULDU", secenek))
            tus = cv2.waitKey(30) & 0xFF
            if self._ogret is not None and tus in self._tuslar["ogret"]:
                # Pencere açılırken cv2 penceresi kapatılır: iki pencere
                # sistemi aynı anda ön planda olunca operatör hangisine
                # baktığını kaybeder. Dönüşte panel kendini yeniden çizer.
                cv2.destroyAllWindows()
                cv2.waitKey(1)
                self._ogret()
                continue
            karar = self._tusu_karara_cevir(tus, kol_durmus=True)
            if karar is Karar.DEVAM or karar is Karar.DURDUR:
                return karar
            # None (tuş yok / tanımsız) ve DURAKLA burada BEKLEMEKTİR.
            # Zaten duraklamış bir kolu yeniden duraklatmak bir şey demez.

    def sor(self, soru: Soru) -> Cevap:
        """Müdahale sınıfı hatada operatöre sorar (PROJE.md §4).

        Seçenekler numaralanır: sebep metinleri uzun ve birbirine benziyor,
        harf ataması ezberlenemez. Numara tuşları her seçenek listesinde
        aynı yerde durur.
        """
        self.son_soru = soru
        loglama.olay(_kayitci, "operatore_soruluyor", sebep=soru.sebep, delik=soru.model_adi)
        while True:
            self._ciz((f"MUDAHALE: {soru.sebep}", soru.model_adi or "-"), soru.secenekler)
            tus = cv2.waitKey(30) & 0xFF
            if ord("1") <= tus <= ord("9"):
                sira = tus - ord("1")
                if sira < len(soru.secenekler):
                    self.son_cevap = soru.secenekler[sira]
                    loglama.olay(_kayitci, "operator_cevapladi", cevap=self.son_cevap)
                    return Cevap(self.son_cevap)

    # --- tuş çevirisi ----------------------------------------------------

    def _tusu_karara_cevir(self, tus: int, kol_durmus: bool) -> Optional[Karar]:
        """Tuşu karara çevirir; KARAR YOKSA `None` döner.

        `None` "devam" DEMEZ — "operatör bir şey söylemedi" demektir. Ayrımı
        çağıran yapar: kol yürürken sessizlik devamdır, kol dururken
        beklemektir. Eskiden burada doğrudan DEVAM dönülüyordu ve duraklatma
        bu yüzden çalışmıyordu (bkz. `devam_bekle`).

        `kol_durmus` gerekli çünkü AYNI TUŞUN iki anlamı var: ayar boşluğu
        hem `duraklat` hem `devam` listesine koyuyor (aç/kapa niyeti,
        config/cell.yaml). Kol yürürken boşluk "duraklat", durmuşken "devam"
        demektir. Bağlam olmasaydı sıra birini daima yutardı — nitekim
        yutuyordu: `devam` listesindeki boşluk hiç görülmüyordu.

        Durdurma ve çıkış her iki bağlamda da aynıdır ve önce bakılır:
        operatör "dur" dediğinde başka hiçbir eşleşme onu geçersiz kılmamalı.
        """
        if tus in self._tuslar["cik"]:
            self.cikis_istendi = True
            return Karar.DURDUR
        if tus in self._tuslar["durdur"]:
            return Karar.DURDUR

        if kol_durmus:
            # Kol durmuş: aranan şey DEVAM. Duraklatma tuşu burada anlamsız
            # (zaten duraklı) ve `None` ile beklemeye çevrilir.
            if tus in self._tuslar["devam"]:
                return Karar.DEVAM
            return None

        if tus in self._tuslar["duraklat"]:
            return Karar.DURAKLA
        if tus in self._tuslar["devam"]:
            return Karar.DEVAM
        return None


# --- panel ----------------------------------------------------------------


class Panel:
    """Seansı yürüten şey: durum makinesi + pencere + çevrim."""

    def __init__(self, secenekler, cfgler: dict[str, Any]) -> None:
        self._secenekler = secenekler
        self._robot_cfg = cfgler["robot"]
        self._hucre_cfg = cfgler["hucre"]
        self._vision_cfg = cfgler["vision"]
        self._senaryo_cfg = cfgler["senaryo"]
        self._parca_cfg = cfgler["parca"]
        self._operator_cfg = ayarlar.al(self._hucre_cfg, "operator")

        self._seans = Seans()
        self._pencere_adi = str(ayarlar.al(self._operator_cfg, "pencere_adi"))
        self._son_ekran = None
        self._kontrol_sonucu: Optional[kalibrasyon_kontrol.KontrolSonucu] = None

        self._kol = None
        self._kamera = None
        self._hucre = None
        self._kapi = None
        # `_bagla()` içinde kuruluyor; burada da tanımlanması şart. Kurulum
        # yarıda düşerse `_kes()` ve `_turlari_kos` bu alana bakıyor ve
        # tanımsız olsaydı asıl hatanın üstüne bir `AttributeError` binerdi.
        self._parca_sahnesi = None

    # --- yaşam döngüsü ---------------------------------------------------

    def kos(self) -> int:
        """Seansı yürütür. BAĞLANTI DA try/finally İÇİNDE.

        2026-09-21'e kadar `_bagla()` ile `_pencereyi_ac()` try bloğunun
        DIŞINDAYDI ve bu bir kaynak sızıntısıydı: `_bagla` önce kolu
        bağlıyor, sonra kamera, dedektör, parça modeli ve sahneyi kuruyor.
        O dördünden biri düşerse (ayar eksik, tarif bozuk, dosya yok)
        `finally: self._kes()` HİÇ KOŞMUYORDU.

        Simülasyonda bedeli sızan bir PyBullet istemcisi; gerçek hücrede
        BAĞLI VE ENERJİLİ BIRAKILMIŞ BİR KOL ve operatörün ekranında bir
        traceback. `finally` her istisna tipinde koştuğu için düzeltme
        `SurucuHatasi` ile sınırlı değil.
        """
        try:
            self._bagla()
            self._pencereyi_ac()
            if not self._kalibrasyonu_kontrol_et():
                # Kontrol düştü: seans HATA'da ve §4'e göre KİLİTLİ. Ekran
                # yine de gösterilir — operatörün sebebi görmesi gerekiyor.
                self._ekrani_sun(None, None, 0)
                self._son_ekrani_bekle()
                return 1
            return self._turlari_kos()
        except SurucuHatasi as hatasi:
            self._seans.gec(SeansDurumu.HATA, type(hatasi).__name__)
            loglama.hata(
                _kayitci, "panel_kesildi",
                sebep=type(hatasi).__name__, mesaj=str(hatasi),
            )
            return 1
        finally:
            self._kes()

    def _bagla(self) -> None:
        self._hucre_cfg["simulasyon"]["gui"] = self._secenekler.gui
        self._hucre_cfg["simulasyon"]["gercek_zamanli"] = self._secenekler.gui

        self._kol = fabrika.robot_surucusu_yap(self._robot_cfg, self._hucre_cfg)
        self._kol.baglan()
        self._kamera = fabrika.kamera_yap(self._hucre_cfg, self._kol)
        self._kamera.baglan()

        self._kapi = self._kapiyi_kur()
        self._hucre = Hucre(
            kol=self._kol,
            kamera=self._kamera,
            dedektor=fabrika.dedektor_yap(
                self._vision_cfg, self._parca_cfg, self._hucre_cfg
            ),
            model=parca_modeli.yukle(self._parca_cfg),
            robot_cfg=self._robot_cfg,
            hucre_cfg=self._hucre_cfg,
            vision_cfg=self._vision_cfg,
            kapi=self._kapi,
        )
        self._parca_sahnesi = fabrika.parca_sahnesi_yap(self._hucre_cfg, self._kol)
        loglama.olay(
            _kayitci, "panel_basladi",
            parca=self._hucre.model.ad, tur=self._secenekler.tur,
            kapi=type(self._kapi).__name__,
        )

    def _pencereyi_ac(self) -> None:
        """Pencereyi ÇEVRİM BAŞLAMADAN açar.

        İki sebep, ikisi de zorunlu:

        1. `cv2.waitKey` ancak açık bir pencere varken tuş yakalar. Pencere
           ilk tur bittiğinde açılsaydı o tur boyunca kol DURDURULAMAZDI
           ve Faz 11'in güvenlik şartı ilk turda tutmazdı.
        2. Seans başı kalibrasyon kontrolü saniyeler sürüyor; operatör o
           süre boyunca boş ekrana bakmamalı, ne olduğunu görmeli.
        """
        if self._secenekler.kaydet:
            return
        self._durum_seridini_ciz(("BASLIYOR", ""))
        cv2.waitKey(1)

    def _kapiyi_kur(self):
        """Başsız koşuda OTOMATİK kapı: `--kaydet` yolunda pencere yok.

        Pencere olmadan `cv2.waitKey` tuş yakalayamaz; cv2 kapısı takılsaydı
        panel operatörü bekler ve CI donardı.
        """
        if self._secenekler.kaydet:
            return kapi_modulu.ayardan(self._senaryo_cfg)
        return CviKapisi(
            self._tuslari_oku(),
            float(ayarlar.al(self._operator_cfg, "yoklama_araligi_s")),
            self._durum_seridini_ciz,
            ogret=self._ogretmeyi_ac,
        )

    def _tuslari_oku(self) -> dict[str, set]:
        kayit = ayarlar.al(self._operator_cfg, "tuslar")
        return {
            ad: _tus_kodlari(kayit[ad])
            for ad in ("baslat", "duraklat", "durdur", "devam", "cik", "ogret")
        }

    # --- öğretme (Faz 17 adım 4) -----------------------------------------

    def _ogretmeyi_ac(self) -> None:
        """Öğretme penceresini açar; parça öğretildiyse panel ona GEÇER.

        Geçiş şart, süs değil: tarif `config/parts/` altına yazılıp orada
        kalsaydı operatörün onu kullanmak için `config/cell.yaml`'ı elle
        düzenlemesi gerekirdi. §2 madde 8'in kapatmaya çalıştığı engel tam
        olarak budur — "programcılık bilmeyen operatör" YAML açmaz.

        Pencere bloklar (arayuz.ogretme_penceresi.pencereyi_kos) ve bu
        doğrudur: kol durmuş, operatör ekranın başında.
        """
        # Qt import'u TEMBELDİR: panel yalnız tur koşarken PySide6'yı
        # yüklemek 318 MB'lık bir kütüphaneyi boşuna açmak olurdu.
        from arayuz.ogretme_penceresi import pencereyi_kos

        loglama.olay(_kayitci, "ogretme_penceresi_aciliyor")
        try:
            yol = pencereyi_kos(self._robot_cfg, self._hucre_cfg, self._vision_cfg)
        except Exception as hatasi:  # noqa: BLE001
            # Arayüzün çökmesi SEANSI düşürmemeli: kol durmuş hâlde bekliyor
            # ve operatör devam edebilmeli.
            loglama.hata(
                _kayitci, "ogretme_penceresi_dustu",
                sebep=type(hatasi).__name__, mesaj=str(hatasi),
            )
            yol = None

        self._pencereyi_ac()
        if yol is None:
            loglama.olay(_kayitci, "ogretme_penceresi_kapandi", parca_degisti=False)
            return
        self._parcaya_gec(Path(yol))

    def _parcaya_gec(self, yol: Path) -> None:
        """Paneli yeni parça tarifine geçirir — dedektör, model ve sahne.

        Üçü BİRLİKTE değişmek zorunda. Biri eskide kalsaydı hiçbir şey
        patlamazdı: dedektör yanlış ölçüde plaka arar, kontur alan
        süzgecini geçemez ve bütün tespit sessizce boşa düşerdi
        (tests/test_dedektor.py'nin `parca_cfg` fixture'ının anlattığı hata).
        """
        parca_cfg = ayarlar.yukle(yol)
        self._parca_cfg = parca_cfg
        self._hucre.dedektor = fabrika.dedektor_yap(
            self._vision_cfg, parca_cfg, self._hucre_cfg
        )
        self._hucre.model = parca_modeli.yukle(parca_cfg)

        # Sahnedeki eski gövde kaldırılır; yenisi PR 2'nin hücre
        # varsayılanlarıyla kurulur (öğretilen tarifte `simulasyon:` yoktur).
        if self._parca_sahnesi is not None:
            self._parca_sahnesi.kaldir()
            self._hucre_cfg["hucre"]["parca"]["tanim_dosyasi"] = str(yol)
            self._parca_sahnesi = fabrika.parca_sahnesi_yap(
                self._hucre_cfg, self._kol
            )
        loglama.olay(
            _kayitci, "panel_parca_degisti",
            parca=self._hucre.model.ad, delik=len(self._hucre.model.delikler),
            tarif=str(yol),
        )

    def _kes(self) -> None:
        if self._kamera is not None:
            self._kamera.kes()
        if self._kol is not None:
            self._kol.kes()
        self._seans.gec(SeansDurumu.KAPALI)
        if not self._secenekler.kaydet:
            cv2.destroyAllWindows()

    # --- seans başı kontrolü (§9) ----------------------------------------

    def _kalibrasyonu_kontrol_et(self) -> bool:
        """§9'un seans başı rutini. Geçmezse seans HAZIR'a çıkmaz."""
        self._seans.gec(SeansDurumu.KALIBRASYON)
        if self._secenekler.kontrolsuz:
            # Kontrolü ATLAMAK bir seçenektir ama sessiz değildir: loga
            # yazılır ve panelde satırı "atlandi" der. Gerçek hücrede bu
            # bayrak, kalibrasyonu bozuk bir hücreyle çalışmak demektir.
            loglama.uyari(_kayitci, "kalibrasyon_kontrolu_atlandi", sebep="--kontrolsuz")
            self._seans.gec(SeansDurumu.HAZIR, "kontrol atlandi")
            return True

        # Kapı GEÇİLİR: kontrol sırasında da kol durdurulabilmeli. Kapısız
        # çağrıldığında (ölçüm araçları, testler) davranış değişmez.
        self._kontrol_sonucu = kalibrasyon_kontrol.kontrol_et(
            self._kol, self._kamera, self._hucre_cfg, kapi=self._kapi
        )
        if self._kontrol_sonucu.gecti:
            self._seans.gec(SeansDurumu.HAZIR)
            return True

        # §9: "Sapma büyümüşse mekanik oynamıştır — yazılımda hata aranmaz."
        self._seans.gec(SeansDurumu.HATA, self._kontrol_sonucu.durum)
        return False

    # --- turlar ----------------------------------------------------------

    def _turlari_kos(self) -> int:
        for tur_sirasi in range(1, self._secenekler.tur + 1):
            if self._parca_sahnesi is not None:
                self._parca_sahnesi.yerlestir()

            self._seans.gec(SeansDurumu.CALISIYOR)
            tur = cevrim.bir_tur_kos(self._hucre, self._senaryo_cfg)
            # Koruma durumu HER TUR bildiriliyor: sayaçlar seans boyu
            # birikiyor, yani son turun özeti seansın tamamını anlatır.
            # `Hucre.koruma` None olabilir ve o zaman ekran bunu UYARI
            # satırı olarak basar (yetenek/hucre.py:41-44).
            ozet = ozet_modulu.ozetle(
                tur, koruma_modulu.ozet(self._hucre.koruma)
            )

            # ÖLÜMCÜL HATA — §4: "dur ve kilitlen". 2026-09-21'e kadar bu
            # kontrol yoktu: ölümcül sebep yalnız hedef döngüsünü kırıyordu,
            # tur "tamamlandı" dönüyor, panel seansı HAZIR'a alıp BİR SONRAKİ
            # TURA giriyordu. Yani sürücüyle haberleşme koptuğunda sistem
            # koşmaya devam ediyordu.
            #
            # Kilitlenme seans durumuyla yapılır: HATA'dan çıkış yalnız
            # KAPALI'ya (app/seans.py). Operatör sebebi giderip seansı
            # yeniden başlatır.
            if tur.olumcul:
                self._seans.gec(SeansDurumu.HATA, ozet.sebep)
                loglama.hata(
                    _kayitci, "panel_olumcul_hatada_kilitlendi",
                    tur=tur_sirasi, sebep=ozet.sebep,
                )
                self._ekrani_sun(tur, ozet, tur_sirasi)
                self._son_ekrani_bekle()
                return 1

            durduruldu = _durduruldu_mu(self._kapi)
            self._seans.gec(
                SeansDurumu.DURDURULDU if durduruldu else SeansDurumu.HAZIR,
                ozet.sebep if not ozet.tamamlandi else "",
            )
            loglama.olay(
                _kayitci, "tur_bitti", tur=tur_sirasi, **_log_alanlari(ozet)
            )

            self._ekrani_sun(tur, ozet, tur_sirasi)
            if self._cikildi_mi():
                break

        loglama.olay(_kayitci, "panel_bitti", durum=self._seans.durum.value)
        return 0

    def _cikildi_mi(self) -> bool:
        if getattr(self._kapi, "cikis_istendi", False):
            loglama.olay(_kayitci, "kullanici_cikisi")
            return True
        return False

    # --- sunum -----------------------------------------------------------

    def _ekrani_sun(self, tur, ozet, tur_sirasi: int) -> None:
        gorunum = None
        if tur is not None and ozet is not None:
            gorunum = ekran.ekrani_ciz(
                tur, ozet, self._hucre.model, self._kamera.ic_parametreler(),
                self._operator_cfg, tur_sirasi, self._secenekler.tur,
                ek_satirlar=self._durum_satirlari(),
            )
        if gorunum is None:
            # Kare yoksa (tarama poza hiç gidemedi, ya da kontrol düştü)
            # DURUM PANELİ yine de çizilir. Boş bir pencere "sistem dondu mu"
            # sorusunu doğurur; oysa sebebi söylenebilir bir durum var.
            gorunum = self._yalniz_panel(ozet, tur_sirasi)

        self._son_ekran = gorunum
        if self._secenekler.kaydet:
            _kaydet(gorunum, Path(self._secenekler.kaydet), tur_sirasi, self._secenekler.tur)
        else:
            cv2.imshow(self._pencere_adi, gorunum)
            cv2.waitKey(1)

    def _yalniz_panel(self, ozet, tur_sirasi: int):
        yukseklik = int(ayarlar.al(self._hucre_cfg, "kamera.cozunurluk.yukseklik"))
        satirlar = self._durum_satirlari()
        if ozet is not None:
            satirlar += [("", "")] + ekran.panel_satirlari(
                ozet, None, tur_sirasi, self._secenekler.tur
            )
        return cizim.panel_ciz(
            max(yukseklik, cizim.gereken_yukseklik(
                satirlar, self._operator_cfg, self._pencere_adi)),
            satirlar, self._operator_cfg, baslik=self._pencere_adi,
        )

    def _durum_satirlari(self) -> list[tuple[str, str]]:
        """Seans ve sürücü durumu — İKİ AYRI SATIR (app/seans.py).

        Seans DURDURULDU iken sürücü HAZIR'dır: kol komut kabul eder ama
        operatör istemiyor. Tek satıra indirilseydi "kol neden kıpırdamıyor"
        sorusunun cevabı kaybolurdu.
        """
        onek = "!" if self._seans.durum in (SeansDurumu.HATA, SeansDurumu.DURDURULDU) else ""
        satirlar = [
            (f"{onek}seans", self._seans.satir()),
            ("surucu", surucu_satiri(
                self._kol.durum_al().durum if self._kol is not None else None
            )),
        ]
        if self._kontrol_sonucu is not None:
            satirlar += [("", "")] + self._kontrol_sonucu.satirlar()
        elif self._secenekler.kontrolsuz:
            satirlar.append(("!kalibrasyon kontrolu", "atlandi"))
        if getattr(self._kapi, "son_soru", None) is not None:
            satirlar += [
                ("", ""),
                ("son mudahale", self._kapi.son_soru.sebep),
                ("  cevap", self._kapi.son_cevap or "-"),
            ]
        return satirlar

    def _durum_seridini_ciz(self, baslik=None, secenekler=()) -> None:
        """Durum şeridi: başlık + seans/sürücü satırları + varsa seçenekler.

        Son ekranın ÜSTÜNE çizilmez, yanına konur: operatörün en son gördüğü
        tespit görüntüsü kaybolmamalı — durduran şeyin ne olduğuna bakacağı
        yer orası.

        `baslik` verilmezse seansın kendi durumu başlık olur. Bu yol
        hareket sırasında saniyede 20 kez koşuyor (CviKapisi.yokla) ve
        panelin canlı kalmasını sağlayan şey odur.
        """
        satirlar = [baslik or (self._seans.durum.value.upper(), ""), ("", "")]
        satirlar += self._durum_satirlari()
        if secenekler:
            satirlar += [("", ""), ("secenekler", "")]
            satirlar += [(f"  {sira}", ad) for sira, ad in enumerate(secenekler, 1)]

        yukseklik = (
            self._son_ekran.shape[0] if self._son_ekran is not None
            else int(ayarlar.al(self._hucre_cfg, "kamera.cozunurluk.yukseklik"))
        )
        ust_satir = satirlar[0][0]
        serit = cizim.panel_ciz(
            max(yukseklik, cizim.gereken_yukseklik(
                satirlar, self._operator_cfg, ust_satir)),
            satirlar, self._operator_cfg, baslik=ust_satir,
        )
        gorunum = serit if self._son_ekran is None else cizim.yan_yana(self._son_ekran, serit)
        cv2.imshow(self._pencere_adi, gorunum)

    def _son_ekrani_bekle(self) -> None:
        """Hata ekranını operatör bir tuşa basana kadar açık tutar."""
        if self._secenekler.kaydet:
            return
        cv2.waitKey(0)


# --- küçük yardımcılar ----------------------------------------------------


def _durduruldu_mu(kapi) -> bool:
    return bool(getattr(kapi, "cikis_istendi", False))


def _log_alanlari(ozet) -> dict:
    return {
        "bulunan": ozet.bulunan_delik,
        "islenen": ozet.islenen,
        "atlanan": ozet.atlanan_sayisi(),
        "ortalama_sapma_mm": ozet.ortalama_sapma_mm,
        "sure_s": round(ozet.tur_suresi_s, 2),
        "sebepler": dict(ozet.sebepler),
    }


def _kaydet(gorunum, yol: Path, tur_sirasi: int, tur_sayisi: int) -> None:
    """Pencere açmadan diske yazar. Birden çok turda dosya adına sıra eklenir."""
    hedef = yol if tur_sayisi == 1 else yol.with_name(f"{yol.stem}_{tur_sirasi}{yol.suffix}")
    hedef.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(hedef), gorunum):
        raise SurucuHatasi(f"ekran yazilamadi: {hedef}")
    loglama.olay(_kayitci, "ekran_kaydedildi", yol=str(hedef))


def _tus_kodlari(tus_adlari) -> set:
    return {_OZEL_TUSLAR.get(str(ad).lower(), ord(str(ad)[:1])) for ad in tus_adlari}


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="Operatör paneli: seans başı kontrol, çevrim, durdur/devam, müdahale"
    )
    ayristirici.add_argument("--tur", type=int, default=5, help="kaç çevrim koşulacak")
    ayristirici.add_argument(
        "--senaryo", default="senaryo/delik_dolasma.yaml", help="senaryo tarif dosyası"
    )
    ayristirici.add_argument(
        "--parca", help="parça tarifini senaryodakinin yerine buradan al"
    )
    ayristirici.add_argument(
        "--gui", action="store_true", help="simülasyon penceresini de aç"
    )
    ayristirici.add_argument(
        "--kaydet", help="pencere açma, ekranı bu PNG yoluna yaz (başsız ortam / CI)"
    )
    ayristirici.add_argument(
        "--kontrolsuz", action="store_true",
        help="seans başı kalibrasyon kontrolünü ATLA (§9 rutini koşulmaz)",
    )
    return ayristirici.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    hucre_cfg = ayarlar.yukle("cell.yaml")
    senaryo_cfg = ayarlar.yukle(secenekler.senaryo)
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    return Panel(
        secenekler,
        {
            "robot": ayarlar.yukle("robot.yaml"),
            "hucre": hucre_cfg,
            "vision": ayarlar.yukle("vision.yaml"),
            "senaryo": senaryo_cfg,
            "parca": ayarlar.yukle(
                secenekler.parca or ayarlar.al(senaryo_cfg, "senaryo.parca")
            ),
        },
    ).kos()


if __name__ == "__main__":
    sys.exit(main())
