"""Görev zarfından kol geometrisini türetir — Faz 8 adım 8.3.

**Erişim bir girdi değil, bu betiğin çıktısıdır.** Sabitlenen şey görevdir:
parçanın delik örüntüsü, operatörün elle koyma toleransı, kameranın görüş
açısı ve kenar payı, gövdenin plakaya çarpmama şartı. Uzuv uzunlukları ve
eklem aralıkları bunlardan geriye doğru çözülür.

NEDEN BÖYLE: 0.34 m rakamı daha önce hücre yerleşiminden türetilmişti ve o
yerleşim (robot zeminde, masa 30 cm yüksekte) kolu gereksiz uzun istiyordu.
Aynı görev, taban doğru yerleştirilince çok daha kısa bir kolla yapılıyor —
bu betik ikisini yan yana ölçer.

Çıktısı config/kol_tasarimi.yaml'ın `kol:` bölümüne yazılır. tests/test_tasarim.py
oradaki sayıların bu betiğin bugün ürettikleriyle aynı olduğunu doğrular, yani
elle düzenlenip sürüklenemezler.

Koşumu:  .venv/bin/python app/tasarim_turet.py
         .venv/bin/python app/tasarim_turet.py --parca parts/plaka.yaml
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar  # noqa: E402
from driver.base import Poz  # noqa: E402
from kinematics.analitik import EKSEN_SAYISI, KolGeometrisi, ters  # noqa: E402

EKLEM_ADLARI = ("j1", "j2", "j3", "j4", "j5")


def _aci_farki(sol: float, sag: float) -> float:
    """İki açı arasındaki en kısa fark, (-pi, pi]."""
    return (sol - sag + math.pi) % (2.0 * math.pi) - math.pi


# --- görev zarfı ----------------------------------------------------------


def delik_zarfi_m(parca_cfg: dict[str, Any]) -> tuple[float, float]:
    """Delik MERKEZLERİNİN kaplayabildiği alanın yarı-ölçüleri (x, y).

    Plakanın dış konturu değil delik örüntüsü ölçülür: kameranın görmesi
    gereken şey deliklerdir. Bu ayrım ölçülmüş bir farktır — bugünkü
    tarama_merkez pozunda dış kontura göre hesap kareye SIĞMIYOR görünürken
    delik örüntüsüne göre 59.9 px pay çıkıyor ve ölçülen değer 59.0 px.
    """
    izgara = ayarlar.al(parca_cfg, "parca.delikler.izgara")
    oruntu_x = float(ayarlar.al(izgara, "sutun_araligi_m")) * (
        int(ayarlar.al(izgara, "sutun")) - 1
    )
    oruntu_y = float(ayarlar.al(izgara, "satir_araligi_m")) * (
        int(ayarlar.al(izgara, "satir")) - 1
    )
    yaw = max(abs(a) for a in ayarlar.al(parca_cfg, "parca.yonelim_onceli.yaw_araligi_rad"))
    gez_x, gez_y = yerlesim_genislikleri_m(parca_cfg)
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        (oruntu_x * c + oruntu_y * s + gez_x) / 2.0,
        (oruntu_x * s + oruntu_y * c + gez_y) / 2.0,
    )


def plaka_zarfi_yari_x_m(parca_cfg: dict[str, Any]) -> float:
    """Plakanın DIŞ KONTURUNUN x yönünde kapladığı yarı-ölçü.

    Gövdenin nereye konamayacağını bu belirler: kamera delikleri görür ama
    taban sütunu plakanın kendisine çarpar.
    """
    bx, by, _ = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    yaw = max(abs(a) for a in ayarlar.al(parca_cfg, "parca.yonelim_onceli.yaw_araligi_rad"))
    gez_x, _ = yerlesim_genislikleri_m(parca_cfg)
    return (float(bx) * math.cos(yaw) + float(by) * math.sin(yaw) + gez_x) / 2.0


def yerlesim_genislikleri_m(parca_cfg: dict[str, Any]) -> tuple[float, float]:
    """Operatörün elle koyma toleransı — aralığın GENİŞLİĞİ, yeri değil.

    Yeri hücrenin bilgisidir ve bu betiğin çıktısından gelir; genişliği
    parçanın/işin bilgisidir ve girdidir.
    """
    rast = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele")
    x0, x1 = ayarlar.al(rast, "x_araligi_m")
    y0, y1 = ayarlar.al(rast, "y_araligi_m")
    return (abs(float(x1) - float(x0)), abs(float(y1) - float(y0)))


# --- kamera ---------------------------------------------------------------


def kamera_mesafesi_m(
    yari_x: float, yari_y: float, hucre_cfg: dict[str, Any], pay_px: float
) -> float:
    """Zarfın tamamı kenar payıyla kareye sığsın diye gereken bakış mesafesi.

    Kısıt kamera yaw'ından bağımsız uygulanır: zarfın ÇEVREL YARIÇAPI her iki
    görüntü ekseninde de paya sığmalı. Gerekçesi kol_tasarimi.yaml'da.
    """
    yukseklik = int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.yukseklik"))
    fov_dik = math.radians(float(ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")))
    yari_dik = math.tan(fov_dik / 2.0)
    kullanilabilir = (yukseklik / 2.0 - pay_px) / (yukseklik / 2.0)
    return math.hypot(yari_x, yari_y) / (yari_dik * kullanilabilir)


def olcek_mm_px(mesafe_m: float, hucre_cfg: dict[str, Any]) -> float:
    yukseklik = int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.yukseklik"))
    fov_dik = math.radians(float(ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")))
    return 2.0 * mesafe_m * math.tan(fov_dik / 2.0) / yukseklik * 1000.0


# --- kolun ulaşması gereken nokta bulutu ----------------------------------


def tcp_bulutu(
    yari_x: float,
    yari_y: float,
    kamera_d: float,
    tasarim: dict[str, Any],
    yaklasma_m: float,
) -> list[tuple[float, float, float]]:
    """TCP'nin gitmesi gereken noktalar, ZARF MERKEZİNE göre. z=0 plaka yüzeyi.

    Üç küme: iniş (yüzeyde), yaklaşma (yüzeyin üstünde) ve tarama. Tarama
    noktaları bir ÇEMBERDİR, tek nokta değil: kamera braketi alet ekseninin
    yanındadır, dolayısıyla kamera zarf merkezinde dururken TCP braket
    yarıçapı kadar yanda olur ve nerede olduğu alet yaw'ına bağlıdır. Yaw
    henüz seçilmediği için bütün çember istenir.
    """
    r_yanal = float(ayarlar.al(tasarim, "kamera_braketi.yanal_yaricap_m"))
    geri = float(ayarlar.al(tasarim, "kamera_braketi.eksenel_geri_m"))
    noktalar = []
    for sx in (-1, 0, 1):
        for sy in (-1, 0, 1):
            noktalar.append((sx * yari_x, sy * yari_y, 0.0))
            noktalar.append((sx * yari_x, sy * yari_y, yaklasma_m))
    tarama_z = kamera_d - geri
    for k in range(24):
        a = 2.0 * math.pi * k / 24.0
        noktalar.append((-r_yanal * math.cos(a), -r_yanal * math.sin(a), tarama_z))
    return noktalar


def yerlesimi_coz(
    noktalar: Sequence[tuple[float, float, float]],
    plaka_yari_x: float,
    tasarim: dict[str, Any],
) -> dict[str, float] | None:
    """Tabanı tarayıp en KISA kolu veren yerleşimi bulur.

    Değişkenler: tabanın zarf merkezine yatay uzaklığı (Rc) ve omuz yüksekliği.
    Kısıtlar fizikseldir: taban sütunu plakaya çarpamaz, hiçbir hedef ölü
    silindirin içinde olamaz, her hedef omuzdan erişim bandında durmalı.

    DİKKAT — ÖLÇÜLEN NOKTA TCP DEĞİL BİLEKTİR. İki uzuvlu bölümün (üst kol +
    ön kol) ulaşması gereken yer J4 eksenidir; bilek uzuvu oradan TCP'ye
    uzanır. Alet dik aşağı baktığı için bilek noktası TCP'nin bilek uzunluğu
    kadar ÜSTÜNDEDİR, yani omuza TCP'den daha UZAKTIR. İlk sürüm bunu
    atlamıştı ve türetilen kol iki noktaya yetişemiyordu; hata betiğin kendi
    tutarlılık kontrolünde yakalandı.
    """
    r_govde = float(ayarlar.al(tasarim, "yerlesim.govde_yaricapi_m"))
    bosluk = float(ayarlar.al(tasarim, "yerlesim.govde_plaka_boslugu_m"))
    z_taban = float(ayarlar.al(tasarim, "yerlesim.asgari_omuz_yuksekligi_m"))
    bilek = float(ayarlar.al(tasarim, "uzuvlar.bilek_m"))
    alt = float(ayarlar.al(tasarim, "erisim_bandi.alt_oran"))
    ust = float(ayarlar.al(tasarim, "erisim_bandi.ust_oran"))

    # Alet dik aşağı: bilek noktası TCP'nin bilek uzunluğu kadar üstünde.
    bilekler = [(p[0], p[1], p[2] + bilek) for p in noktalar]

    rc_min = plaka_yari_x + r_govde + bosluk
    en_iyi: dict[str, float] | None = None
    for i in range(0, 260):
        rc = rc_min + i * 0.002
        for j in range(0, 160):
            zs = z_taban + j * 0.002
            omuz = (-rc, 0.0, zs)
            uzaklik = [math.dist(w, omuz) for w in bilekler]
            yatay = [math.hypot(p[0] - omuz[0], p[1] - omuz[1]) for p in noktalar]
            iki_uzuv = max(uzaklik) / ust          # ust_kol + on_kol
            if min(uzaklik) < alt * iki_uzuv:
                continue
            if min(yatay) < r_govde:
                continue
            if en_iyi is None or iki_uzuv < en_iyi["iki_uzuv_m"]:
                en_iyi = {
                    "iki_uzuv_m": iki_uzuv,
                    "erisim_m": iki_uzuv + bilek,
                    "taban_uzakligi_m": rc,
                    "omuz_yuksekligi_m": zs,
                    "en_yakin_m": min(uzaklik),
                    "en_uzak_m": max(uzaklik),
                }
    return en_iyi


# --- uzuvlara bölme ve eklem aralıkları -----------------------------------


def uzuvlara_bol(
    iki_uzuv_m: float, omuz_yuksekligi_m: float, tasarim: dict[str, Any]
) -> KolGeometrisi:
    bilek = float(ayarlar.al(tasarim, "uzuvlar.bilek_m"))
    oran = float(ayarlar.al(tasarim, "uzuvlar.ust_on_kol_orani"))
    adim = float(ayarlar.al(tasarim, "uzuvlar.yuvarlama_m"))
    kalan = iki_uzuv_m
    on_kol = kalan / (1.0 + oran)
    ust_kol = kalan - on_kol

    def yuvarla(deger: float) -> float:
        return round(round(deger / adim) * adim, 6)

    return KolGeometrisi(
        kaide_m=yuvarla(omuz_yuksekligi_m),
        ust_kol_m=yuvarla(ust_kol),
        on_kol_m=yuvarla(on_kol),
        bilek_m=yuvarla(bilek),
    )


def eklem_araliklari(
    geom: KolGeometrisi,
    noktalar: Sequence[tuple[float, float, float]],
    taban_uzakligi_m: float,
    tasarim: dict[str, Any],
    konum_pay_orani: float = 1.0,
) -> list[tuple[float, float]]:
    """Bulutun tamamına ulaşmak için gereken eklem aralıklarını ÖLÇER.

    Her nokta için hedef poz kurulur (alet dik aşağı, yaw kolun uzanma
    yönünde — yetenek/hareket.py'nin kullandığı sözleşmenin aynısı), kapalı
    form çözülür ve kolun fiilen kullanacağı dal seçilir. Limitler bu ölçülen
    aralığın üstüne pay konarak yazılır; ters yönde, önce limit yazıp sonra
    ölçüme uydurmak sayı uydurmak olurdu.
    """
    pay = float(ayarlar.al(tasarim, "eklem_payi.aci_payi_rad"))
    j5_asgari = float(ayarlar.al(tasarim, "eklem_payi.j5_asgari_rad"))

    # DAL POLİTİKASI — ölçüm ancak tek bir dal üzerinden anlamlıdır.
    # Kapalı form her hedef için dört dal döndürür (2 taban yönü x 2 dirsek).
    # Noktadan noktaya dal değiştirilirse ölçülen "aralık" iki ayrı duruş
    # ailesinin birleşimi olur ve gereğinden çok geniş çıkar (ölçüldü: j3
    # 86 derece yerine 289 derece).
    #
    # Seçilen: kol ÖNE uzanır (q1 = hedefin azimutu) ve dirsek TEK YÖNE
    # kırılır (q3 >= 0). Ötekinde (q3 <= 0) j2 [99.5, 188.9] derece çıkıyor,
    # yani üst kol tabanın arkasına devriliyor — aynı noktalara ulaşır ama
    # gövdeyi süpürür.
    en_az = [math.inf] * EKSEN_SAYISI
    en_cok = [-math.inf] * EKSEN_SAYISI
    ulasilamayan = 0
    for px, py, pz in noktalar:
        # Zarf merkezi tabandan +x yönünde taban_uzakligi_m kadar uzakta.
        x = px + taban_uzakligi_m
        y = py
        yaw = math.atan2(y, x)
        hedef = Poz.rpy_den([x, y, pz], [math.pi, 0.0, yaw])
        secilen = None
        for cozum in ters(geom, hedef):
            one_uzaniyor = abs(_aci_farki(cozum[0], yaw)) < 1e-6
            if one_uzaniyor and cozum[2] >= 0.0:
                secilen = cozum
                break
        if secilen is None:
            ulasilamayan += 1
            continue
        for indeks, aci in enumerate(secilen):
            en_az[indeks] = min(en_az[indeks], aci)
            en_cok[indeks] = max(en_cok[indeks], aci)

    if ulasilamayan:
        raise SystemExit(
            f"HATA: {ulasilamayan} nokta secilen dalda cozulemedi. "
            "Uzuv uzunluklari ya da yerlesim tutarsiz."
        )

    # SÜRÜCÜNÜN PAYI GERİ ALINIR. config/robot.yaml'daki limitler.konum_pay_orani
    # (0.98) URDF limitlerini sıfıra doğru daraltır; yani URDF'e yazılan sayı
    # fiilen kullanılabilen sayı DEĞİLDİR. Bölmezsek türetilmiş limit sessizce
    # %2 kırpılır ve ölçülen çalışma aralığının kenarı dışarıda kalır.
    #
    # ÖLÇÜLDÜ, teorik değil: `tarama_yan` pozu j4'ten 105.1 derece istiyor;
    # türetilen URDF limiti 105.5 dereceydi ve 0.98 ile 103.4'e inince poz
    # çözümsüz kaldı. Test "tarama basarisiz: varilamadi" diyordu ve sebebi
    # ayar dosyasının hiçbir yerinde görünmüyordu.
    limitler = []
    for indeks in range(EKSEN_SAYISI):
        alt, ust = en_az[indeks] - pay, en_cok[indeks] + pay
        if EKLEM_ADLARI[indeks] == "j5":
            alt, ust = min(alt, -j5_asgari), max(ust, j5_asgari)
        limitler.append((round(alt / konum_pay_orani, 4), round(ust / konum_pay_orani, 4)))
    return limitler


# --- rapor ----------------------------------------------------------------


def turet(
    tasarim_cfg: dict[str, Any],
    hucre_cfg: dict[str, Any],
    senaryo_cfg: dict[str, Any],
    robot_cfg: dict[str, Any] | None = None,
) -> dict[str, Any]:
    tasarim = ayarlar.al(tasarim_cfg, "tasarim")
    parca_cfg = ayarlar.yukle(str(ayarlar.al(tasarim, "parca_dosyasi")))
    pay_px = float(ayarlar.al(tasarim, "gorus.asgari_kenar_payi_piksel"))
    yaklasma = float(
        ayarlar.al(senaryo_cfg, "senaryo.adimlar")[1]["her_hedefte"]["yaklasma_yuksekligi_m"]
    )

    yari_x, yari_y = delik_zarfi_m(parca_cfg)
    kamera_d = kamera_mesafesi_m(yari_x, yari_y, hucre_cfg, pay_px)
    noktalar = tcp_bulutu(yari_x, yari_y, kamera_d, tasarim, yaklasma)
    yerlesim = yerlesimi_coz(noktalar, plaka_zarfi_yari_x_m(parca_cfg), tasarim)
    if yerlesim is None:
        raise SystemExit("HATA: kisitlari saglayan bir yerlesim bulunamadi.")

    geom = uzuvlara_bol(yerlesim["iki_uzuv_m"], yerlesim["omuz_yuksekligi_m"], tasarim)
    pay_orani = (
        float(ayarlar.al(robot_cfg, "limitler.konum_pay_orani")) if robot_cfg else 1.0
    )
    limitler = eklem_araliklari(
        geom, noktalar, yerlesim["taban_uzakligi_m"], tasarim, pay_orani
    )
    return {
        "zarf_yari_m": (yari_x, yari_y),
        "kamera_mesafesi_m": kamera_d,
        "olcek_mm_px": olcek_mm_px(kamera_d, hucre_cfg),
        "yerlesim": yerlesim,
        "geometri": geom,
        "limitler_rad": limitler,
        "yaklasma_m": yaklasma,
    }


def yazdir(sonuc: dict[str, Any]) -> None:
    yari_x, yari_y = sonuc["zarf_yari_m"]
    y = sonuc["yerlesim"]
    g: KolGeometrisi = sonuc["geometri"]
    print("--- gorev zarfi ---")
    print(f"  delik zarfi (yari)      : {yari_x*1000:.1f} x {yari_y*1000:.1f} mm")
    print(f"  kamera bakis mesafesi   : {sonuc['kamera_mesafesi_m']:.3f} m")
    print(f"  olcek                   : {sonuc['olcek_mm_px']:.3f} mm/piksel")
    print("--- yerlesim (turetildi) ---")
    print(f"  taban -> zarf merkezi   : {y['taban_uzakligi_m']:.3f} m")
    print(f"  omuz yuksekligi         : {y['omuz_yuksekligi_m']:.3f} m (calisma yuzeyinin ustunde)")
    print(f"  omuz -> bilek, en yakin : {y['en_yakin_m']:.3f} m")
    print(f"  omuz -> bilek, en uzak  : {y['en_uzak_m']:.3f} m")
    print(
        f"  iki uzuv bandi kullanimi: {y['en_yakin_m']/y['iki_uzuv_m']:.3f}"
        f" .. {y['en_uzak_m']/y['iki_uzuv_m']:.3f}"
    )
    print("--- kol (turetildi) ---")
    print(f"  ERISIM                  : {g.erisim_m:.3f} m")
    print(f"  kaide  (taban -> J2)    : {g.kaide_m:.3f} m")
    print(f"  ust kol (J2 -> J3)      : {g.ust_kol_m:.3f} m")
    print(f"  on kol  (J3 -> J4)      : {g.on_kol_m:.3f} m")
    print(f"  bilek   (J4 -> tool0)   : {g.bilek_m:.3f} m")
    print("--- eklem araliklari (olculdu + pay, surucu payi geri alinmis) ---")
    for ad, (alt, ust) in zip(EKLEM_ADLARI, sonuc["limitler_rad"]):
        print(
            f"  {ad}: [{alt:+.4f}, {ust:+.4f}] rad  = "
            f" [{math.degrees(alt):+7.1f}, {math.degrees(ust):+7.1f}] derece"
        )


def main() -> int:
    ayristirici = argparse.ArgumentParser(description="Gorev zarfindan kol geometrisi turetir")
    ayristirici.add_argument("--tasarim", default="kol_tasarimi.yaml")
    ayristirici.add_argument("--hucre", default="cell.yaml")
    ayristirici.add_argument("--senaryo", default="senaryo/delik_dolasma.yaml")
    ayristirici.add_argument("--robot", default="robot.yaml")
    ayristirici.add_argument(
        "--parca",
        default=None,
        help="tasarim dosyasindaki parcayi gecersiz kilar (karsilastirma icin)",
    )
    secenekler = ayristirici.parse_args()

    tasarim_cfg = ayarlar.yukle(secenekler.tasarim)
    if secenekler.parca is not None:
        tasarim_cfg["tasarim"]["parca_dosyasi"] = secenekler.parca
        print(f"(parca gecersiz kilindi: {secenekler.parca})")

    sonuc = turet(
        tasarim_cfg,
        ayarlar.yukle(secenekler.hucre),
        ayarlar.yukle(secenekler.senaryo),
        ayarlar.yukle(secenekler.robot),
    )
    yazdir(sonuc)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
