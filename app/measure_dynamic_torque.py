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
   tekrarlanabilir hiçbir şey yoktu."* app/measure_torque.py tam bu yüzden
   yazıldı — ama o STATİK yerçekimi torkunu ölçer (ters dinamik, sahne
   koşmaz). Doyum ve aşma DİNAMİK büyüklüklerdir ve karşılıkları yazılmadı.

Bu araç ikinci boşluğu kapatır: süpürme artık depoda, tek komutla yeniden
koşulabiliyor.

--- NE ÖLÇER ---

`limits.force_margin_ratio` süpürülür ve her değer için üç sayı raporlanır:

    J2 doyum oranı     iniş boyunca uygulanan motor torkunun tavana dayandığı
                       örneklerin payı — MEKANİZMA
    geçici aşma        ucun komutlanan iniş düzleminin altına en çok ne kadar
                       daldığı — §3'ün eski tablosundaki "Aşma" sütunu
    oturmuş sapma      iniş bittiğinde ölçülen dikey sapma (DokunSonucu),
                       işaretli: negatif = bastırıyor

Üçü birden gerekir. Doyum tek başına "kol zorlanıyor" der ama bedelini
söylemez; aşma tek başına bedeli söyler ama sebebini değil.

--- İKİ SÜPÜRME EKSENİ VAR VE FARKLARI FİZİKSELDİR (2026-09-07, Faz 12 adım 0c) ---

`--margin`  `limits.force_margin_ratio`'nı değiştirir: torku HIZDAN BAĞIMSIZ
         artırır. Fiziksel karşılığı "daha büyük motor almak"tır ve bedeli
         para, kütle, akım ve ısıdır — hiçbiri bu araçta görünmez.

`--ratio` `drive.gear_ratio`'u değiştirir: torku artırırken hızı AYNI ORANDA
         düşürür. Fiziksel karşılığı "aynı motoru daha çok redüksiyonla
         sürmek"tir ve bedeli hızdır — bu araçta GÖRÜNÜR.

**§5'in 2026-09-06 tork tablosu yalnız `--margin` ile koşulmuştu**, yani torku
bedavaya artırılabilir bir şey gibi fiyatlıyordu. Oysa hızın bağlayıcı
olabildiği ÖLÇÜLMÜŞTÜ: 0.6 rad/s'de kol tarama pozlarına 15 s'lik zaman
aşımı içinde yetişemiyordu. `--ratio` bu eksiği kapatır ve rapora üç sütun
daha ekler — eklem hız tavanı, tamamlanan tur, tur süresi — çünkü
redüksiyonun bedeli tam olarak orada görünür.

Oran, URDF'in KENDİ üreticisinden geçer (`kinematics/generate_urdf`): tork ve
hız orada tek formülden türetiliyor, yani bu araç ikinci bir tahrik modeli
taşımıyor.

--- ÖLÇÜM ÖLÇTÜĞÜNÜ BOZMAZ ---

Duruş ve tork ÜRETİM istemcisinden, adım atmadan okunur (`getJointStates`
simülasyonu ilerletmez). Sürücünün `durum_al()` metodu simülasyonu bir adım
İLERLETİR; örnekleyici onu çağırsaydı her yoklamada iki adım atılır ve
ölçülen yörünge bozulurdu. Bu, app/measure_collision.py'nin adım 0'da ölçerek
bulduğu artefakttır (PROJE.md §3) ve okuyucusu buradan da kullanılıyor.

--- KOŞMA ---

    .venv/bin/python app/measure_dynamic_torque.py --rounds 5
    .venv/bin/python app/measure_dynamic_torque.py --rounds 20 --margin 0.80 --margin 3.00
    .venv/bin/python app/measure_dynamic_torque.py --rounds 20 --margin 0.80 \\
        --ratio 8 --ratio 12 --ratio 16 --ratio 20

Ayar DOSYALARI değiştirilmez; pay yüklenmiş sözlükte ezilir. Motor kararı
Faz 12/13'ün işidir (PROJE.md §14, 2026-09-06) — bu araç ölçer, seçmez.
"""

from __future__ import annotations

import argparse
import itertools
import logging
import statistics
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app.measure_collision import ProductionReader, SampledArm  # noqa: E402
from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError, Pose  # noqa: E402
from kinematics import frames, generate_urdf  # noqa: E402
from skills import cycle  # noqa: E402
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.dynamic_torque")

# Süpürmenin varsayılan noktaları §3'teki ESKİ tabloyla aynı seçildi
# (0.40 / 0.80 / 1.00 / 1.40 / 2.00 / 3.00) — yeni sayılar eskisinin tam
# karşısına konabilsin diye. 0.80 bugünkü ayardır.
_DEFAULT_MARGINS = (0.40, 0.80, 1.00, 1.40, 2.00, 3.00)


class TorqueReader(ProductionReader):
    """Üretim sahnesinden uygulanan motor torkunu da okur — adım atmadan.

    UretimOkuyucu'nun alt sınıfı çünkü okunacak yer, gövdenin bulunma yolu ve
    "ilerletme" yasağı birebir aynı; değişen yalnız hangi alanın alındığı.
    `getJointStates` her eklem için (konum, hız, tepki kuvvetleri, UYGULANAN
    MOTOR TORKU) döndürür ve dördüncüsü POSITION_CONTROL'de tavana kırpılmış
    hâldedir — doyum tam olarak o kırpmanın gerçekleştiği andır.

    TAVAN BURADA YENİDEN HESAPLANIR, sürücünün özel alanından okunmaz:
    URDF'in eklem başına `effort` değeri (getJointInfo[10]) çarpı ayardaki
    `force_margin_ratio`. Kural sim/pybullet_driver.py'deki ile aynı satırdır;
    ikinci kez yazılmasının sebebi, ölçüm aracının sürücünün içine uzanmaması
    (app/measure_collision.py'deki "gövde ADIYLA bulunur" ilkesi). Ayrışma
    ihtimali _kendini_sina() ile kapatılır.
    """

    def __init__(
        self, client: Any, robot_name: str, tip_link_name: str, force_margin_ratio: float
    ) -> None:
        super().__init__(client, robot_name, tip_link_name)
        self.joint_names = tuple(
            client.getJointInfo(self._body, idx)[1].decode()
            for idx in self._joint_indices
        )
        self.force_ceilings_nm = tuple(
            float(client.getJointInfo(self._body, idx)[10]) * force_margin_ratio
            for idx in self._joint_indices
        )
        # HIZ DA URDF'TEN OKUNUYOR (getJointInfo[11]) ve raporda torkun
        # YANINDA duruyor. Reduksiyonla alinan her Nm ayni oranda rad/s
        # odemesidir; tavani yazip hizi yazmamak torku bedava gostermek olur.
        # PAY UYGULANMADAN yaziliyor: surucunun hiz_pay_orani'ni raporu okuyan
        # kisi bilir ve iki farkli pay ayni sutunda karisirdi.
        self.speed_ceilings_rad_s = tuple(
            float(client.getJointInfo(self._body, idx)[11])
            for idx in self._joint_indices
        )

    def torque_and_configuration(self) -> tuple[tuple[float, ...], Any]:
        """Uygulanan motor torkları ve flanşın DÜNYA pozu. İlerletmez."""
        states = self._client.getJointStates(self._body, self._joint_indices)
        torques = tuple(abs(float(state[3])) for state in states)
        link = self._client.getLinkState(
            self._body, self._flange_index, computeForwardKinematics=1
        )
        return torques, Pose(position_m=tuple(link[4]), orientation_quat=tuple(link[5]))


class SaturationMeasurement:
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
    _CEILING_TOLERANCE = 1.001

    def __init__(
        self,
        target_z_m: float,
        ceilings_nm: Sequence[float],
        saturation_threshold: float,
        merge_radius_m: float = 0.0,
    ):
        self._target_z_m = float(target_z_m)
        self._ceilings_nm = list(ceilings_nm)
        self._saturation_limits_nm = [ceiling * saturation_threshold for ceiling in ceilings_nm]
        self._merge_radius_m = float(merge_radius_m)

        self.sample = 0
        self.saturated_samples = [0] * len(ceilings_nm)
        self.peak_torque_nm = [0.0] * len(ceilings_nm)
        # Düzlem altındaki her inişin en derin noktası (m, pozitif = girme).
        self.excursions_m: list[float] = []
        self._excursion_deepest_m: Optional[float] = None
        self._excursion_xy_m: Optional[tuple[float, float]] = None
        self._last_closed_xy_m: Optional[tuple[float, float]] = None

    def sample_once(
        self,
        torques_nm: Sequence[float],
        tcp_z_m: float,
        tcp_xy_m: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        self.sample += 1
        for order, torque in enumerate(torques_nm):
            if torque > self._ceilings_nm[order] * self._CEILING_TOLERANCE:
                raise DriverError(
                    f"applied torque exceeded the derived ceiling (joint {order}): {torque:.4f} > "
                    f"{self._ceilings_nm[order]:.4f} Nm"
                )
            if torque >= self._saturation_limits_nm[order]:
                self.saturated_samples[order] += 1
            if torque > self.peak_torque_nm[order]:
                self.peak_torque_nm[order] = torque

        penetration_m = self._target_z_m - tcp_z_m
        if penetration_m > 0.0:
            if self._excursion_deepest_m is None or penetration_m > self._excursion_deepest_m:
                self._excursion_deepest_m = penetration_m
                self._excursion_xy_m = tcp_xy_m
        elif self._excursion_deepest_m is not None:
            self._close_excursion()

    def _close_excursion(self) -> None:
        """AYNI HEDEFTEKİ ardışık dalışlar TEK iniş sayılır.

        Ölçüldü: kol hedefe dalıp düzlemin üstüne çıkıyor ve oturmadan önce
        bir kez daha dalabiliyor. Ham gruplama bunu iki iniş sayıyordu
        (20 turda 77 gezi / 60 iniş) ve her fazladan küçük gezi ortalamayı
        aşağı çekiyordu — yani ölçüm, ölçtüğü şeyi olduğundan iyi
        gösteriyordu.

        Birleştirme ölçütü bir ZAMAN SABİTİ DEĞİL, fiziksel bir uzunluktur:
        varış konum toleransı (`motion.position_tolerance_m`). İki dalışın yatay
        yeri o toleransın içindeyse kol AYNI komutlanan noktadadır, yani aynı
        iniştir. Ayrı deliklere ait dalışlar delik aralığı kadar uzaktır ve
        hiçbir zaman birleşmez.
        """
        depth_m = self._excursion_deepest_m
        xy_m = self._excursion_xy_m
        self._excursion_deepest_m = None
        self._excursion_xy_m = None
        if depth_m is None:
            return

        same_target = (
            self.excursions_m
            and xy_m is not None
            and self._last_closed_xy_m is not None
            and self._horizontal_distance_m(xy_m, self._last_closed_xy_m)
            <= self._merge_radius_m
        )
        if same_target:
            self.excursions_m[-1] = max(self.excursions_m[-1], depth_m)
        else:
            self.excursions_m.append(depth_m)
        self._last_closed_xy_m = xy_m

    @staticmethod
    def _horizontal_distance_m(
        left_side: tuple[float, float], right_side: tuple[float, float]
    ) -> float:
        return ((left_side[0] - right_side[0]) ** 2 + (left_side[1] - right_side[1]) ** 2) ** 0.5

    def shut_down(self) -> None:
        """Koşu bittiğinde açık kalan geziyi kaydeder (son iniş)."""
        if self._excursion_deepest_m is not None:
            self._close_excursion()

    def saturation_ratio_value(self, order: int) -> Optional[float]:
        return self.saturated_samples[order] / self.sample if self.sample else None


class TorqueSampledArm(SampledArm):
    """OrneklenenKol'un tork kardeşi — aynı noktada, aynı anda örnekler.

    Alt sınıf olmasının sebebi örnekleme NOKTASININ aynı olması: `bitti_mi()`
    hareket döngüsünün içinde her sim adımında tam bir kez çağrılır
    (skills/motion.py). Sürücünün geri kalanını aynen aktarma işi de bir
    kez yazılmış durumda. Değişen yalnız NE okunduğudur: geometri yerine
    uygulanan motor torku ve TCP'nin yüksekliği.
    """

    def is_done(self) -> bool:
        rounds_done = self._arm.is_done()
        torques_nm, flange_in_world = self._reader.torque_and_configuration()
        tool_in_world = frames.collides(flange_in_world, self._tool_offset_in_flange)
        position_m = tool_in_world.position_m
        self._measurement.sample_once(torques_nm, position_m[2], (position_m[0], position_m[1]))
        return rounds_done


def target_height_m(
    cell_cfg: dict[str, Any], part_cfg: dict[str, Any], scenario_cfg: dict[str, Any]
) -> float:
    """Komutlanan iniş düzleminin dünya z'si — aşmanın ölçüldüğü sıfır noktası.

    Plaka çalışma yüzeyinin üstünde durur; delik ağzı plakanın ÜST yüzeyidir
    (PROJE.md §3: dedektör pozu ağız düzleminde raporlar). İniş derinliği
    tarifte 0.0 olduğu için düzlem tam olarak o yüzeydir — bulunan her girme
    kolun KOMUTUNU AŞMASIDIR, komutun kendisi değil.

    Türetilen sayı koşu sonunda gerçek hedeflere karşı SINANIR
    (`_hedefi_dogrula`); ayrışırsa ölçüm durur.
    """
    surface_m = float(settings.get(cell_cfg, "cell.work_surface_height_m"))
    thickness_m = float(settings.get(part_cfg, "part.body.size_m")[2])
    touch_cfg = _touch_setting(scenario_cfg)
    descent_depth_m = float(settings.get(touch_cfg, "descent_depth_m"))
    return surface_m + thickness_m - descent_depth_m


def _touch_setting(scenario_cfg: dict[str, Any]) -> dict[str, Any]:
    """Tarifteki `dokun` adımının ayarı — app/measure_torque.py ile aynı arama."""
    for step in settings.get(scenario_cfg, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target and str(settings.get(at_each_target, "skill")) == "touch":
            return at_each_target
    raise DriverError("the recipe has no 'touch' step; overshoot cannot be measured")


def _verify_target(touches: Sequence[Any], target_z_m: float, tolerance_m: float) -> None:
    """Ayardan türetilen düzlem, kola FİİLEN verilen hedeflerle aynı mı.

    Ayrışırsa aşma sessizce yanlış bir sıfır noktasına göre ölçülürdü ve sayı
    "ölçülmüş" görünmesine rağmen anlamsız olurdu.
    """
    for touch_record in touches:
        if touch_record.target_pose_in_world is None:
            continue
        difference_m = abs(touch_record.target_pose_in_world.position_m[2] - target_z_m)
        if difference_m > tolerance_m:
            raise DriverError(
                "the derived descent plane does not match the commanded target: difference "
                f"{difference_m * 1000.0:.3f} "
                f"mm > {tolerance_m * 1000.0:.3f} mm"
            )


def _parse_ratios(text: str) -> tuple[str, dict[str, float]]:
    """"16" -> bütün eklemler 16:1 · "j2=16,j3=12" -> yalnız adı geçenler.

    "ayardan" config'dekini kullanır. Etiket ham metnin kendisidir: raporu
    okuyan kişi hangi oranın ölçüldüğünü tahmin etmemeli.
    """
    raw = text.strip()
    if raw in ("", "from_settings"):
        return ("from_settings", {})
    if "=" not in raw:
        ratio = float(raw)
        return (f"all-{raw}", {name: ratio for name in ("j1", "j2", "j3", "j4", "j5", "j6")})
    ratios: dict[str, float] = {}
    for part in raw.split(","):
        joint, value = (p.strip() for p in part.split("=", 1))
        ratios[joint] = float(value)
    return (raw.replace(",", "_").replace("=", "-"), ratios)


def _write_scaled_urdf(ratios: dict[str, float], label: str, folder: Path) -> str:
    """Verilen redüksiyonla geçici URDF üretir — depodaki dosyaya DOKUNMAZ.

    Oran, URDF'in KENDİ üreticisinden geçer (kinematics/generate_urdf): tork ve
    hız orada tek bir formülden türetiliyor, yani bu araç ikinci bir tahrik
    modeli taşımıyor. Aksi hâlde araç ile üretici ayrışabilir ve süpürme,
    inşa edilmeyecek bir kolu ölçerdi.
    """
    cfg = settings.load("arm_design.yaml")
    if ratios:
        cfg["design"]["drive"]["gear_ratio"].update(ratios)
    path = folder / f"arm_ratio_{label}.urdf"
    path.write_text(generate_urdf.generate(cfg), encoding="utf-8")
    return str(path)


def run_one_margin(
    force_margin_ratio: float,
    options: argparse.Namespace,
    ratio_label: str = "from_settings",
    urdf_path: Optional[str] = None,
) -> dict[str, Any]:
    """Tek bir `force_margin_ratio` değeriyle koşar ve üç sayıyı döndürür.

    SAHNE HER DEĞER İÇİN YENİDEN KURULUR. Zorunlu: eklem kuvvet tavanları
    bağlanma anında bir kez okunuyor (sim/pybullet_driver.py, `_limitleri_oku`),
    yani payı koşu ortasında değiştirmek hiçbir şeyi değiştirmezdi. Yeniden
    kurmanın yan faydası var: parça yerleştirme üreteci de tarif dosyasındaki
    tohumdan yeniden kuruluyor (sim/scene.py), yani her pay AYNI yerleşim
    dizisini görüyor ve sayılar karşılaştırılabilir kalıyor.
    """
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    scenario_cfg = settings.load(options.scenario)

    # Ayar DOSYASI değil, yüklenmiş sözlük ezilir — koşu bittiğinde depoda
    # değişmiş bir dosya kalmaz (app/measure_collision.py'deki `--setting` ilkesi).
    robot_cfg["limits"]["force_margin_ratio"] = float(force_margin_ratio)
    if urdf_path is not None:
        # Mutlak yol: sim/pybullet_driver._urdf_yolunu_coz DEPO_KOKU ile
        # birleştiriyor ve mutlak yol birleştirmeyi kendiliğinden yutuyor.
        robot_cfg["robot"]["urdf"]["path"] = urdf_path
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    part_cfg = settings.load(
        options.part or settings.get(scenario_cfg, "scenario.part")
    )
    target_z_m = target_height_m(cell_cfg, part_cfg, scenario_cfg)

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        camera.disconnect()
        arm.disconnect()
        raise DriverError("this measurement is not possible on a real cell: there is no part scene")

    reader = TorqueReader(
        arm.client(),
        str(settings.get(robot_cfg, "robot.name")),
        str(settings.get(robot_cfg, "robot.tip_link_name")),
        float(force_margin_ratio),
    )
    measurement = SaturationMeasurement(
        target_z_m,
        reader.force_ceilings_nm,
        options.saturation_threshold,
        # Aynı hedefteki ardışık dalışları birleştirme yarıçapı: kolun varış
        # konum toleransı. Ayrı deliklere ait dalışlar bundan çok daha uzaktır.
        float(settings.get(robot_cfg, "motion.position_tolerance_m")),
    )

    cell = Cell(
        arm=TorqueSampledArm(arm, measurement, reader, factory.tool_offset(cell_cfg)),
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )

    touches: list[Any] = []
    rounds: list[Any] = []
    try:
        for _ in range(options.rounds):
            part_scene.place()
            round_no = cycle.run_one_round(cell, scenario_cfg)
            rounds.append(round_no)
            for record in round_no.tours:
                touches.extend(record.tour.touches)
    finally:
        measurement.shut_down()
        camera.disconnect()
        arm.disconnect()

    _verify_target(touches, target_z_m, options.target_tolerance_m)
    return _report(
        force_margin_ratio, reader, measurement, touches, options.watched_joint,
        ratio_label, rounds,
    )


def _report(
    force_margin_ratio: float,
    reader: TorqueReader,
    measurement: SaturationMeasurement,
    touches: Sequence[Any],
    watched_joint: str,
    ratio_label: str = "from_settings",
    rounds: Sequence[Any] = (),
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
    order = reader.joint_names.index(watched_joint)
    successful_ones = [d for d in touches if d.success]
    # İşaret KORUNUR (skills/results.py): negatif = bastırıyor. Mutlak
    # değer alınsaydı bastırma ile hedefe hiç değmemek aynı sayıya düşerdi.
    settled_mm = [d.vertical_error_m * 1000.0 for d in successful_ones]
    excursions_mm = [excursion * 1000.0 for excursion in measurement.excursions_m]
    measurable = bool(successful_ones)

    # HIZIN BEDELİ AYNI SATIRDA DURUYOR. Redüksiyonla alınan her Nm, aynı
    # oranda rad/s ödemesidir; tavanı yazıp hızı yazmamak, torku bedava
    # göstermek olurdu — §5'in 2026-09-07'de düzeltilen hatası tam buydu.
    completed_count = [t for t in rounds if t.completed]
    report = {
        "gear_ratio": ratio_label,
        "force_margin_ratio": round(force_margin_ratio, 3),
        f"{watched_joint}_ceiling_nm": round(reader.force_ceilings_nm[order], 4),
        f"{watched_joint}_speed_rad_s": round(reader.speed_ceilings_rad_s[order], 4),
        "round": len(rounds),
        "completed_rounds": len(completed_count),
        "failed_scans": sum(1 for t in rounds if t.failed_scan is not None),
        "round_time_s": (
            round(statistics.mean([t.round_duration_s for t in completed_count]), 2)
            if completed_count else None
        ),
        f"{watched_joint}_max_torque_nm": round(measurement.peak_torque_nm[order], 4),
        f"{watched_joint}_saturated_samples": measurement.saturated_samples[order],
        f"{watched_joint}_saturation_ratio": _round_one(measurement.saturation_ratio_value(order)),
        "sample": measurement.sample,
        "descent": len(touches),
        "successful_descents": len(successful_ones),
        "failed_descents": len(touches) - len(successful_ones),
        # --- geçici aşma: düzlem altı gezilerin en derin noktaları ---
        "tour_count": len(excursions_mm) if measurable else None,
        "overshoot_mean_mm": _rounded(excursions_mm, statistics.mean) if measurable else None,
        "overshoot_deepest_mm": _rounded(excursions_mm, max) if measurable else None,
        # --- oturmuş sapma: iniş bittiğinde okunan (işaretli) ---
        "settled_mean_mm": _rounded(settled_mm, statistics.mean),
        "settled_deepest_mm": _rounded(settled_mm, min),
        # "yalnız J2 doyuyor" iddiası her koşuda yeniden yazılır, varsayılmaz.
        "saturation_all_joints": _dependent_joints(reader, measurement),
    }
    if not measurable:
        report["not_measured"] = "no_descent_completed"
    elif len(excursions_mm) != len(successful_ones):
        # Her başarılı iniş tam bir gezi üretmeli. Ayrışma, gruplamanın
        # ya da yörüngenin beklenmedik olduğunu söyler; sayı yine yazılır
        # ama işaretlenir — sessizce ortalamaya karışmaz.
        report["tour_descent_mismatch"] = len(excursions_mm) - len(successful_ones)
    return report


def _dependent_joints(reader: TorqueReader, measurement: SaturationMeasurement) -> dict[str, float]:
    """Doyan BAŞKA eklem var mı — "yalnız J2 doyuyor" iddiasının sınavı.

    §3 bunu 2026-09-06'da ölçmüştü ("J3 en fazla %74, J4 %7, J1 ve J5 sıfır").
    Düzeltmeden sonra hâlâ öyle mi, varsayılmaz: her koşuda yeniden yazılır.
    """
    return {
        name: round(measurement.saturation_ratio_value(order) or 0.0, 4)
        for order, name in enumerate(reader.joint_names)
    }


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)
    log.setup(settings.get(settings.load("cell.yaml"), "log"))

    log.event(
        _logger, "torque_sweep_started",
        margin=list(options.margin), ratio=list(options.ratio), round_no=options.rounds,
        watched_joint=options.watched_joint,
    )

    reports: list[dict[str, Any]] = []
    ratios = [_parse_ratios(o) for o in options.ratio]
    with tempfile.TemporaryDirectory(prefix="dynamic_torque_") as temporary:
        folder = Path(temporary)
        for margin, (ratio_label, ratio) in itertools.product(options.margin, ratios):
            urdf_path = _write_scaled_urdf(ratio, ratio_label, folder) if ratio else None
            try:
                report = run_one_margin(margin, options, ratio_label, urdf_path)
            except DriverError as error_of:
                log.error(
                    _logger, "margin_not_measured",
                    force_margin_ratio=margin, gear_ratio=ratio_label,
                    reason=type(error_of).__name__, message=str(error_of),
                )
                return 1
            reports.append(report)
            log.event(_logger, "margin_measured", **report)

    _series_report(reports, options.watched_joint)
    return 0


def _series_report(reports: Sequence[dict[str, Any]], watched_joint: str) -> None:
    """Süpürmenin kendisi — dizin nerede olduğu ancak yan yana görülür.

    "Diz" diye tek bir eşik ilan EDİLMEZ: doyumun sıfırlandığı ve aşmanın
    doyduğu pay yazılır, yorumu §5'e insan yazar. Araç ölçer, karar vermez.
    """
    unsaturated = [r for r in reports if r[f"{watched_joint}_saturated_samples"] == 0]
    log.event(
        _logger, "sweep_done",
        measured_margin=len(reports),
        first_unsaturated_margin=unsaturated[0]["force_margin_ratio"] if unsaturated else None,
        first_unsaturated_ceiling_nm=(
            unsaturated[0][f"{watched_joint}_ceiling_nm"] if unsaturated else None
        ),
        min_overshoot_mm=min(
            (r["overshoot_deepest_mm"] for r in reports if r["overshoot_deepest_mm"] is not None),
            default=None,
        ),
    )


def _rounded(values: Sequence[float], function, digits: int = 4):
    """Boş listede None — "ölçülmedi" ile "sıfır çıktı" karışmasın."""
    return round(function(values), digits) if values else None


def _round_one(value: Optional[float], digits: int = 4):
    return round(value, digits) if value is not None else None


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="J2 saturation and press-down; measures the lower torque bound of §5"
    )
    parser.add_argument(
        "--margin",
        type=float,
        action="append",
        help=(
            "force_margin_ratio values to sweep; may be given more than once (default: "
            f"{' '.join(str(p) for p in _DEFAULT_MARGINS)})"
        ),
    )
    parser.add_argument(
        "--ratio", action="append",
        help=(
            "gear ratios to sweep: '16' (all joints) or 'j2=16,j3=12'; may be given more than "
            "once. 'from_settings' uses the configured value (default). Unlike --margin this is "
            "physical: the ratio changes torque and speed together, --margin changes torque only"
        ),
    )
    parser.add_argument(
        "--rounds", type=int, default=5, help="number of rounds for each margin or ratio",
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file",
    )
    parser.add_argument("--part", help="take the part recipe from here")
    parser.add_argument(
        "--watched-joint", default="j2",
        help="joint whose saturation is reported (name in the URDF)",
    )
    parser.add_argument(
        "--saturation-threshold", type=float, default=0.999,
        help="applied torque above this fraction of the ceiling counts as saturation",
    )
    parser.add_argument(
        "--target-tolerance-m", type=float, default=0.001,
        help=(
            "largest allowed difference between the descent plane derived from the settings and "
            "the commanded target"
        ),
    )
    options = parser.parse_args(argv)
    if not options.ratio:
        options.ratio = ["from_settings"]
    if not options.margin:
        options.margin = list(_DEFAULT_MARGINS)
    return options


if __name__ == "__main__":
    sys.exit(main())
