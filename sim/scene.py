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

from common import calibration, log, settings
from common import part_model as part_model_module
from common.part_model import HoleModel, PartModel
from driver.base import DriverError, Pose
from kinematics import frames

_logger = logging.getLogger(__name__)

STATE_EMPTY = "bos"
STATE_FILLED = "dolu"


@dataclass(frozen=True)
class Hole:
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

    name: str
    row: Optional[int]
    col: Optional[int]
    center_pose_in_world: Pose
    center_pose_in_part: Pose
    diameter_m: float
    kind: str
    state: str


DEFECT_NOT_DRILLED = "acilmamis"
DEFECT_SHIFTED = "kaymis"  # değer: parça x ekseninde metre cinsinden kayma
DEFECT_OVERSIZED = "buyuk"  # değer: yarıçap çarpanı


def _read_defects(
    records: Sequence[dict[str, Any]],
) -> dict[tuple[int, int], tuple[str, float]]:
    """[{satir_sutun: [r, c], tur: ..., deger: ...}] -> {(r, c): (tur, deger)}."""
    result: dict[tuple[int, int], tuple[str, float]] = {}
    for record in records:
        round_no = str(record["tur"])
        if round_no not in (DEFECT_NOT_DRILLED, DEFECT_SHIFTED, DEFECT_OVERSIZED):
            raise ValueError(f"bilinmeyen kusur turu: {round_no}")
        row, col = record["satir_sutun"]
        result[(int(row), int(col))] = (round_no, float(record.get("deger", 0.0)))
    return result


class PartScene:
    """Simülasyona parça koyar ve gerçek konumlarını bildirir."""

    def __init__(
        self,
        part_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
        client: bullet_client.BulletClient,
    ) -> None:
        # İki ayrı ayar okunur ve karıştırılmaz:
        #   parca_cfg  parçanın fiziksel gerçeği + simulasyon.* çizim bölümü
        #   hucre_cfg  çalışma yüzeyinin yüksekliği (parçanın değil hücrenin
        #              bilgisi; aynı plaka başka masaya konabilir)
        self._cfg = part_cfg
        self._cell_cfg = cell_cfg
        self._client = client
        # Model tek yerden okunur (common/part_model.py); eşleştirici ve
        # görev katmanı da aynı modeli görür. Sahne onun üzerine yalnız
        # sim'e özgü gerçek değerleri (durum, dünya pozu) ekler.
        self._model = part_model_module.load(part_cfg)
        self._filled_set = {
            (int(row), int(col))
            for row, col in settings.if_present(
                part_cfg, "simulasyon.delikler.dolu_olanlar", []
            )
        }
        # Kasıtlı kusurlar: kalite kontrolün yakalaması gereken test verisi.
        # `dolu_olanlar` gibi yalnız simülasyona aittir; gerçek hücrede
        # kusuru parça getirir, biz çizmeyiz.
        self._defects = _read_defects(
            settings.if_present(part_cfg, "simulasyon.kusurlar", []) or []
        )
        self._body_id: Optional[int] = None
        self._part_pose_in_world: Optional[Pose] = None
        self._holes: list[Hole] = []

        # Üreteç bir kez kurulur. Her yerlestir() çağrısında yeniden tohumlansaydı
        # parça her seferinde aynı yere konardı ve arka arkaya yüz tur çeviren
        # ölçüm tek bir yerleşimi yüz kez ölçmüş olurdu. Tohum burada verildiği
        # için tekrarlanabilirlik korunur: aynı tohum aynı **diziyi** üretir.
        self._picker = random.Random(
            settings.if_present(part_cfg, "simulasyon.yerlesim.tohum")
        )

    # --- sim ayarları -----------------------------------------------------

    def _sim_setting(self, path: str):
        """Tarifin simulasyon.* alanı; yoksa hücrenin varsayılanı.

        ÖĞRETİLEN TARİFTE BU BÖLÜM YOKTUR ve olmaması doğrudur: öğretme
        gerçek bir parçayı ölçer, sahne süslemesi üretmez (vision/teaching.py).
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
        value = settings.if_present(self._cfg, f"simulasyon.{path}")
        if value is not None:
            return value
        return settings.get(
            self._cell_cfg, f"hucre.parca.simulasyon_varsayilanlari.{path}"
        )

    def set_defects(
        self,
        filled_ones: Sequence[tuple[int, int]],
        defects: Sequence[dict[str, Any]] = (),
    ) -> None:
        """Bir sonraki `yerlestir()` için hangi deliklerin dolu/kusurlu çizileceği.

        Ölçüm araçları içindir: kusurlu parçayı tarif dosyasını düzenlemeden
        kurar. Gerçek konumlar (`delikler()`) tarifteki yerinde kalır; kusur
        yalnız ÇİZİMİ değiştirir, yani sahne kusuru dedektöre hiç söylemez.
        """
        self._filled_set = {(int(r), int(c)) for r, c in filled_ones}
        self._defects = _read_defects(defects)

    # --- kurulum ----------------------------------------------------------

    def place(self, pose_in_world: Optional[Pose] = None) -> Pose:
        """Parçayı sahneye koyar ve dünya çerçevesindeki pozunu döndürür.

        Poz verilmezse ayar dosyasındaki aralıklardan rastgele seçilir —
        parçanın masaya elle, her seferinde farklı konması budur.
        Yeniden çağrılırsa önceki gövde kaldırılır.
        """
        self.remove_part()

        self._part_pose_in_world = pose_in_world or self._random_pose()
        self._body_id = self._make_body(self._part_pose_in_world)
        self._holes = self._make_holes(self._part_pose_in_world)

        log.event(
            _logger,
            "parca_yerlesti",
            name=settings.get(self._cfg, "parca.ad"),
            position_m=self._part_pose_in_world.position_m,
            hole_count=len(self._holes),
            empty_hole=len(self.empty_holes()),
        )
        return self._part_pose_in_world

    def remove_part(self) -> None:
        """Parçayı sahneden çıkarır. Konmamışsa hata değildir."""
        if self._body_id is not None:
            self._client.removeBody(self._body_id)
            self._body_id = None
        self._part_pose_in_world = None
        self._holes = []

    # --- gerçek değerler (ölçüm için) -------------------------------------

    def part_pose_in_world(self) -> Pose:
        """Parçanın gerçek pozu. Dedektörün bulduğu pozla karşılaştırılır."""
        if self._part_pose_in_world is None:
            raise DriverError("parca henuz yerlestirilmedi")
        return self._part_pose_in_world

    def model(self) -> PartModel:
        """Parçanın tarifi — eşleştiricinin oturtacağı model.

        Bu gerçek değer DEĞİLDİR: üretimde de bilinen bilgidir (tarif
        dosyasından gelir), o yüzden dedektör hattına verilmesi meşrudur.
        Gerçek değerler delikler() ve parca_pozu_dunyada()'dır.
        """
        return self._model

    def holes(self) -> tuple[Hole, ...]:
        """Bütün deliklerin gerçek tanımı."""
        return tuple(self._holes)

    def empty_holes(self) -> tuple[Hole, ...]:
        """Kolun gitmesi beklenen delikler."""
        return tuple(hole for hole in self._holes if hole.state == STATE_EMPTY)

    # --- üretim -----------------------------------------------------------

    def _random_pose(self) -> Pose:
        """Ayardaki aralıklardan bir yerleşim seçer.

        Ardışık çağrılar farklı yerleşimler üretir; tohum sabitse üretilen
        dizi tekrarlanabilirdir. Plaka yüzeyin üstüne oturur, z kalınlıktan
        türetilir — ayarda ikinci kez yazılmaz.
        """
        picker = self._picker

        x_min, x_max = self._sim_setting("yerlesim.rastgele.x_araligi_m")
        y_min, y_max = self._sim_setting("yerlesim.rastgele.y_araligi_m")
        # Yaw aralığı yerleşimin değil PARÇANIN bilgisidir (besleme yönü) ve
        # eşleştirici de aynı aralığı öncel olarak kullanır. Aynı sayı iki
        # yerde durursa biri güncellenip diğeri unutulur, ölçüm sessizce
        # anlamsızlaşır.
        yaw_min, yaw_max = settings.get(self._cfg, "parca.yonelim_onceli.yaw_araligi_rad")

        return Pose.from_rpy(
            [
                picker.uniform(float(x_min), float(x_max)),
                picker.uniform(float(y_min), float(y_max)),
                self._center_height_m(),
            ],
            [0.0, 0.0, picker.uniform(float(yaw_min), float(yaw_max))],
        )

    def _make_body(self, pose_in_world: Pose) -> int:
        half_size = [
            dimension / 2.0 for dimension in settings.get(self._cfg, "parca.govde.boyut_m")
        ]
        collision = self._client.createCollisionShape(pb.GEOM_BOX, halfExtents=half_size)
        visual = self._client.createVisualShape(
            pb.GEOM_BOX,
            halfExtents=half_size,
            rgbaColor=self._sim_setting("govde.renk_rgba"),
        )

        # Delikler ve vida başları gövdenin çocuk şekilleridir; tek gövde
        # olarak yerleştirilince parça hareket ettiğinde birlikte hareket eder.
        child_visuals, child_positions = self._hole_visuals()

        return self._client.createMultiBody(
            baseMass=float(self._sim_setting("govde.kutle_kg")),
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=pose_in_world.position_m,
            baseOrientation=pose_in_world.orientation_quat,
            linkMasses=[0.0] * len(child_visuals),
            linkCollisionShapeIndices=[-1] * len(child_visuals),
            linkVisualShapeIndices=child_visuals,
            linkPositions=child_positions,
            linkOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(child_visuals),
            linkInertialFramePositions=[(0.0, 0.0, 0.0)] * len(child_visuals),
            linkInertialFrameOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(child_visuals),
            linkParentIndices=[0] * len(child_visuals),
            linkJointTypes=[pb.JOINT_FIXED] * len(child_visuals),
            linkJointAxis=[(0.0, 0.0, 0.0)] * len(child_visuals),
        )

    def _hole_visuals(self) -> tuple[list[int], list[tuple[float, float, float]]]:
        """Her delik için görsel şekil ve parça çerçevesindeki yerini üretir.

        Boş delik: yüzeye gömülü koyu silindir (delik ağzı gibi görünür).
        Dolu delik: yüzeyden çıkan açık renkli silindir (vida başı).

        DİKKAT: pim deliği ile vida deliği AYNI çizilir. Bu kasıtlıdır —
        gerçekte de optik olarak ayırt edilemezler; ayrımı yapan şey görüntü
        değil parça modelidir. Sahne ikisini farklı renkte çizseydi dedektöre
        gerçek hayatta olmayan bir ipucu vermiş olurduk ve kimlik atamayı
        test etmek yerine kandırırdık.
        """
        depth = float(settings.get(self._cfg, "parca.delikler.derinlik_m"))
        protrusion = float(settings.get(self._cfg, "parca.delikler.dolu_cikinti_m"))
        empty_color = self._sim_setting("delikler.renk_rgba")
        filled_color = self._sim_setting("delikler.dolu_renk_rgba")
        top_surface_z = self._body_thickness_m() / 2.0

        visuals: list[int] = []
        positions: list[tuple[float, float, float]] = []
        for recipe in self._model.holes:
            filled = self._state(recipe) == STATE_FILLED
            height = protrusion if filled else depth
            defect = self._defects.get((recipe.row, recipe.col))
            radius = recipe.diameter_m / 2.0
            color = filled_color if filled else empty_color
            shift_x = 0.0
            if defect is not None:
                round_no, value = defect
                if round_no == DEFECT_NOT_DRILLED:
                    # Delik hiç açılmamış. Gövde renginde tam boy silindir
                    # denendi: gölgeleme yüzeyde koyu bir halka bırakıyor ve
                    # dedektör yarım bir delik görüyordu (ölçüldü, 8.3 mm,
                    # 'hatali'). Çocuk şekil listesi hizalı kalmak zorunda
                    # olduğu için şekil duruyor ama binde bir yarıçapta.
                    color = self._sim_setting("govde.renk_rgba")
                    filled = False
                    height = depth
                    radius *= 0.001
                elif round_no == DEFECT_OVERSIZED:
                    radius *= value
                elif round_no == DEFECT_SHIFTED:
                    shift_x = value
            visuals.append(
                self._client.createVisualShape(
                    pb.GEOM_CYLINDER,
                    radius=radius,
                    length=height,
                    rgbaColor=color,
                )
            )
            # Boş delik yüzeyin altına gömülür, dolu delik üstüne çıkar.
            center_z = top_surface_z + (height / 2.0 if filled else -height / 2.0)
            positions.append(
                (
                    recipe.center_xy_in_part_m[0] + shift_x,
                    recipe.center_xy_in_part_m[1],
                    center_z,
                )
            )
        return visuals, positions

    def _make_holes(self, part_pose_in_world: Pose) -> list[Hole]:
        """Deliklerin gerçek konumlarını hesaplar.

        Delik ağzı plakanın üst yüzeyindedir; uç oraya inecek. Yönelim parçanın
        yönelimidir — delik ekseni plaka normaliyle aynıdır.
        """
        top_surface_z = self._body_thickness_m() / 2.0

        holes: list[Hole] = []
        for recipe in self._model.holes:
            center_pose_in_part = Pose(
                position_m=(
                    recipe.center_xy_in_part_m[0],
                    recipe.center_xy_in_part_m[1],
                    top_surface_z,
                ),
                orientation_quat=(0.0, 0.0, 0.0, 1.0),
            )
            holes.append(
                Hole(
                    name=recipe.name,
                    row=recipe.row,
                    col=recipe.col,
                    center_pose_in_world=frames.collides(
                        part_pose_in_world, center_pose_in_part
                    ),
                    center_pose_in_part=center_pose_in_part,
                    diameter_m=recipe.diameter_m,
                    kind=recipe.kind,
                    state=self._state(recipe),
                )
            )
        return holes

    def _state(self, hole: HoleModel) -> str:
        """Deliğin sim'deki gerçek durumu: bos | dolu.

        Durum MODELE AİT DEĞİLDİR ve bilerek orada tutulmaz: gerçek üretimde
        hangi deliğin dolu olduğu önceden bilinmez, görüntüden gelir.
        simulasyon.delikler.dolu_olanlar sahnenin test verisidir — gerçek
        hücrede karşılığı yoktur, tıpkı parçayı ışınlamak gibi. Parça
        tarifinin simulasyon.* bölümünde durmasının sebebi budur.
        """
        if hole.row is None or hole.col is None:
            return STATE_EMPTY
        return STATE_FILLED if (hole.row, hole.col) in self._filled_set else STATE_EMPTY

    # --- küçük yardımcılar ------------------------------------------------

    def _body_thickness_m(self) -> float:
        return float(settings.get(self._cfg, "parca.govde.boyut_m")[2])

    def _center_height_m(self) -> float:
        """Plaka merkezinin dünya z'si: çalışma yüzeyi + yarım kalınlık.

        Yüzey yüksekliği HÜCRE ayarından gelir, parça tarifinden değil: aynı
        plaka başka yükseklikteki bir masaya konabilir. Dedektör de ışını
        aynı anahtardan okuduğu düzlemle keser (vision/plate_detector.py);
        sayı tek yerde durduğu için ikisi ayrışamaz.
        """
        surface = float(
            settings.get(self._cell_cfg, "hucre.calisma_yuzeyi_yuksekligi_m")
        )
        return surface + self._body_thickness_m() / 2.0

    def top_surface_height_m(self) -> float:
        """Plakanın üst yüzeyinin dünya z'si.

        Piksel→dünya projeksiyonunda ışının kesileceği düzlem budur
        (vision/projection.py). Ayardan türetilir, kodda sabit değildir.
        """
        return self._center_height_m() + self._body_thickness_m() / 2.0


class Chessboard:
    """Kalibrasyon hedefini simülasyona koyar — yalnız simülasyonda.

    Gerçek hücrede operatör basılı bir tahtayı masaya koyar; orada bu işin
    yazılım karşılığı yoktur. `app/calibrate_intrinsics.py` iki ortamda da aynı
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
        calibration_cfg: dict[str, Any],
        client: bullet_client.BulletClient,
    ) -> None:
        self._cfg = calibration_cfg
        self._client = client
        self._body_id_of: Optional[int] = None

        inner_corners = settings.get(calibration_cfg, "ic_kose")
        self._inner_corners = (int(inner_corners[0]), int(inner_corners[1]))
        self._square_m = float(settings.get(calibration_cfg, "kare_m"))
        # İç köşe sayısı kare sayısının bir eksiğidir: 9x6 iç köşe = 10x7 kare.
        self._square_count = (self._inner_corners[0] + 1, self._inner_corners[1] + 1)

    # --- arayüz ----------------------------------------------------------

    def inner_corners(self) -> tuple[int, int]:
        """cv2.findChessboardCorners'ın beklediği (sutun, satir) iç köşe sayısı."""
        return self._inner_corners

    def square_m(self) -> float:
        return self._square_m

    def object_points(self) -> np.ndarray:
        """İç köşelerin tahta çerçevesindeki 3B konumları (z = 0).

        Hesap common/calibration.py'de: gerçek hücrede tahta NESNESİ yoktur
        (operatör masaya koyar) ve ölçüm araçları aynı sayıları oradan alır.
        İki kopya olsaydı ayrışabilirlerdi ve sonuç metre mertebesinde hata
        olurdu (o dosyadaki açıklama).
        """
        return calibration.object_points(self._cfg)

    def place(self, pose_in_world: Pose) -> Pose:
        """Tahtayı sahneye koyar. Yeniden çağrılırsa öncekini kaldırır."""
        self.remove_part()

        gen = self._square_count[0] * self._square_m
        load_height = self._square_count[1] * self._square_m
        thickness_px = float(settings.get(self._cfg, "taban_kalinligi_m"))

        base = self._client.createVisualShape(
            pb.GEOM_BOX,
            halfExtents=[gen / 2.0, load_height / 2.0, thickness_px / 2.0],
            rgbaColor=settings.get(self._cfg, "acik_renk_rgba"),
        )
        visuals, positions = self._square_visuals(gen, load_height, thickness_px)

        self._body_id_of = self._client.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=-1,
            baseVisualShapeIndex=base,
            basePosition=pose_in_world.position_m,
            baseOrientation=pose_in_world.orientation_quat,
            linkMasses=[0.0] * len(visuals),
            linkCollisionShapeIndices=[-1] * len(visuals),
            linkVisualShapeIndices=visuals,
            linkPositions=positions,
            linkOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(visuals),
            linkInertialFramePositions=[(0.0, 0.0, 0.0)] * len(visuals),
            linkInertialFrameOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(visuals),
            linkParentIndices=[0] * len(visuals),
            linkJointTypes=[pb.JOINT_FIXED] * len(visuals),
            linkJointAxis=[(0.0, 0.0, 0.0)] * len(visuals),
        )
        log.event(
            _logger,
            "kalibrasyon_hedefi_konuldu",
            inner_corners=list(self._inner_corners),
            square_m=self._square_m,
            position_m=pose_in_world.position_m,
        )
        return pose_in_world

    def remove_part(self) -> None:
        if self._body_id_of is not None:
            self._client.removeBody(self._body_id_of)
            self._body_id_of = None

    # --- üretim ----------------------------------------------------------

    def _square_visuals(
        self, gen: float, load_height: float, thickness_px: float
    ) -> tuple[list[int], list[tuple[float, float, float]]]:
        """Koyu kareler tabanın üstüne, satranç düzeninde oturur."""
        dark_color = settings.get(self._cfg, "koyu_renk_rgba")
        relief = float(settings.get(self._cfg, "kare_kabartmasi_m"))

        visuals: list[int] = []
        positions: list[tuple[float, float, float]] = []
        for col in range(self._square_count[0]):
            for row in range(self._square_count[1]):
                if (col + row) % 2 == 0:
                    continue
                visuals.append(
                    self._client.createVisualShape(
                        pb.GEOM_BOX,
                        halfExtents=[
                            self._square_m / 2.0,
                            self._square_m / 2.0,
                            relief / 2.0,
                        ],
                        rgbaColor=dark_color,
                    )
                )
                positions.append(
                    (
                        (col + 0.5) * self._square_m - gen / 2.0,
                        (row + 0.5) * self._square_m - load_height / 2.0,
                        (thickness_px + relief) / 2.0,
                    )
                )
        return visuals, positions
