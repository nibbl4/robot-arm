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

from common import log, settings
from driver.base import Pose
from driver.camera import Frame, Intrinsics
from vision import projection
from vision.detector import (
    KIND_HOLE,
    KIND_PART,
    STATE_EMPTY,
    STATE_FAULTY,
    STATE_FILLED,
    Detection,
    Detector,
    DetectorError,
)
from vision.diagnostics import Diagnostics, HoleFiltering

_logger = logging.getLogger(__name__)

_PLANE_BOTTOM = "dip"
_PLANE_MOUTH = "mouth"

_THRESHOLD_OTSU = "otsu"


class _PlateSearch(NamedTuple):
    """Plaka aramasının sonucu — bulunan kutu ve aramanın kendisi.

    elenen_kutu, kutu None iken doludur: alan süzgecine takılan EN BÜYÜK
    kontur. İkisi aynı anda dolu olmaz.
    """

    box: Optional[np.ndarray]
    plate_candidate_count: int
    rejected_box: Optional[np.ndarray]


def _empty_filtering() -> HoleFiltering:
    """Delik aramasının hiç başlamadığı hâl — yüzey parlaklığı ölçülemedi."""
    return HoleFiltering(
        contour=0, out_of_area=0, clipped=0, no_center=0,
        projection_error=0, accepted=0,
    )


class _HoleSearch(NamedTuple):
    """Delik aramasının sonucu — bulunanlar VE elenenler.

    `_PlakaAramasi`'nın ikizi ve aynı sebeple var: arama kendini
    raporlamazsa "neden bulunamadı" sorusunun cevabı fonksiyonun içinde
    kalır. Faz 18 PR 6a'ya kadar dört eleme kapısının üçü hiçbir iz
    bırakmıyordu.
    """

    detections: list
    filtering: HoleFiltering


class PlateDetector(Detector):
    """Açık renkli plaka üzerindeki koyu delikleri bulan klasik dedektör."""

    def __init__(
        self,
        vision_cfg: dict[str, Any],
        part_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
    ) -> None:
        # Üç ayar üç ayrı soruyu cevaplar ve karıştırılmazlar:
        #   vision_cfg  ALGILAMA eşikleri (nasıl bakılır)
        #   parca_cfg   parçanın FİZİKSEL ölçüleri (ne aranır) — yalnız
        #               parca.* okunur, simulasyon.* bölümüne BAKILMAZ
        #   hucre_cfg   çalışma yüzeyinin yüksekliği (nereye bakılır)
        self._cfg = vision_cfg
        self._part_cfg = part_cfg
        self._cell_cfg = cell_cfg

        self._projection_plane = str(
            settings.get(vision_cfg, "detector.hole.projection_plane")
        )
        if self._projection_plane not in (_PLANE_BOTTOM, _PLANE_MOUTH):
            raise DetectorError(
                f"unknown hole projection plane: {self._projection_plane}"
            )

        # Eşikleme yöntemi tek seçenekli ama ayardan DOĞRULANIR. Okunmasaydı
        # 'esikleme: adaptif' yazan biri sessizce Otsu ile koşar ve ayarın
        # yalan söylediğini ancak sonuçlar tutmayınca anlardı.
        self._thresholding = str(settings.get(vision_cfg, "detector.plate.thresholding"))
        if self._thresholding != _THRESHOLD_OTSU:
            raise DetectorError(
                f"unknown plate thresholding method: {self._thresholding}"
            )

    # --- arayüz ----------------------------------------------------------

    def find(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> list[Detection]:
        """Detector sözleşmesi — tanıyı atan ince sarmalayıcı.

        Asıl yol `bul_ve_tani`. Tanı isteğe bağlı bir yetenek olduğu için
        (vision/diagnostics.py) arayüz metodu sade kalıyor.
        """
        return self.find_with_diagnostics(frame, intrinsics_of, camera_pose_in_world)[0]

    def find_with_diagnostics(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> tuple[list[Detection], Diagnostics]:
        """Tespitleri ve karenin teşhis sayılarını birlikte üretir.

        Tanı ÜRETİLİR AMA HİÇBİR KARARA GİRMEZ (Faz 18 PR 4). Buradan dönen
        `Tani` yalnız operatör ekranına gider; tek bir eşiği, elemeyi ya da
        sınıflandırmayı beslemez. Kararın değişmemesi, §3 rakamlarının bit
        düzeyinde kıpırdamamasının da sebebidir.
        """
        if frame.color is None or frame.color.size == 0:
            raise DetectorError("empty frame")

        gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
        top_surface_z = self._top_surface_height_m()

        # Ölçek: bir pikselin plaka yüzeyinde kaç metreye denk geldiği. Bütün
        # boyut eşikleri buradan türetilir; ayarda piksel yazmıyoruz.
        scale_m = projection.metres_per_pixel(
            intrinsics_of, camera_pose_in_world, top_surface_z
        )

        search_result = self._find_plate(gray, scale_m)
        plate_box = search_result.box
        detections: list[Detection] = []

        if plate_box is not None:
            detections.append(
                self._plate_detection(
                    plate_box, intrinsics_of, camera_pose_in_world, top_surface_z
                )
            )
        elif not bool(settings.get(self._cfg, "detector.plate.search_whole_image_if_missing")):
            # Delik hiç aranmayacak; tanı yine de üretilir. Operatörün
            # sayılara en çok ihtiyaç duyduğu an tam olarak budur.
            return detections, self._make_diagnostics(
                gray, None, search_result, scale_m, intrinsics_of,
                camera_pose_in_world, top_surface_z,
            )

        mask = self._hole_search_mask(gray.shape, plate_box, scale_m)
        # Parlaklık REFERANSI arama bölgesinden AYRI bir maskeden gelir:
        # arama maskesi kenardaki deliği kırpmamak için plakanın dışına
        # bilerek taşıyor (`maske_payi_delik_capi_kati`), ama oradaki koyu
        # masa yüzeyin parlaklığını tarif etmez.
        reference_mask = self._plate_mask(gray.shape, plate_box)
        # Yüzey parlaklığı `_delikleri_bul`dan BURAYA taşındı: tanının
        # bildirdiği sayı, dedektörün fiilen kullandığı sayı olmalı.
        # Argüman kimliği ve çağrı sırası korundu — arama maskesi, referans
        # maske değil (aşağıdaki iki kullanım için gerekçesi orada).
        surface_brightness = self._surface_brightness(gray, mask)
        hole_search = self._find_holes(
            gray, mask, reference_mask, surface_brightness, scale_m,
            intrinsics_of, camera_pose_in_world, top_surface_z,
        )
        detections.extend(hole_search.detections)

        # KARE BAŞINA TEK ÖZET SATIRI (Faz 18 PR 6a). Aday başına satır
        # yazmak günlüğü kullanılamaz hâle getirirdi: bozulmamış sahnede
        # bile kare başına onlarca leke eleniyor. Toplamlar ise elemenin
        # hangi KAPIDA yoğunlaştığını tek bakışta söylüyor.
        filtering = hole_search.filtering
        log.event(
            _logger, "hole_filtering",
            contour=filtering.contour,
            out_of_area=filtering.out_of_area,
            clipped=filtering.clipped,
            no_center=filtering.no_center,
            projection_error=filtering.projection_error,
            accepted=filtering.accepted,
        )

        return detections, self._make_diagnostics(
            gray, reference_mask, search_result, scale_m, intrinsics_of,
            camera_pose_in_world, top_surface_z, surface_brightness, filtering,
        )

    # --- plaka -----------------------------------------------------------

    def _find_plate(self, gray: np.ndarray, scale_m: float) -> "_PlateSearch":
        """Plakanın köşe noktalarını (4x2 piksel) arar ve ARAMAYI raporlar.

        Plaka masadan açık renklidir; Otsu iki kümeyi ayırır.

        Bulunamadığında eskiden yalnız None dönüyordu ve alan süzgecine
        takılan en büyük kontur sessizce atılıyordu. Oysa operatörün beyan
        hatasını gösteren tek kanıt odur: plaka boyu 0.12 yerine 12 yazılınca
        beklenen alan 10000 kat büyür, gerçek plaka süzgece takılır ve
        sistem "plaka yok" demekten başka bir şey söyleyemez
        (ui/form.py:17-19). Aday artık atılmıyor, tanıya geçiyor.
        """
        _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return _PlateSearch(None, 0, None)

        size_m = settings.get(self._part_cfg, "part.body.size_m")
        expected_area_px = (float(size_m[0]) / scale_m) * (float(size_m[1]) / scale_m)
        minimum_value = expected_area_px * float(
            settings.get(self._cfg, "detector.plate.min_area_ratio")
        )
        maximum_value = expected_area_px * float(
            settings.get(self._cfg, "detector.plate.max_area_ratio")
        )

        suitable = [k for k in contours if minimum_value <= cv2.contourArea(k) <= maximum_value]
        if not suitable:
            _logger.debug("plate contour not found (candidates %d)", len(contours))
            rejected = max(contours, key=cv2.contourArea)
            return _PlateSearch(
                None, 0, cv2.boxPoints(cv2.minAreaRect(rejected))
            )

        largest = max(suitable, key=cv2.contourArea)
        return _PlateSearch(
            cv2.boxPoints(cv2.minAreaRect(largest)), len(suitable), None
        )

    def _plate_detection(
        self,
        corner_pixels: np.ndarray,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
    ) -> Detection:
        """Plaka pozunu dünya çerçevesinde üretir.

        Açı, OpenCV'nin minAreaRect açı gelenekleriyle uğraşmadan hesaplanır:
        dört köşe dünyaya taşınır, en uzun kenarın yönü yaw'ı verir. Böylece
        perspektif de doğru hesaba katılmış olur.
        """
        corners_in_world = [
            projection.project_to_plane(
                intrinsics_of, camera_pose_in_world, corner, top_surface_z
            )
            for corner in corner_pixels
        ]
        center = np.mean(np.array(corners_in_world), axis=0)

        longest, longest_length = (1.0, 0.0), -1.0
        for idx in range(4):
            head = corners_in_world[idx]
            last = corners_in_world[(idx + 1) % 4]
            edge = (last[0] - head[0], last[1] - head[1])
            length = math.hypot(*edge)
            if length > longest_length:
                longest, longest_length = edge, length

        yaw = math.atan2(longest[1], longest[0])
        # Plaka dikdörtgeni 180 derecede simetriktir; yaw yarım tura indirgenir
        # ki gerçek değerle karşılaştırma anlamlı olsun.
        yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0

        return Detection(
            kind=KIND_PART,
            pose_in_world=Pose.from_rpy(center, [0.0, 0.0, yaw]),
            confidence=1.0,
            attributes={
                "long_edge_m": longest_length,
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
                "corners_in_world": tuple(
                    (float(corner[0]), float(corner[1]), float(corner[2]))
                    for corner in corners_in_world
                ),
                # Plaka pozu bilgilendirme içindir; delik konumları buradan
                # türetilmez (dosya başındaki tasarım notu).
                "not_used_in_hole_computation": True,
            },
        )

    @staticmethod
    def _plate_mask(
        size: tuple[int, int], plate_box: Optional[np.ndarray]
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
        if plate_box is None:
            return None
        mask = np.zeros(size, dtype=np.uint8)
        cv2.fillPoly(mask, [plate_box.astype(np.int32)], 255)
        return mask

    def _hole_search_mask(
        self,
        size: tuple[int, int],
        plate_box: Optional[np.ndarray],
        scale_m: float,
    ) -> np.ndarray:
        """Deliklerin aranacağı bölge. Plaka yoksa tüm görüntü."""
        mask = np.zeros(size, dtype=np.uint8)
        if plate_box is None:
            mask[:] = 255
            return mask

        cv2.fillPoly(mask, [plate_box.astype(np.int32)], 255)

        # Kenara denk gelen delik kırpılmasın diye maske biraz genişletilir.
        diameter_m = float(settings.get(self._part_cfg, "part.holes.diameter_m"))
        margin_px = int(
            round(
                (diameter_m / scale_m)
                * float(settings.get(self._cfg, "detector.plate.mask_margin_hole_diameters"))
            )
        )
        if margin_px > 0:
            kernel = cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (2 * margin_px + 1, 2 * margin_px + 1)
            )
            mask = cv2.dilate(mask, kernel)
        return mask

    # --- delikler --------------------------------------------------------

    def _find_holes(
        self,
        gray: np.ndarray,
        mask: np.ndarray,
        reference_mask: Optional[np.ndarray],
        surface_brightness: float,
        scale_m: float,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
    ) -> "_HoleSearch":
        # `yuzey_parlakligi` artık çağırandan geliyor (bkz. `bul_ve_tani`);
        # hesabı ve kullanımı değişmedi.
        if surface_brightness <= 0.0:
            return _HoleSearch([], _empty_filtering())

        # Yüzey parlaklığı TEK SAYI DEĞİL, uzamsal bir alandır. Gerekçesi ve
        # ölçümü `_yuzey_parlaklik_alani` docstring'inde.
        diameter_px = float(settings.get(self._part_cfg, "part.holes.diameter_m")) / scale_m
        window_px = diameter_px * float(
            settings.get(self._cfg, "detector.hole.brightness_window_hole_diameters")
        )
        # Alan PLAKADAN ölçülür, arama bölgesinden değil. Plaka bulunamadıysa
        # referans yok; o durumda eski davranış (tek sayı) korunur.
        surface_region = self._surface_brightness_region(
            gray,
            mask if reference_mask is None else reference_mask,
            window_px,
            surface_brightness,
        )

        blob_threshold = surface_region * float(
            settings.get(self._cfg, "detector.hole.blob_threshold_ratio")
        )
        # `leke_esigi` artık dizi; karşılaştırma piksel piksel yayılıyor.
        blobs = ((gray < blob_threshold) & (mask > 0)).astype(np.uint8) * 255
        # RETR_LIST, RETR_EXTERNAL değil: maske plakanın biraz dışına taştığı
        # için etrafındaki koyu masa, plakayı çevreleyen bir halka lekesi
        # oluşturuyor. RETR_EXTERNAL yalnız en dıştaki konturu alır ve
        # halkanın İÇİNDE kalan bütün delikleri düşürür. RETR_LIST hepsini
        # verir; halkayı zaten alan süzgeci eler.
        contours, _ = cv2.findContours(blobs, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

        # Kırpılmış lekeleri elemek için arama bölgesinin bir piksellik kenarı
        # çıkarılır; bu bölgeye değen kontur eksik görülmüş demektir.
        inner_region = self._unclipped_region(mask)

        diameter_m = float(settings.get(self._part_cfg, "part.holes.diameter_m"))
        expected_area_px = math.pi * (diameter_m / 2.0 / scale_m) ** 2
        min_area = expected_area_px * float(
            settings.get(self._cfg, "detector.hole.min_area_ratio")
        )
        max_area = expected_area_px * float(
            settings.get(self._cfg, "detector.hole.max_area_ratio")
        )
        min_solidity = float(settings.get(self._cfg, "detector.hole.min_solidity"))
        empty_ratio = float(settings.get(self._cfg, "detector.hole.empty_brightness_ratio"))

        detections: list[Detection] = []
        # DÖRT ELEME KAPISI DA SAYILIYOR (Faz 18 PR 6a). Üçü buraya kadar
        # hiçbir iz bırakmıyordu; kırpılma sayılıyordu ama DEBUG'a
        # yazıldığı için INFO ayarında hiç basılmıyordu. Sayaçlar hiçbir
        # eşiğe girmez, sıra ve koşullar da değişmedi -- eleme davranışı
        # birebir eskisi.
        out_of_area = 0
        clipped = 0
        no_center = 0
        projection_error = 0
        for contour in contours:
            area = cv2.contourArea(contour)
            if not min_area <= area <= max_area:
                out_of_area += 1
                continue

            # Kırpılmış leke alan süzgecini GEÇER ve merkezi kayar; eleme
            # burada, alan kontrolünden hemen sonra yapılır.
            if self._is_clipped(contour, inner_region):
                clipped += 1
                continue

            solidity = self._solidity(contour, area)
            center_pixel = self._centroid(contour)
            if center_pixel is None:
                no_center += 1
                continue

            # Payda da YEREL: lekenin durduğu yerdeki yüzey parlaklığı. Tek
            # sayı kullanılsaydı gradyanın karanlık ucundaki DOLU delik, boş
            # sanılırdı — kol vidanın üstüne inerdi (§3'ün en pahalı hatası).
            sample_x = min(max(int(round(center_pixel[0])), 0), gray.shape[1] - 1)
            sample_y = min(max(int(round(center_pixel[1])), 0), gray.shape[0] - 1)
            local_surface = float(surface_region[sample_y, sample_x])
            if local_surface <= 0.0:
                local_surface = surface_brightness
            brightness_ratio = self._blob_brightness(gray, contour) / local_surface
            state = self._state(brightness_ratio, solidity, min_solidity, empty_ratio)

            plane_z = self._plane_height_m(state, top_surface_z)
            try:
                intersection = projection.project_to_plane(
                    intrinsics_of, camera_pose_in_world, center_pixel, plane_z
                )
            except projection.ProjectionError:
                # BU SATIR 6a'NIN CIKIS NOKTASIYDI: aday hiçbir iz
                # bırakmadan düşüyordu ve gerçek hücrede "delik neden
                # bulunamadı" sorusunun cevabı burada kayboluyordu.
                projection_error += 1
                continue

            # Işın hangi düzlemle kesilirse kesilsin, BİLDİRİLEN nokta deliğin
            # AĞZIDIR: kol oraya inecek, sapma oraya göre ölçülecek. Kesişim
            # düzlemi yalnız doğru x-y'yi elde etmek için kullanılan bir araçtır;
            # onun z'sini dışarı sızdırmak, üst katmanın deliği yüzeyin altında
            # sanmasına yol açardı.
            position_in_world = (intersection[0], intersection[1], top_surface_z)

            detections.append(
                Detection(
                    kind=KIND_HOLE,
                    pose_in_world=Pose(
                        position_m=position_in_world, orientation_quat=(0.0, 0.0, 0.0, 1.0)
                    ),
                    confidence=self._confidence(area, expected_area_px, solidity),
                    attributes={
                        "status": state,
                        "diameter_m": 2.0 * math.sqrt(area / math.pi) * scale_m,
                        "solidity": solidity,
                        "brightness_ratio": brightness_ratio,
                        # Dairesellik yalnız TEŞHİS için bildirilir, eleme
                        # yapmaz ve kapatılamaz: kontur çevresi ayrıklaştırma
                        # yüzünden fazla ölçülür, kusursuz bir dairede bile
                        # 0.8'e düşer. Eskiden bunu açıp kapatan bir ayar
                        # vardı ama kod onu hiç okumuyordu; ayar silindi,
                        # davranış olduğu gibi bırakıldı.
                        "circularity": self._circularity(contour, area),
                    },
                )
            )
        # Buradaki DEBUG satırı kalktı: aynı sayı artık kare başına tek
        # özet satırında, INFO seviyesinde ve diğer üç kapıyla YAN YANA
        # yazılıyor (`bul_ve_tani`). Tek kapının tek başına raporlanması,
        # elemenin hangi kapıda yoğunlaştığını zaten söyleyemiyordu.
        return _HoleSearch(
            detections,
            HoleFiltering(
                contour=len(contours),
                out_of_area=out_of_area,
                clipped=clipped,
                no_center=no_center,
                projection_error=projection_error,
                accepted=len(detections),
            ),
        )

    # --- kırpılma ---------------------------------------------------------

    @staticmethod
    def _unclipped_region(mask: np.ndarray) -> np.ndarray:
        """Arama bölgesinin, kenarı çıkarılmış hâli.

        borderValue=0 kasıtlı: aşınma görüntü sınırını da bölgenin kenarı
        sayar, böylece kadraj dışına taşan leke de yakalanır. Maske tüm
        görüntüyken (plaka bulunamadı dalı) tek kenar zaten budur.
        """
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        return cv2.erode(mask, kernel, borderValue=0)

    @staticmethod
    def _is_clipped(contour: np.ndarray, inner_region: np.ndarray) -> bool:
        """Kontur arama bölgesinin kenarına değiyor mu — yani eksik mi görüldü.

        NEDEN GEREKLİ: kırpılmış leke mevcut süzgeçlerin İKİSİNİ DE geçer.
        Alan süzgeci `min_area_ratio: 0.30` olduğu için lekenin %63'ü
        kesilene kadar eleme yapmaz; solidity ise hiç eleme YAPAMAZ, çünkü
        daireyi düz bir kenarla kesince kalan parça yine dışbükeydir.
        Ölçüldü (0.542 mm/piksel, 12 mm delik = 22.1 piksel):

            kırpma   alan oranı   solidity   ağırlık merkezi kayması
             %27        0.735       0.979           1.08 mm
             %45        0.525       0.976           2.17 mm
             %63        0.306       0.959           3.36 mm   <- hâlâ geçiyor

        3.36 mm, §3'ün TOPLAM hata bütçesinin (3.0 mm) tamamıdır. Daha
        sinsisi: kayma eşleştiricinin `max_residual_m` (3 mm) sınırının
        altında kaldığı sürece tespit geçerli bir inlier sayılır, oturtmayı
        içeriden bozar ve sapma istatistiğinde HİÇ görünmez.

        EŞİK YOK, olmamalı da. vision.yaml'ın başındaki kural piksel cinsinden
        eşik yazmayı yasaklıyor; buradaki soru zaten bir büyüklük sorusu
        değil: kontur bölgenin kenarına ya değer ya değmez. Teğet geçen
        (kırpılmamış) bir delik de elenir ama bedeli sıfırdır — kayması
        0.02 mm'dir ve tarama pozları yerleşim zarfının köşesinde bile
        89 piksel kenar payı bırakıyor (cell.yaml, scan.poses), yani
        sağlam bir delik kenara zaten değmiyor.
        """
        points = contour.reshape(-1, 2)
        return bool(np.any(inner_region[points[:, 1], points[:, 0]] == 0))

    # --- ölçüm yardımcıları ----------------------------------------------

    # --- tanı -------------------------------------------------------------

    def _make_diagnostics(
        self,
        gray: np.ndarray,
        reference_mask: Optional[np.ndarray],
        search_result: "_PlateSearch",
        scale_m: float,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
        surface_brightness: Optional[float] = None,
        hole_filtering: Optional[HoleFiltering] = None,
    ) -> Diagnostics:
        """Karenin teşhis sayılarını toplar. Hiçbir karara girmez.

        `yuzey_parlakligi` verilmezse (delik hiç aranmadıysa) tüm kareden
        ölçülür. Bu yol yalnız plaka bulunamadığında koşar, yani ölçüm
        yoluna hiç değmez.
        """
        if surface_brightness is None:
            surface_brightness = self._surface_brightness(
                gray, np.ones(gray.shape[:2], dtype=np.uint8)
            )

        edges_m = None
        if search_result.rejected_box is not None:
            edges_m = self._box_edges_m(
                search_result.rejected_box, intrinsics_of, camera_pose_in_world, top_surface_z
            )

        return Diagnostics(
            surface_brightness=float(surface_brightness),
            saturation_ratio=self._saturation_ratio(gray, reference_mask),
            scale_m=float(scale_m),
            plate_found=search_result.box is not None,
            plate_candidate_count=search_result.plate_candidate_count,
            largest_candidate_edges_m=edges_m,
            # Delik hiç aranmadıysa None kalır: "aranmadı" ile "arandı,
            # hepsi elendi" ayrı şeyler.
            hole_filtering=hole_filtering,
        )

    def _saturation_ratio(
        self, gray: np.ndarray, reference_mask: Optional[np.ndarray]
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
        threshold_value = float(
            settings.get(self._cfg, "detector.diagnostics.saturation_threshold")
        )
        values = gray if reference_mask is None else gray[reference_mask > 0]
        if values.size == 0:
            return 0.0
        return float(np.count_nonzero(values >= threshold_value)) / float(values.size)

    @staticmethod
    def _box_edges_m(
        box: np.ndarray,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
    ) -> Optional[tuple[float, float]]:
        """Piksel kutusunun dünya ölçüsündeki (uzun, kısa) kenarı.

        Piksel dışarı SIZMAZ: kenarlar burada metreye çevrilir, dönen şey
        iki fiziksel uzunluktur.
        """
        try:
            corners = [
                projection.project_to_plane(
                    intrinsics_of, camera_pose_in_world, corner, top_surface_z
                )
                for corner in box
            ]
        except projection.ProjectionError:
            # Kamera düzleme paralel bakıyor; ölçek tanımsız. Teşhis
            # üretilemedi demek, teşhis çökertti demekten iyidir.
            return None

        edges = sorted(
            math.hypot(
                corners[(i + 1) % 4][0] - corners[i][0],
                corners[(i + 1) % 4][1] - corners[i][1],
            )
            for i in range(4)
        )
        # Dikdörtgenin dört kenarı ikişer ikişer eşittir; ortadaki ikisi
        # kısa ve uzun kenarın birer örneğidir.
        return (float(edges[3]), float(edges[0]))

    @staticmethod
    def _surface_brightness(gray: np.ndarray, mask: np.ndarray) -> float:
        """Plaka yüzeyinin TEK SAYILIK referans parlaklığı.

        Medyan değil üst çeyrek kullanılır: maskenin içinde delikler de var,
        medyan onlardan etkilenir. Yüzey, maske içindeki açık kısımdır.

        Artık yalnız iki yerde kullanılıyor: alanın boş bloklarını doldurmak
        ve "plaka hiç görünmüyor" kontrolü. Eşikleme ve sınıflandırma
        `_yuzey_parlaklik_alani`na geçti — gerekçesi orada.
        """
        values = gray[mask > 0]
        if values.size == 0:
            return 0.0
        return float(np.percentile(values, 75))

    @staticmethod
    def _surface_brightness_region(
        gray: np.ndarray, mask: np.ndarray, window_px: float, global_value: float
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
        height, width = gray.shape[:2]
        block_y = max(1, int(round(height / max(window_px, 1.0))))
        block_x = max(1, int(round(width / max(window_px, 1.0))))

        y_bounds = np.linspace(0, height, block_y + 1).astype(int)
        x_bounds = np.linspace(0, width, block_x + 1).astype(int)

        coarse = np.full((block_y, block_x), global_value, dtype=np.float32)
        inside = mask > 0
        for iy in range(block_y):
            for ix in range(block_x):
                chunk = (
                    slice(y_bounds[iy], y_bounds[iy + 1]),
                    slice(x_bounds[ix], x_bounds[ix + 1]),
                )
                values = gray[chunk][inside[chunk]]
                if values.size:
                    coarse[iy, ix] = np.percentile(values, 75)

        if coarse.shape == (height, width):
            return coarse
        return cv2.resize(
            coarse, (width, height), interpolation=cv2.INTER_LINEAR
        )

    @staticmethod
    def _solidity(contour: np.ndarray, area: float) -> float:
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        return float(area / hull_area) if hull_area > 0 else 0.0

    @staticmethod
    def _circularity(contour: np.ndarray, area: float) -> float:
        perimeter = cv2.arcLength(contour, True)
        return float(4.0 * math.pi * area / (perimeter * perimeter)) if perimeter > 0 else 0.0

    @staticmethod
    def _centroid(contour: np.ndarray) -> Optional[tuple[float, float]]:
        moments_of = cv2.moments(contour)
        if moments_of["m00"] <= 0.0:
            return None
        return (
            moments_of["m10"] / moments_of["m00"],
            moments_of["m01"] / moments_of["m00"],
        )

    @staticmethod
    def _blob_brightness(gray: np.ndarray, contour: np.ndarray) -> float:
        mask = np.zeros(gray.shape, dtype=np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, thickness=cv2.FILLED)
        values = gray[mask > 0]
        return float(np.mean(values)) if values.size else 0.0

    @staticmethod
    def _state(
        brightness_ratio: float,
        solidity: float,
        min_solidity: float,
        empty_ratio: float,
    ) -> str:
        """Lekenin durumu. Şekil testini geçemeyen 'hatali' sayılır.

        Sınıflandıramadığı deliği 'boş' saymak kolu dolu deliğe gönderir;
        bilinmeyen durum güvenli tarafa yuvarlanır.
        """
        if solidity < min_solidity:
            return STATE_FAULTY
        return STATE_EMPTY if brightness_ratio < empty_ratio else STATE_FILLED

    def _plane_height_m(self, state: str, top_surface_z: float) -> float:
        """Işının kesileceği düzlem — sistematik hatanın giderildiği yer.

        Görüntüdeki koyu leke deliğin ağzı değil DİBİDİR. Dip yüzeyden 4 mm
        aşağıda olduğu için eğik bakışta görüntü merkezine doğru kayar
        (eksenden 120 mm'de 1.73 mm). Ama dibin merkezi ağzın merkeziyle aynı
        x-y'dedir; ışını dip düzlemiyle kesince kayma tam olarak sıfırlanır.

        Dolu delikte görünen leke vida başının üstüdür, o da yüzeyin üstünde
        durur; aynı mantıkla kendi düzlemine düşürülür.
        """
        if state == STATE_FILLED:
            return top_surface_z + float(
                settings.get(self._part_cfg, "part.holes.filled_protrusion_m")
            )
        if self._projection_plane == _PLANE_BOTTOM:
            return top_surface_z - float(
                settings.get(self._part_cfg, "part.holes.depth_m")
            )
        return top_surface_z

    @staticmethod
    def _confidence(area: float, expected_area: float, solidity: float) -> float:
        """0..1 arası güven: boyut ve şekil beklenene ne kadar uyuyor.

        Boyut oranı logaritmik değerlendirilir; iki katı büyük ile yarısı kadar
        küçük olmak aynı ağırlıkta sapmadır.
        """
        if expected_area <= 0 or area <= 0:
            return 0.0
        size_match = max(0.0, 1.0 - abs(math.log(area / expected_area)) / math.log(3.0))
        return float(max(0.0, min(1.0, 0.5 * size_match + 0.5 * solidity)))

    def _top_surface_height_m(self) -> float:
        """Plakanın üst yüzeyinin dünya z'si — ışının kesileceği ana düzlem.

        İki ayrı kaynaktan türetilir ve ayrım kasıtlıdır: yüzeyin yüksekliği
        HÜCRENİN bilgisidir (masa ne kadar yüksek), kalınlık ise PARÇANIN.
        Aynı plaka başka yükseklikteki bir masaya konabilir; o gün yalnız
        cell.yaml değişir, parça tarifi değişmez.

        sim/scene.py parçayı aynı anahtardan okuduğu yüksekliğe koyar. Sayı
        tek yerde durduğu için ikisi ayrışamaz — ayrışsaydı ışın yanlış
        düzlemle kesilir ve bütün delik konumları sessizce kayardı.
        """
        surface = float(
            settings.get(self._cell_cfg, "cell.work_surface_height_m")
        )
        thickness_px = float(settings.get(self._part_cfg, "part.body.size_m")[2])
        return surface + thickness_px
