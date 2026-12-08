"""Kol bağlantısı sahipliğinin testleri (Faz 19, 6c).

GERÇEK HÜCREDE TEK KOL VAR ve simülasyon bunu gizliyor:
`sim/pybullet_driver.py:109` her `baglan()`da kendi `BulletClient`ini
açıyor, yani iki sürücü iki AYRI EVRENE bağlanıyor ve ikisi de çalışıyor.
Gerçek sürücüde (Faz 15) aynı seri port ya çakışır ya ikincisini reddeder.

Bugün paneli öğretmeye bağlayan yolda bu fiilen oluyor: `app/panel.py:272`
kendi kolunu bağlıyor, `:337` onu BIRAKMADAN öğretme penceresini açıyor ve
ölçüm süreci `skills/teaching.py:349` ile kendi kolunu kuruyor.

**Bu testler PyBullet AÇMAZ.** Depoda `RobotDriver` türeten bir sahte
sürücü hiç yoktu — `tests/test_skills.py:41` `SahteKol`'un `baglan`/`kes`i
bile yok, çünkü bugüne kadar sınanan şey hep hareketti, yaşam döngüsü
değildi. `SahteSurucu` o boşluğu kapatıyor ve soyut arayüzün tamamını
uyguluyor; bir metot eklenirse bu dosya derlenmez ve haber verir.
"""

from __future__ import annotations

from typing import Sequence

import pytest

from driver import base as driver_base
from driver.base import (
    DriverError,
    Pose,
    RobotDriver,
    RobotState,
    StatusCode,
)


class FakeDriver(RobotDriver):
    """`RobotDriver`ın TAMAMINI uygulayan, hiçbir şeye bağlanmayan sürücü."""

    def __init__(self, name: str = "fake") -> None:
        self._name = name
        self._is_open = False
        self._state = StatusCode.OFF

    # --- yaşam döngüsü: sınanan yer burası ---
    def connect(self) -> None:
        if self._is_open:
            return
        driver_base.register_connection(self, self._name, strict=self.strict)
        self._is_open = True
        self._state = StatusCode.READY

    def disconnect(self) -> None:
        driver_base.release_connection(self)
        self._is_open = False
        self._state = StatusCode.OFF

    strict = False

    # --- sözleşmenin geri kalanı: sınanmıyor, VAR OLMAK zorunda ---
    def get_state(self) -> RobotState:
        return RobotState(
            state=self._state,
            joint_angles_rad=(0.0,) * 5,
            tip_pose_in_base=Pose.from_rpy((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            timestamp_s=0.0,
        )

    def move_joints(self, angles_rad: Sequence[float]) -> None:
        pass

    def move_to_pose(self, pose_in_base: Pose) -> None:
        pass

    def move_linear(self, pose_in_base: Pose) -> None:
        pass

    def is_done(self) -> bool:
        return True

    def stop(self) -> None:
        pass

    def forward_kinematics(self, angles_rad: Sequence[float]) -> Pose:
        return Pose.from_rpy((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    def inverse_kinematics(self, pose_in_base: Pose, seed_rad: Sequence[float]):
        return tuple(seed_rad)

    def set_tip_offset(self, offset_pose_in_flange_frame: Pose) -> None:
        pass

    def joint_limits_rad(self) -> tuple[tuple[float, float], ...]:
        return ((-3.14, 3.14),) * 5


@pytest.fixture(autouse=True)
def clean_record():
    """Her test TEMİZ kayıtla başlar ve ardında iz bırakmaz.

    Kayıt bir modül genelidir; sızan bir giriş sonraki testi "ikinci
    bağlantı" sanılır hâle getirir ve testler ÇALIŞMA SIRASINA bağımlı olur.
    """
    driver_base._open_connections.clear()
    yield
    driver_base._open_connections.clear()


def test_single_connection_is_silent(caplog) -> None:
    """Tek kol bağlantısı olağandır; uyarı üretmemeli."""
    arm = FakeDriver()
    with caplog.at_level("WARNING"):
        arm.connect()
    assert "second_arm_connection" not in caplog.text
    assert driver_base.open_connection_names() == ("fake",)


def test_second_connection_warns(caplog) -> None:
    """İkinci bağlantı varsayılan kipte açılır ama SESSİZ kalmaz.

    Sessiz kalsaydı gerçek hücrede görülecek hatanın sebebi hiçbir yerde
    yazmazdı.
    """
    first_one, second = FakeDriver("panel"), FakeDriver("teaching")
    first_one.connect()
    with caplog.at_level("WARNING"):
        second.connect()
    assert "second_arm_connection" in caplog.text
    # Uyarı İKİ SAHİBİ de söylemeli: hangisinin kaldığı tek başına yetmez.
    assert "panel" in caplog.text and "teaching" in caplog.text
    assert set(driver_base.open_connection_names()) == {"panel", "teaching"}


def test_strict_mode_rejects_second_connection() -> None:
    """`cell.single_arm_connection: true` ile ikinci bağlantı yükseltiyor."""
    first_one = FakeDriver("panel")
    first_one.connect()

    second = FakeDriver("teaching")
    second.strict = True
    with pytest.raises(DriverError, match="second connection"):
        second.connect()


def test_disconnect_releases_and_next_is_clean(caplog) -> None:
    """Bırakılan kol yeniden bağlanmayı engellememeli — el değiştirme yolu."""
    first_one = FakeDriver("panel")
    first_one.connect()
    first_one.disconnect()
    assert driver_base.open_connection_names() == ()

    second = FakeDriver("teaching")
    second.strict = True  # katı kipte bile geçmeli: ortada açık bağlantı yok
    with caplog.at_level("WARNING"):
        second.connect()
    assert "second_arm_connection" not in caplog.text


def test_context_manager_releases_on_exception() -> None:
    """`__exit__` → `kes()` yolu kaydı düşürmeli.

    `driver/base.py`nin `with` desteği 2026-09-21'de bir sızıntı yüzünden
    öne çıkmıştı: bağlanmış ve enerjili bırakılmış bir kol. Kayıt o yolda
    da temizlenmezse sonraki her bağlantı yanlış alarm üretirdi.
    """
    with pytest.raises(ValueError):
        with FakeDriver("panel"):
            raise ValueError("let the body raise")
    assert driver_base.open_connection_names() == ()


def test_double_disconnect_is_not_an_error() -> None:
    """`kes()` sözleşmesi: "zaten kapalıyken çağrılması hata değildir"."""
    arm = FakeDriver()
    arm.connect()
    arm.disconnect()
    arm.disconnect()
    assert driver_base.open_connection_names() == ()


def test_forgotten_driver_raises_no_false_alarm(caplog) -> None:
    """`kes()` çağrılmadan çöpe giden sürücü kayıtta kalmamalı.

    Kalsaydı kayıt kendi yanlış alarmını üretirdi: tek bir unutulmuş sürücü
    yüzünden sonraki her bağlantı "ikinci bağlantı" sanılırdı. Zayıf
    referansla çözülüyor.
    """
    import gc

    FakeDriver("forgotten").connect()
    gc.collect()

    second = FakeDriver("panel")
    with caplog.at_level("WARNING"):
        second.connect()
    assert "second_arm_connection" not in caplog.text
    assert driver_base.open_connection_names() == ("panel",)


def test_fake_driver_implements_whole_interface() -> None:
    """Soyut arayüze metot eklenirse bu dosya haber vermeli.

    `SahteSurucu()` kurulabiliyorsa `RobotDriver`ın bütün soyut metotları
    uygulanmış demektir — Python aksi hâlde kurdurmaz.
    """
    assert isinstance(FakeDriver(), RobotDriver)
    assert not getattr(RobotDriver, "__abstractmethods__", set()) - set(
        dir(FakeDriver)
    )


# --- --gui sızıntısı -----------------------------------------------------


def test_measurement_child_opens_no_window() -> None:
    """`panel.py --gui` öğretme ölçümüne de GUI açtırıyordu; çocuk onu kapatır.

    Ölçülen yol: `app/panel.py:270-271` `--gui`yi `_hucre_cfg`ye yazıyor ve
    aynı sözlüğü öğretme penceresine geçiriyor (`:354`); zincirin hiçbir
    halkası geri çevirmiyordu. Sonuç, operatörün beklemediği ikinci bir
    PyBullet penceresi — üstelik kolu göremediği bir süreçte.

    Çocuğun gövdesi çağrılmadan sınanıyor: `kos()` gerçekten bağlanmaya
    çalışır, biz yalnız ayarın ÇOCUKTA ne hâle geldiğine bakıyoruz.
    """
    import multiprocessing

    from ui import measurement_process

    cell_cfg = {
        "simulation": {"gui": True, "real_time": True},
        "log": {"level": "WARNING"},
    }
    request = multiprocessing.Queue()
    answer = multiprocessing.Queue()
    try:
        request.put((measurement_process.REQUEST_SHUTDOWN,))
        measurement_process.run(request, answer, multiprocessing.Event(), {}, cell_cfg, {})
    except BaseException:
        # Kurulum bu sahte ayarla düşebilir; sınanan şey ONDAN ÖNCE
        # koşan satır.
        pass
    finally:
        request.close()
        answer.close()

    assert cell_cfg["simulation"]["gui"] is False
    assert cell_cfg["simulation"]["real_time"] is False
