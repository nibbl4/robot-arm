"""Operatör paneli — Faz 11'in tek giriş noktası.

PROJE.md §10 (Faz 11 neden ayrı bir faz): *"Bugün bir ekran var, arayüz yok."*
Bu dosya o cümlenin karşılığıdır ve belgenin dört yerde söz verip yazmadığı
işi tek kapıda toplar:

    §4 katman şeması       en üstteki "Operatör arayüzü" katmanı burası
    §4 durum makinesi      seans durumu panelde, sürücününki yanında (app/session.py)
    §4 müdahale sınıfı     hata operatöre SORULUR (skills/errors.py + kapı)
    §9 seans başı rutini   kalibrasyon kontrolü açılışta koşar

Buna §14'ün (2026-08-23) şartı ekleniyor: *"tarif yazacak kişinin programcı
olmaması gerekiyor."* Bir seans artık altı Python betiği değil, bu tek komut.

**cv2 YALNIZ BURADADIR.** Yetenek katmanı sunum bilmez (§4); kapı sözleşmesi
`skills/gate.py`'de soyut durur, penceresi burada. FastAPI günü gelirse
değişecek tek dosya budur — ekran VERİSİ zaten `skills/summary.py`'de sunumdan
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

from app import calibration_check, screen  # noqa: E402
from app.session import Session, SessionState, driver_line  # noqa: E402
from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError  # noqa: E402
from skills import cycle  # noqa: E402
from skills import gate as gate_module  # noqa: E402
from skills import guard as guard_module  # noqa: E402
from skills import summary as summary_module
from skills.cell import Cell  # noqa: E402
from skills.gate import Answer, Decision, OperatorGate, Question  # noqa: E402
from vision import drawing  # noqa: E402

_logger = logging.getLogger("app.panel")

# Tuş adı -> OpenCV kodu (app/demo.py ile aynı tablo).
_SPECIAL_KEYS = {"esc": 27, "space": 32}


# --- cv2 kapısı -----------------------------------------------------------


class CvGate(OperatorGate):
    """`skills/gate.py` sözleşmesinin cv2 penceresiyle uygulanması.

    **YOKLAMA KISILIR.** `yokla()` bekleme döngüsünün içinden çağrılır ve
    `cv2.waitKey(1)` çağrı başına ~1 ms sürer; her turda çağrılsaydı çevrim
    süresini domine ederdi. Kısma DUVAR SAATİNDEDİR, sürücünün zaman
    tabanında değil: operatörün parmağı duvar saatinde çalışıyor ve
    simülasyon gerçek zamansız koşabiliyor.

    Kısmanın bedeli gecikmedir ve ölçülebilir: tuşa basma ile kolun durması
    arasında en fazla `poll_interval_s` geçer. Donanımsal acil stop bu
    gecikmeye tabi değildir — o zaten yazılımdan bağımsızdır (§5, §13).
    """

    def __init__(self, keys_map: dict[str, set], interval_s: float, draw, teach_part=None) -> None:
        self._buttons = keys_map
        self._interval_s = interval_s
        self._draw = draw
        # Öğretme penceresini açan geri çağrı. Kapı onu YALNIZ kol durmuş
        # hâlde bekliyorken çağırır (`devam_bekle`); yoklama yolunda
        # çağırsaydı çevrimin ortasında pencere açılır ve operatör kolu
        # göremeden ekrana bakardı.
        self._teach = teach_part
        self._last_poll = 0.0
        self.last_question: Optional[Question] = None
        self.last_answer: str = ""
        self.exit_requested = False

    # --- sözleşme --------------------------------------------------------

    def poll(self) -> Decision:
        now = time.monotonic()
        if now - self._last_poll < self._interval_s:
            return Decision.CONTINUE
        self._last_poll = now
        # EKRAN BURADA TAZELENİR ve bu bir süs değil ŞART: `cv2.waitKey`
        # ancak açık bir pencere varken tuş yakalar. Tazeleme olmasaydı
        # pencere ilk tur bitene kadar hiç açılmaz ve o tur boyunca
        # durdurma tuşu çalışmazdı — güvenlik şartının tam tersi.
        #
        # Tazelenen şey yalnız DURUM PANELİDİR, kamera karesi değil:
        # panel çizimi 0.66 ms, kare almak 565 ms (ölçüldü). Canlı
        # görüntü bu makinede bir kare = 5269 fizik adımı demek.
        self._draw(None)
        # KOL HAREKET EDİYOR: karar yoksa yürümeye devam. `None`u burada
        # DEVAM'a çeviren şey bu bağlamdır, çevirinin kendisi değil.
        decision = self._key_to_decision(cv2.waitKey(1) & 0xFF, arm_stopped=False)
        return Decision.CONTINUE if decision is None else decision

    def wait_to_resume(self) -> Decision:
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
        log.event(_logger, "waiting_for_operator")
        option = "resume / quit" + (" / teach" if self._teach is not None else "")
        while True:
            self._draw(("STOPPED", option))
            button = cv2.waitKey(30) & 0xFF
            if self._teach is not None and button in self._buttons["teach"]:
                # Pencere açılırken cv2 penceresi kapatılır: iki pencere
                # sistemi aynı anda ön planda olunca operatör hangisine
                # baktığını kaybeder. Dönüşte panel kendini yeniden çizer.
                cv2.destroyAllWindows()
                cv2.waitKey(1)
                self._teach()
                continue
            decision = self._key_to_decision(button, arm_stopped=True)
            if decision is Decision.CONTINUE or decision is Decision.STOP:
                return decision
            # None (tuş yok / tanımsız) ve DURAKLA burada BEKLEMEKTİR.
            # Zaten duraklamış bir kolu yeniden duraklatmak bir şey demez.

    def ask(self, question: Question) -> Answer:
        """Müdahale sınıfı hatada operatöre sorar (PROJE.md §4).

        Seçenekler numaralanır: sebep metinleri uzun ve birbirine benziyor,
        harf ataması ezberlenemez. Numara tuşları her seçenek listesinde
        aynı yerde durur.
        """
        self.last_question = question
        log.event(_logger, "asking_operator", reason=question.reason, hole=question.model_name)
        while True:
            self._draw(
                (f"INTERVENTION: {question.reason}", question.model_name or "-"), question.options
            )
            button = cv2.waitKey(30) & 0xFF
            if ord("1") <= button <= ord("9"):
                order = button - ord("1")
                if order < len(question.options):
                    self.last_answer = question.options[order]
                    log.event(_logger, "operator_answered", answer=self.last_answer)
                    return Answer(self.last_answer)

    # --- tuş çevirisi ----------------------------------------------------

    def _key_to_decision(self, button: int, arm_stopped: bool) -> Optional[Decision]:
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
        if button in self._buttons["quit"]:
            self.exit_requested = True
            return Decision.STOP
        if button in self._buttons["stop"]:
            return Decision.STOP

        if arm_stopped:
            # Kol durmuş: aranan şey DEVAM. Duraklatma tuşu burada anlamsız
            # (zaten duraklı) ve `None` ile beklemeye çevrilir.
            if button in self._buttons["resume"]:
                return Decision.CONTINUE
            return None

        if button in self._buttons["pause"]:
            return Decision.PAUSE
        if button in self._buttons["resume"]:
            return Decision.CONTINUE
        return None


# --- panel ----------------------------------------------------------------


class Panel:
    """Seansı yürüten şey: durum makinesi + pencere + çevrim."""

    def __init__(self, options, cfgs: dict[str, Any]) -> None:
        self._options = options
        self._robot_cfg = cfgs["robot"]
        self._cell_cfg = cfgs["cell"]
        self._vision_cfg = cfgs["vision"]
        self._scenario_cfg = cfgs["scenario"]
        self._part_cfg = cfgs["part"]
        self._operator_cfg = settings.get(self._cell_cfg, "operator")

        self._session = Session()
        self._window_name = str(settings.get(self._operator_cfg, "window_name"))
        self._last_screen = None
        self._check_result: Optional[calibration_check.CheckResult] = None

        self._arm = None
        self._camera = None
        self._cell = None
        self._gate = None
        # `_bagla()` içinde kuruluyor; burada da tanımlanması şart. Kurulum
        # yarıda düşerse `_kes()` ve `_turlari_kos` bu alana bakıyor ve
        # tanımsız olsaydı asıl hatanın üstüne bir `AttributeError` binerdi.
        self._part_scene = None

    # --- yaşam döngüsü ---------------------------------------------------

    def run(self) -> int:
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
            self._attach()
            self._open_window()
            if not self._check_calibration():
                # Kontrol düştü: seans HATA'da ve §4'e göre KİLİTLİ. Ekran
                # yine de gösterilir — operatörün sebebi görmesi gerekiyor.
                self._present_screen(None, None, 0)
                self._wait_on_last_screen()
                return 1
            return self._run_rounds()
        except DriverError as error_of:
            self._session.transition(SessionState.ERROR, type(error_of).__name__)
            log.error(
                _logger, "panel_interrupted",
                reason=type(error_of).__name__, message=str(error_of),
            )
            return 1
        finally:
            self._disconnect()

    def _attach(self) -> None:
        self._cell_cfg["simulation"]["gui"] = self._options.gui
        self._cell_cfg["simulation"]["real_time"] = self._options.gui

        self._arm = factory.make_robot_driver(self._robot_cfg, self._cell_cfg)
        self._arm.connect()
        self._camera = factory.make_camera(self._cell_cfg, self._arm)
        self._camera.connect()

        self._gate = self._build_gate()
        self._cell = Cell(
            arm=self._arm,
            camera=self._camera,
            detector=factory.make_detector(
                self._vision_cfg, self._part_cfg, self._cell_cfg
            ),
            model=part_model.load(self._part_cfg),
            robot_cfg=self._robot_cfg,
            cell_cfg=self._cell_cfg,
            vision_cfg=self._vision_cfg,
            gate=self._gate,
        )
        self._part_scene = factory.make_part_scene(self._cell_cfg, self._arm)
        log.event(
            _logger, "panel_started",
            part=self._cell.model.name, round_no=self._options.rounds,
            gate=type(self._gate).__name__,
        )

    def _open_window(self) -> None:
        """Pencereyi ÇEVRİM BAŞLAMADAN açar.

        İki sebep, ikisi de zorunlu:

        1. `cv2.waitKey` ancak açık bir pencere varken tuş yakalar. Pencere
           ilk tur bittiğinde açılsaydı o tur boyunca kol DURDURULAMAZDI
           ve Faz 11'in güvenlik şartı ilk turda tutmazdı.
        2. Seans başı kalibrasyon kontrolü saniyeler sürüyor; operatör o
           süre boyunca boş ekrana bakmamalı, ne olduğunu görmeli.
        """
        if self._options.save:
            return
        self._draw_status_strip(("STARTING", ""))
        cv2.waitKey(1)

    def _build_gate(self):
        """Başsız koşuda OTOMATİK kapı: `--save` yolunda pencere yok.

        Pencere olmadan `cv2.waitKey` tuş yakalayamaz; cv2 kapısı takılsaydı
        panel operatörü bekler ve CI donardı.
        """
        if self._options.save:
            return gate_module.from_settings(self._scenario_cfg)
        return CvGate(
            self._read_keys(),
            float(settings.get(self._operator_cfg, "poll_interval_s")),
            self._draw_status_strip,
            teach_part=self._open_teaching,
        )

    def _read_keys(self) -> dict[str, set]:
        record = settings.get(self._operator_cfg, "keys")
        return {
            name: _key_codes(record[name])
            for name in ("start", "pause", "stop", "resume", "quit", "teach")
        }

    # --- öğretme (Faz 17 adım 4) -----------------------------------------

    def _open_teaching(self) -> None:
        """Öğretme penceresini açar; parça öğretildiyse panel ona GEÇER.

        Geçiş şart, süs değil: tarif `config/parts/` altına yazılıp orada
        kalsaydı operatörün onu kullanmak için `config/cell.yaml`'ı elle
        düzenlemesi gerekirdi. §2 madde 8'in kapatmaya çalıştığı engel tam
        olarak budur — "programcılık bilmeyen operatör" YAML açmaz.

        Pencere bloklar (ui.teaching_window.pencereyi_kos) ve bu
        doğrudur: kol durmuş, operatör ekranın başında.
        """
        # Qt import'u TEMBELDİR: panel yalnız tur koşarken PySide6'yı
        # yüklemek 318 MB'lık bir kütüphaneyi boşuna açmak olurdu.
        from ui.teaching_window import run_window

        log.event(_logger, "teaching_window_opening")
        try:
            path = run_window(self._robot_cfg, self._cell_cfg, self._vision_cfg)
        except Exception as error_of:  # noqa: BLE001
            # Arayüzün çökmesi SEANSI düşürmemeli: kol durmuş hâlde bekliyor
            # ve operatör devam edebilmeli.
            log.error(
                _logger, "teaching_window_crashed",
                reason=type(error_of).__name__, message=str(error_of),
            )
            path = None

        self._open_window()
        if path is None:
            log.event(_logger, "teaching_window_closed", part_changed=False)
            return
        self._switch_to_part(Path(path))

    def _switch_to_part(self, path: Path) -> None:
        """Paneli yeni parça tarifine geçirir — dedektör, model ve sahne.

        Üçü BİRLİKTE değişmek zorunda. Biri eskide kalsaydı hiçbir şey
        patlamazdı: dedektör yanlış ölçüde plaka arar, kontur alan
        süzgecini geçemez ve bütün tespit sessizce boşa düşerdi
        (tests/test_detector.py'nin `part_cfg` fixture'ının anlattığı hata).
        """
        part_cfg = settings.load(path)
        self._part_cfg = part_cfg
        self._cell.detector = factory.make_detector(
            self._vision_cfg, part_cfg, self._cell_cfg
        )
        self._cell.model = part_model.load(part_cfg)

        # Sahnedeki eski gövde kaldırılır; yenisi PR 2'nin hücre
        # varsayılanlarıyla kurulur (öğretilen tarifte `simulasyon:` yoktur).
        if self._part_scene is not None:
            self._part_scene.remove_part()
            self._cell_cfg["cell"]["part"]["definition_file"] = str(path)
            self._part_scene = factory.make_part_scene(
                self._cell_cfg, self._arm
            )
        log.event(
            _logger, "panel_part_changed",
            part=self._cell.model.name, hole=len(self._cell.model.holes),
            recipe=str(path),
        )

    def _disconnect(self) -> None:
        if self._camera is not None:
            self._camera.disconnect()
        if self._arm is not None:
            self._arm.disconnect()
        self._session.transition(SessionState.OFF)
        if not self._options.save:
            cv2.destroyAllWindows()

    # --- seans başı kontrolü (§9) ----------------------------------------

    def _check_calibration(self) -> bool:
        """§9'un seans başı rutini. Geçmezse seans HAZIR'a çıkmaz."""
        self._session.transition(SessionState.CALIBRATION)
        if self._options.unchecked:
            # Kontrolü ATLAMAK bir seçenektir ama sessiz değildir: loga
            # yazılır ve panelde satırı "atlandi" der. Gerçek hücrede bu
            # bayrak, kalibrasyonu bozuk bir hücreyle çalışmak demektir.
            log.warning(_logger, "calibration_check_skipped", reason="--unchecked")
            self._session.transition(SessionState.READY, "check skipped")
            return True

        # Kapı GEÇİLİR: kontrol sırasında da kol durdurulabilmeli. Kapısız
        # çağrıldığında (ölçüm araçları, testler) davranış değişmez.
        self._check_result = calibration_check.check(
            self._arm, self._camera, self._cell_cfg, gate=self._gate
        )
        if self._check_result.passed:
            self._session.transition(SessionState.READY)
            return True

        # §9: "Sapma büyümüşse mekanik oynamıştır — yazılımda hata aranmaz."
        self._session.transition(SessionState.ERROR, self._check_result.state)
        return False

    # --- turlar ----------------------------------------------------------

    def _run_rounds(self) -> int:
        for round_number in range(1, self._options.rounds + 1):
            if self._part_scene is not None:
                self._part_scene.place()

            self._session.transition(SessionState.RUNNING)
            round_no = cycle.run_one_round(self._cell, self._scenario_cfg)
            # Koruma durumu HER TUR bildiriliyor: sayaçlar seans boyu
            # birikiyor, yani son turun özeti seansın tamamını anlatır.
            # `Hucre.koruma` None olabilir ve o zaman ekran bunu UYARI
            # satırı olarak basar (skills/cell.py:41-44).
            summary = summary_module.summarize(
                round_no, guard_module.summary(self._cell.guard)
            )

            # ÖLÜMCÜL HATA — §4: "dur ve kilitlen". 2026-09-21'e kadar bu
            # kontrol yoktu: ölümcül sebep yalnız hedef döngüsünü kırıyordu,
            # tur "tamamlandı" dönüyor, panel seansı HAZIR'a alıp BİR SONRAKİ
            # TURA giriyordu. Yani sürücüyle haberleşme koptuğunda sistem
            # koşmaya devam ediyordu.
            #
            # Kilitlenme seans durumuyla yapılır: HATA'dan çıkış yalnız
            # KAPALI'ya (app/session.py). Operatör sebebi giderip seansı
            # yeniden başlatır.
            if round_no.fatal:
                self._session.transition(SessionState.ERROR, summary.reason)
                log.error(
                    _logger, "panel_locked_after_fatal_error",
                    round_no=round_number, reason=summary.reason,
                )
                self._present_screen(round_no, summary, round_number)
                self._wait_on_last_screen()
                return 1

            stopped = _is_stopped(self._gate)
            self._session.transition(
                SessionState.STOPPED if stopped else SessionState.READY,
                summary.reason if not summary.completed else "",
            )
            log.event(
                _logger, "round_done", round_no=round_number, **_log_fields(summary)
            )

            self._present_screen(round_no, summary, round_number)
            if self._has_exited():
                break

        log.event(_logger, "panel_done", state=self._session.state.value)
        return 0

    def _has_exited(self) -> bool:
        if getattr(self._gate, "exit_requested", False):
            log.event(_logger, "quit_by_user")
            return True
        return False

    # --- sunum -----------------------------------------------------------

    def _present_screen(self, round_no, summary, round_number: int) -> None:
        view = None
        if round_no is not None and summary is not None:
            view = screen.draw_screen(
                round_no, summary, self._cell.model, self._camera.intrinsics_of(),
                self._operator_cfg, round_number, self._options.rounds,
                extra_lines=self._status_lines(),
            )
        if view is None:
            # Kare yoksa (tarama poza hiç gidemedi, ya da kontrol düştü)
            # DURUM PANELİ yine de çizilir. Boş bir pencere "sistem dondu mu"
            # sorusunu doğurur; oysa sebebi söylenebilir bir durum var.
            view = self._panel_only(summary, round_number)

        self._last_screen = view
        if self._options.save:
            _save(view, Path(self._options.save), round_number, self._options.rounds)
        else:
            cv2.imshow(self._window_name, view)
            cv2.waitKey(1)

    def _panel_only(self, summary, round_number: int):
        height = int(settings.get(self._cell_cfg, "camera.resolution.height"))
        lines = self._status_lines()
        if summary is not None:
            lines += [("", "")] + screen.panel_lines(
                summary, None, round_number, self._options.rounds
            )
        return drawing.draw_panel(
            max(height, drawing.needed_height(
                lines, self._operator_cfg, self._window_name)),
            lines, self._operator_cfg, title_text=self._window_name,
        )

    def _status_lines(self) -> list[tuple[str, str]]:
        """Seans ve sürücü durumu — İKİ AYRI SATIR (app/session.py).

        Seans DURDURULDU iken sürücü HAZIR'dır: kol komut kabul eder ama
        operatör istemiyor. Tek satıra indirilseydi "kol neden kıpırdamıyor"
        sorusunun cevabı kaybolurdu.
        """
        prefix = "!" if self._session.state in (SessionState.ERROR, SessionState.STOPPED) else ""
        lines = [
            (f"{prefix}session", self._session.row()),
            ("driver", driver_line(
                self._arm.get_state().state if self._arm is not None else None
            )),
        ]
        if self._check_result is not None:
            lines += [("", "")] + self._check_result.lines()
        elif self._options.unchecked:
            lines.append(("!calibration check", "skipped"))
        if getattr(self._gate, "last_question", None) is not None:
            lines += [
                ("", ""),
                ("last intervention", self._gate.last_question.reason),
                ("  answer", self._gate.last_answer or "-"),
            ]
        return lines

    def _draw_status_strip(self, title_text=None, options=()) -> None:
        """Durum şeridi: başlık + seans/sürücü satırları + varsa seçenekler.

        Son ekranın ÜSTÜNE çizilmez, yanına konur: operatörün en son gördüğü
        tespit görüntüsü kaybolmamalı — durduran şeyin ne olduğuna bakacağı
        yer orası.

        `baslik` verilmezse seansın kendi durumu başlık olur. Bu yol
        hareket sırasında saniyede 20 kez koşuyor (CviKapisi.yokla) ve
        panelin canlı kalmasını sağlayan şey odur.
        """
        lines = [title_text or (self._session.state.value.upper(), ""), ("", "")]
        lines += self._status_lines()
        if options:
            lines += [("", ""), ("options", "")]
            lines += [(f"  {order}", name) for order, name in enumerate(options, 1)]

        height = (
            self._last_screen.shape[0] if self._last_screen is not None
            else int(settings.get(self._cell_cfg, "camera.resolution.height"))
        )
        top_line = lines[0][0]
        strip_area = drawing.draw_panel(
            max(height, drawing.needed_height(
                lines, self._operator_cfg, top_line)),
            lines, self._operator_cfg, title_text=top_line,
        )
        view = (
            strip_area
            if self._last_screen is None
            else drawing.side_by_side(self._last_screen, strip_area)
        )
        cv2.imshow(self._window_name, view)

    def _wait_on_last_screen(self) -> None:
        """Hata ekranını operatör bir tuşa basana kadar açık tutar."""
        if self._options.save:
            return
        cv2.waitKey(0)


# --- küçük yardımcılar ----------------------------------------------------


def _is_stopped(gate) -> bool:
    return bool(getattr(gate, "exit_requested", False))


def _log_fields(summary) -> dict:
    return {
        "found_count": summary.found_holes,
        "processed": summary.processed,
        "skipped": summary.skipped_count(),
        "mean_error_mm": summary.mean_error_mm,
        "duration_s": round(summary.round_duration_s, 2),
        "reasons": dict(summary.reasons),
    }


def _save(view, path: Path, round_number: int, round_count: int) -> None:
    """Pencere açmadan diske yazar. Birden çok turda dosya adına sıra eklenir."""
    target = (
        path if round_count == 1 else path.with_name(f"{path.stem}_{round_number}{path.suffix}")
    )
    target.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(target), view):
        raise DriverError(f"could not write the screen: {target}")
    log.event(_logger, "screen_saved", path=str(target))


def _key_codes(key_names) -> set:
    return {_SPECIAL_KEYS.get(str(name).lower(), ord(str(name)[:1])) for name in key_names}


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Operator panel: start-of-session check, cycle, stop/resume, intervention"
    )
    parser.add_argument("--rounds", type=int, default=5, help="number of cycles to run")
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file"
    )
    parser.add_argument(
        "--part", help="take the part recipe from here instead of the scenario"
    )
    parser.add_argument(
        "--gui", action="store_true", help="also open the simulation window"
    )
    parser.add_argument(
        "--save", help="open no window; write the screen to this PNG path (headless / CI)"
    )
    parser.add_argument(
        "--unchecked", action="store_true",
        help="skip the start-of-session calibration check (the §9 routine is not run)",
    )
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    cell_cfg = settings.load("cell.yaml")
    scenario_cfg = settings.load(options.scenario)
    log.setup(settings.get(cell_cfg, "log"))

    return Panel(
        options,
        {
            "robot": settings.load("robot.yaml"),
            "cell": cell_cfg,
            "vision": settings.load("vision.yaml"),
            "scenario": scenario_cfg,
            "part": settings.load(
                options.part or settings.get(scenario_cfg, "scenario.part")
            ),
        },
    ).run()


if __name__ == "__main__":
    sys.exit(main())
