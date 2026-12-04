"""GUI layout, zero-clipping, parameter toggle, and save-directory tests."""

from __future__ import annotations

from pathlib import Path
import sys
from unittest.mock import patch

import pytest

from simple_3d_step.gui.app import Simple3DStepApp
from simple_3d_step.gui.theme import STEP_STYLES
from simple_3d_step.models import AssemblyModel, SimplifyResult, ValidationReport


@pytest.fixture(autouse=True)
def _isolate_config_path(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Prevent GUI tests from overwriting the user's real config.json."""
    monkeypatch.setattr(
        "simple_3d_step.gui.app.get_default_config_path",
        lambda: tmp_path / "test_config.json",
    )


def test_packaged_window_icon_is_available() -> None:
    """The app icons ship with the package as valid .ico (Windows) and .png (Linux/macOS)."""
    import simple_3d_step.gui.app as app_module

    assets_dir = Path(app_module.__file__).with_name("assets")
    icon_ico = assets_dir / "app.ico"
    icon_png = assets_dir / "app.png"
    assert icon_ico.is_file()
    assert icon_ico.read_bytes()[:4] == b"\x00\x00\x01\x00"
    assert icon_png.is_file()
    assert icon_png.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"


def test_gui_default_layout_no_menu_no_clipping_and_params_toggle() -> None:
    app = Simple3DStepApp()
    try:
        app.update()
        ww = app.winfo_width()
        wh = app.winfo_height()
        req_w = app.winfo_reqwidth()
        req_h = app.winfo_reqheight()
        # 1. Menu bar removed & compact default window size
        # (Check requested size on all platforms; tiling WMs on Linux may override mapped size)
        assert app.cget("menu") == ""
        assert req_w <= 1160 and req_h <= 780
        if sys.platform == "win32":
            assert ww <= 1160 and wh <= 780
        # 2. Both toolbar rows fit horizontally inside compact window with large fonts
        assert app._toolbar_row1.winfo_reqwidth() <= ww
        assert app._toolbar_row2.winfo_reqwidth() <= ww
        # 3. Parameter panel hidden by default
        assert len(app._main_pane.panes()) == 1
        assert app._params_visible_var.get() is False
        # 4. Bottom log panel completely inside window (no clipping)
        lp_y = app._log_panel.winfo_y()
        lp_h = app._log_panel.winfo_height()
        lp_req = app._log_panel.winfo_reqheight()
        assert lp_y + lp_h <= wh
        assert lp_h >= lp_req - 2

        # 5. Toggle parameters ON + show BusyBanner simultaneously (worst-case height)
        app._params_visible_var.set(True)
        app._toggle_params_panel()
        app._show_busy_banner("Test Task")
        app.update()

        assert len(app._main_pane.panes()) == 2
        lp_y2 = app._log_panel.winfo_y()
        lp_h2 = app._log_panel.winfo_height()
        assert lp_y2 + lp_h2 <= app.winfo_height()
        assert lp_h2 >= lp_req - 2
        assert app._main_pane.winfo_height() >= 220
        assert app._control_panel.winfo_width() >= 280
        assert app._control_panel._canvas.bbox("all") is not None

        # 5. Toggle parameters OFF again
        app._params_visible_var.set(False)
        app._toggle_params_panel()
        app._hide_busy_banner()
        app.update()
        assert len(app._main_pane.panes()) == 1
    finally:
        app._on_close()


def test_save_dialog_defaults_to_source_step_directory(tmp_path: Path) -> None:
    src_dir = tmp_path / "my_cad_folder"
    src_dir.mkdir()
    src_step = src_dir / "assembly_01.step"
    src_step.write_text("ISO-10303-21;", encoding="utf-8")

    app = Simple3DStepApp()
    try:
        # Even if last_save_dir points elsewhere, save dialog must propose src_step.parent
        app._config.last_save_dir = str(tmp_path / "other_folder")
        app._assembly = AssemblyModel(source_path=src_step, parts=[])
        app._result = SimplifyResult(
            shape=None,
            mode_used="exact",
            validation=ValidationReport(
                is_valid=True,
                solid_count=1,
                shell_count=1,
                face_count=6,
                free_edge_count=0,
                is_watertight=True,
                volume=100.0,
                surface_area=100.0,
                bbox_size=(10.0, 10.0, 10.0),
            ),
            kept_part_count=1,
            removed_part_count=0,
            original_volume=100.0,
            filled_volume_delta=0.0,
            elapsed_seconds=0.1,
        )

        captured: dict[str, object] = {}

        def _fake_saveas(**kwargs):
            captured.update(kwargs)
            return ""  # Cancel save

        with patch("simple_3d_step.gui.app.filedialog.asksaveasfilename", side_effect=_fake_saveas):
            app._on_save_result()

        assert captured["initialdir"] == str(src_dir)
        assert captured["initialfile"] == "assembly_01_simplified.step"
    finally:
        app._on_close()


def test_workflow_step_buttons_visual_completion_states() -> None:
    app = Simple3DStepApp()
    try:
        app.update()
        # Verify Row-1 primary workflow button label is English
        assert app._tb_open.cget("text") == "Open STEP"

        # Initially all 4 workflow buttons are idle and bold
        for key in ("open", "analyze", "simplify", "save"):
            assert app._step_states[key] == "idle"
            btn, label = app._step_buttons[key]
            assert btn.cget("text") == label
            assert btn.cget("background") == STEP_STYLES["idle"]["bg"]
            assert "bold" in str(btn.cget("font")).lower()

        # Verify running state preserves bold font
        app._apply_step_style("analyze", "running")
        assert "bold" in str(app._step_buttons["analyze"][0].cget("font")).lower()

        # Mark steps done sequentially and verify bold font persists
        app._apply_step_style("open", "done")
        app._apply_step_style("analyze", "done")
        app._apply_step_style("simplify", "done")
        app._apply_step_style("save", "done")
        for key in ("open", "analyze", "simplify", "save"):
            btn, label = app._step_buttons[key]
            assert btn.cget("text") == f"✔ {label}"
            assert btn.cget("background") == STEP_STYLES["done"]["bg"]
            assert btn.cget("foreground") == STEP_STYLES["done"]["fg"]
            assert "bold" in str(btn.cget("font")).lower()

        # Manual part selection modification resets downstream simplify & save states (still bold)
        app._on_part_selection_modified()
        assert app._step_states["open"] == "done"
        assert app._step_states["analyze"] == "done"
        assert app._step_states["simplify"] == "idle"
        assert app._step_states["save"] == "idle"
        for key in ("simplify", "save"):
            assert "bold" in str(app._step_buttons[key][0].cget("font")).lower()
    finally:
        app._on_close()


def test_custom_ui_font_live_update_and_settings_dialog_persistence(tmp_path: Path) -> None:
    """Changing GUI font in SettingsDialog updates named Tk fonts immediately and saves to config.json."""
    import tkinter.font as tkfont

    from simple_3d_step.config import load_config
    from simple_3d_step.gui.settings_dialog import SettingsDialog
    from simple_3d_step.gui.theme import list_available_font_families, update_ui_font

    app = Simple3DStepApp()
    try:
        app.update()
        fams = list_available_font_families(app)
        chosen_family = fams[0] if fams else "DejaVu Sans"

        # Direct live font update reconfigures named fonts immediately
        applied_family, applied_size = update_ui_font(app, chosen_family, 12)
        assert applied_size == 12
        base_font = tkfont.nametofont("s3d_base", root=app)
        bold_font = tkfont.nametofont("s3d_base_bold", root=app)
        assert base_font.cget("size") == 12
        assert bold_font.cget("size") == 12
        assert bold_font.cget("weight") == "bold"
        assert base_font.cget("family") == applied_family

        # SettingsDialog saves font selection into config.json and triggers live update callback
        saved_configs = []
        dlg = SettingsDialog(
            app,
            app._config,
            app._config_path,
            on_saved=lambda cfg: (
                saved_configs.append(cfg),
                update_ui_font(app, cfg.ui_font_family, cfg.ui_font_size),
            ),
        )
        dlg._font_family_var.set(chosen_family)
        dlg._font_size_var.set("11")
        dlg._save()
        app.update()

        assert len(saved_configs) == 1
        assert saved_configs[0].ui_font_family == chosen_family
        assert saved_configs[0].ui_font_size == 11
        assert tkfont.nametofont("s3d_base", root=app).cget("size") == 11

        reloaded = load_config(app._config_path)
        assert reloaded.ui_font_family == chosen_family
        assert reloaded.ui_font_size == 11
    finally:
        app._on_close()


def test_single_mode_reset_parameters_button_position_and_behavior(tmp_path: Path) -> None:
    """[Reset Parameters] sits directly left of [Parameters] and restores optimal defaults."""
    from simple_3d_step.config import AppConfig, load_config, save_config

    app = Simple3DStepApp()
    try:
        app.update()
        # 1. Button label & placement strictly to the left of [Parameters] on Row 2
        assert app._tb_reset_params.cget("text") == "Reset Parameters"
        assert app._tb_params.cget("text") == "Parameters"
        reset_right = app._tb_reset_params.winfo_x() + app._tb_reset_params.winfo_width()
        assert reset_right <= app._tb_params.winfo_x()
        assert app._toolbar_row2.winfo_reqwidth() <= app.winfo_width()

        # 2. Seed shared/PCB/viewer fields on disk so we verify reset preserves them
        custom_disk = load_config(app._config_path)
        custom_disk.viewer_executable = r"C:\Custom\Viewer.exe"
        custom_disk.ui_font_size = 12
        custom_disk.pcb_min_board_hole_mm = 1.5
        save_config(custom_disk, app._config_path)
        app._config.viewer_executable = r"C:\Custom\Viewer.exe"
        app._config.ui_font_size = 12

        # 3. Mutate every Single/Batch parameter control away from defaults
        cp = app._control_panel
        cp._num_views_var.set(26)
        cp._grid_res_var.set(96)
        cp._min_vis_pct_var.set(4.5)
        cp._min_vol_var.set(250.0)
        cp._pass2_var.set(False)
        cp._fill_core_var.set(False)
        cp._bridge_gap_var.set(6.5)
        cp._core_inset_var.set(0.5)
        cp._connect_islands_var.set(False)
        cp._island_gap_var.set(8.0)
        cp._remove_holes_var.set(True)
        cp._max_hole_dia_var.set(2.5)
        cp._unify_var.set(False)
        cp._largest_only_var.set(False)
        cp._schema_var.set("AP203")

        # 4. Invoke [Reset Parameters] button
        app._tb_reset_params.invoke()
        app.update()

        defaults = AppConfig()
        assert cp._num_views_var.get() == defaults.num_views == 162
        assert cp._grid_res_var.get() == defaults.grid_resolution == 200
        assert cp._min_vis_pct_var.get() == pytest.approx(defaults.min_visible_ratio_pct)
        assert cp._min_vol_var.get() == pytest.approx(0.0)
        assert cp._pass2_var.get() is defaults.enable_pass2_verify
        assert cp._fill_core_var.get() is defaults.fill_internal_core
        assert cp._bridge_gap_var.get() == pytest.approx(defaults.core_bridge_gap_mm)
        assert cp._core_inset_var.get() == pytest.approx(defaults.core_inset_mm)
        assert cp._connect_islands_var.get() is defaults.connect_floating_parts
        assert cp._island_gap_var.get() == pytest.approx(defaults.max_island_gap_mm)
        assert cp._remove_holes_var.get() is defaults.remove_small_holes
        assert cp._max_hole_dia_var.get() == pytest.approx(defaults.max_hole_diameter)
        assert cp._unify_var.get() is defaults.unify_same_domain
        assert cp._largest_only_var.get() is defaults.keep_largest_only
        assert cp._schema_var.get() == defaults.step_schema

        # 5. Persisted to config.json without clobbering viewer/font/PCB fields
        reloaded = load_config(app._config_path)
        assert reloaded.num_views == 162
        assert reloaded.grid_resolution == 200
        assert reloaded.core_bridge_gap_mm == pytest.approx(3.5)
        assert reloaded.core_inset_mm == pytest.approx(2.0)
        assert reloaded.remove_small_holes is False
        assert reloaded.max_hole_diameter == pytest.approx(10.0)
        assert reloaded.viewer_executable == r"C:\Custom\Viewer.exe"
        assert reloaded.ui_font_size == 12
        assert reloaded.pcb_min_board_hole_mm == pytest.approx(1.5)

        # 6. Batch Mode reloaded the defaults automatically
        assert app._batch_panel._config.num_views == 162
        assert app._batch_panel._config.core_bridge_gap_mm == pytest.approx(3.5)
    finally:
        app._on_close()


