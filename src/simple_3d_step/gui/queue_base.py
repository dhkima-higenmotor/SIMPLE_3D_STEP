"""Shared Tkinter queue constants, scrollable card builder, and multi-worker pool helpers."""

from __future__ import annotations

import os
import tkinter as tk
from dataclasses import dataclass
from tkinter import ttk
from typing import Any, Callable, Optional

from simple_3d_step.config import threads_per_batch_worker
from simple_3d_step.core.worker import CadWorkerClient
from simple_3d_step.gui.theme import COLORS


STEP_SUFFIXES = {".step", ".stp"}
STEP_FILETYPES = [
    ("STEP Files", ("*.step", "*.stp", "*.STEP", "*.STP")),
    ("All Files", "*.*" if os.name == "nt" else "*"),
]

# Status values shown in Batch Mode and PCB Mode queue tables
ST_PENDING = "Pending"
ST_RUNNING = "Running"
ST_DONE = "Done"
ST_FAILED = "Failed"
ST_CANCELLED = "Cancelled"
ST_SKIPPED = "Skipped"

_STATUS_TO_TAG = {
    ST_DONE: "done",
    ST_FAILED: "failed",
    ST_CANCELLED: "failed",
    ST_RUNNING: "running",
    ST_SKIPPED: "skipped",
}


def row_status_tag(status: str) -> str:
    """Map a queue item status string to its Treeview row styling tag."""
    return _STATUS_TO_TAG.get(status, "pending")


def configure_queue_tree_tags(tree: ttk.Treeview) -> None:
    """Apply consistent semantic row highlight colors to a queue Treeview."""
    tree.tag_configure(
        "done", background=COLORS["success_soft"], foreground=COLORS["success_text"]
    )
    tree.tag_configure(
        "failed", background=COLORS["danger_soft"], foreground=COLORS["danger_text"]
    )
    tree.tag_configure(
        "running", background=COLORS["accent_soft"], foreground=COLORS["accent_text"]
    )
    tree.tag_configure(
        "skipped", background=COLORS["warning_soft"], foreground=COLORS["warning_text"]
    )


def create_scrollable_card_body(
    parent: tk.Misc,
    *,
    width: int = 360,
    padding: int = 10,
    bind_mousewheel: bool = True,
) -> tuple[tk.Canvas, ttk.Frame, ttk.Scrollbar]:
    """Create a vertically scrollable card body with auto-sizing inner frame and wheel support."""
    scroll_wrap = tk.Frame(parent, background=COLORS["surface"])
    scroll_wrap.pack(fill=tk.BOTH, expand=True)

    canvas = tk.Canvas(
        scroll_wrap,
        background=COLORS["surface"],
        highlightthickness=0,
        borderwidth=0,
        width=width,
    )
    vscroll = ttk.Scrollbar(scroll_wrap, orient=tk.VERTICAL, command=canvas.yview)
    canvas.configure(yscrollcommand=vscroll.set)

    canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
    vscroll.pack(side=tk.RIGHT, fill=tk.Y)

    body = ttk.Frame(canvas, style="Card.TFrame", padding=padding)
    body_win = canvas.create_window((0, 0), window=body, anchor=tk.NW)

    def _on_body_configure(_event=None) -> None:
        canvas.configure(scrollregion=canvas.bbox("all"))

    def _on_canvas_configure(event) -> None:
        canvas.itemconfigure(body_win, width=event.width)

    body.bind("<Configure>", _on_body_configure)
    canvas.bind("<Configure>", _on_canvas_configure)

    if bind_mousewheel:
        def _on_mousewheel(event) -> None:
            bbox = canvas.bbox("all")
            if not bbox or bbox[3] <= canvas.winfo_height():
                return
            num = getattr(event, "num", None)
            if num == 4:
                step = -3
            elif num == 5:
                step = 3
            else:
                delta = getattr(event, "delta", 0)
                if delta == 0:
                    return
                step = int(-1 * (delta / 120))
                if step == 0:
                    step = -1 if delta > 0 else 1
            canvas.yview_scroll(step, "units")

        def _bind_wheel(_e=None) -> None:
            canvas.bind_all("<MouseWheel>", _on_mousewheel)
            canvas.bind_all("<Button-4>", _on_mousewheel)
            canvas.bind_all("<Button-5>", _on_mousewheel)

        def _unbind_wheel(_e=None) -> None:
            canvas.unbind_all("<MouseWheel>")
            canvas.unbind_all("<Button-4>")
            canvas.unbind_all("<Button-5>")

        canvas.bind("<Enter>", _bind_wheel)
        canvas.bind("<Leave>", _unbind_wheel)

    return canvas, body, vscroll


@dataclass
class QueueWorkerSlot:
    """Tracks one persistent CAD subprocess and its currently assigned queue item."""

    slot_id: int
    client: CadWorkerClient
    item_idx: Optional[int] = None
    cmd_id: Optional[int] = None
    stage: str = ""
    file_progress: float = 0.0


class MultiWorkerQueueMixin:
    """Shared multi-worker CAD subprocess pool & queue lifecycle mixin for Batch/PCB panels."""

    _WORKER_START_LABEL: str = "background CAD worker process"
    _WORKER_POOL_LABEL: str = "parallel CAD worker"
    _WORKER_READY_LABEL: str = "Background CAD worker"

    _items: list[Any]
    _slots: list[QueueWorkerSlot]
    _worker: Optional[CadWorkerClient]
    _poll_after_id: Optional[str]
    _running: bool
    _stop_requested: bool
    _done_count: int
    _total: int
    _tree: ttk.Treeview
    _log_panel: Any

    @property
    def running(self) -> bool:
        return self._running

    @property
    def completed(self) -> int:
        return self._done_count

    @property
    def total(self) -> int:
        return self._total

    @staticmethod
    def _row_tag(status: str) -> str:
        return row_status_tag(status)

    def _active_slots(self) -> list[QueueWorkerSlot]:
        return [s for s in self._slots if s.item_idx is not None]

    def ensure_worker(self) -> CadWorkerClient:
        """Create the primary persistent CAD worker process lazily on first use."""
        if not self._slots:
            self._log_panel.append_log(f"Starting {self._WORKER_START_LABEL}...")
            client = CadWorkerClient()
            self._slots.append(QueueWorkerSlot(slot_id=0, client=client))
            self._worker = client
            if self._poll_after_id is None:
                self._poll_after_id = self.after(40, self._poll_worker)  # type: ignore[attr-defined]
        return self._slots[0].client

    def _ensure_worker_pool(self, count: int) -> None:
        """Ensure ``count`` persistent CAD workers are running with balanced thread budgets."""
        count = max(1, int(count))
        budget = threads_per_batch_worker(count)
        self.ensure_worker()
        for slot in self._slots[:count]:
            if slot.item_idx is None:
                slot.client.set_max_threads(budget)
        while len(self._slots) < count:
            sid = len(self._slots)
            self._log_panel.append_log(
                f"Starting {self._WORKER_POOL_LABEL} #{sid + 1} (thread budget={budget})..."
            )
            client = CadWorkerClient(max_threads=budget)
            self._slots.append(QueueWorkerSlot(slot_id=sid, client=client))
        if self._poll_after_id is None:
            self._poll_after_id = self.after(40, self._poll_worker)  # type: ignore[attr-defined]

    def _stop_active_workers(self, log_message: str) -> None:
        if not self._running or self._stop_requested:
            return
        self._stop_requested = True
        for slot in self._slots:
            if slot.item_idx is not None:
                slot.client.request_cancel()
        self._update_controls()  # type: ignore[attr-defined]
        self._log_panel.append_log(log_message)

    def _poll_worker_slots(
        self,
        *,
        on_done: Callable[[str, Any, QueueWorkerSlot], None],
    ) -> None:
        self._poll_after_id = None
        if not self._slots:
            return
        try:
            if not self.winfo_exists():  # type: ignore[attr-defined]
                return
        except tk.TclError:
            return

        for slot in list(self._slots):
            for ev in slot.client.poll_events():
                if ev.kind == "worker_ready":
                    tag = f" #{slot.slot_id + 1}" if slot.slot_id > 0 else ""
                    self._log_panel.append_log(f"✔ {self._WORKER_READY_LABEL}{tag} ready")
                elif ev.kind == "progress":
                    cmd_id, frac, msg = ev.payload
                    if cmd_id == slot.cmd_id and self._running:
                        self._on_progress(frac, msg, slot=slot)  # type: ignore[attr-defined]
                elif ev.kind == "done":
                    cmd_id, cmd_name, res = ev.payload
                    if cmd_name == "configure_threads":
                        continue
                    if cmd_id != slot.cmd_id or not self._running:
                        continue
                    on_done(cmd_name, res, slot)
                elif ev.kind == "cancelled":
                    cmd_id, _cmd_name, msg = ev.payload
                    if cmd_id != slot.cmd_id or not self._running:
                        continue
                    self._handle_cancelled(msg, slot=slot)  # type: ignore[attr-defined]
                elif ev.kind in ("error", "crashed"):
                    cmd_id = ev.payload[0]
                    if cmd_id != slot.cmd_id or not self._running:
                        continue
                    self._handle_failure(  # type: ignore[attr-defined]
                        ev.payload[2], crashed=(ev.kind == "crashed"), slot=slot
                    )

        if self._slots:
            self._poll_after_id = self.after(40, self._poll_worker)  # type: ignore[attr-defined]

    def _remove_selected_rows(self) -> None:
        if self._running:
            return
        selected = sorted((int(iid) for iid in self._tree.selection()), reverse=True)
        if not selected:
            self._log_panel.append_log("No rows selected to remove.")
            return
        for idx in selected:
            if 0 <= idx < len(self._items):
                del self._items[idx]
        self._refresh_tree()  # type: ignore[attr-defined]
        self._update_controls()  # type: ignore[attr-defined]
        self._log_panel.append_log(
            f"Removed {len(selected)} file(s) — {len(self._items)} file(s) queued."
        )

    def _clear_all_rows(self, queue_label: str) -> None:
        if self._running or not self._items:
            return
        count = len(self._items)
        self._items.clear()
        self._refresh_tree()  # type: ignore[attr-defined]
        self._update_controls()  # type: ignore[attr-defined]
        self._log_panel.append_log(f"Cleared {count} file(s) from the {queue_label}.")

    def shutdown(self) -> None:
        """Stop polling and cleanly terminate all CAD worker processes in this panel."""
        if self._poll_after_id is not None:
            try:
                self.after_cancel(self._poll_after_id)  # type: ignore[attr-defined]
            except Exception:
                pass
            self._poll_after_id = None
        for slot in self._slots:
            slot.client.shutdown()
        self._slots.clear()
        self._worker = None
