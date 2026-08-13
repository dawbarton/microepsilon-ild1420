"""Live, scrolling oscilloscope-style view of the ILD1420 distance signal,
built on Matplotlib's ``FuncAnimation``.

The serial read loop runs on a background thread (via
:meth:`ild1420.sensor.ILD1420.measurements`) and hands decoded
:class:`~ild1420.protocol.Measurement` objects to the plotting thread
through a queue, so the GUI stays responsive regardless of the sensor's
measuring rate.
"""

from __future__ import annotations

import queue
import threading
import time
from collections import deque

FIELDS = {
    "distance_mm": ("Distance", "mm"),
    "intensity_pct": ("Intensity", "%"),
    "shutter_us": ("Exposure time", "µs"),
}


def oscilloscope(
    sensor,
    field: str = "distance_mm",
    window_seconds: float = 5.0,
    refresh_ms: int = 30,
    y_range: "tuple[float, float] | None" = None,
):
    """Open a live scrolling plot of ``field`` from ``sensor``.

    Blocks (running the Matplotlib event loop) until the plot window is
    closed, at which point streaming is stopped and the sensor is returned
    to ``OUTPUT NONE``. Requires the sensor's RS422 output selection to
    already include ``field`` (e.g. call
    ``sensor.rs422_additional_values("INTENSITY")`` first if you want to
    plot intensity).

    :param field: one of ``"distance_mm"`` (default), ``"intensity_pct"``,
        ``"shutter_us"``, or any other numeric attribute of
        :class:`~ild1420.protocol.Measurement`.
    :param window_seconds: width of the scrolling time window.
    :param refresh_ms: plot redraw interval.
    :param y_range: fixed ``(min, max)`` for the y-axis; defaults to the
        sensor's measuring range for ``"distance_mm"``, or autoscaling
        otherwise.
    """
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    label, unit = FIELDS.get(field, (field, ""))

    stop_event = threading.Event()
    data_queue: "queue.Queue" = queue.Queue()

    def reader() -> None:
        try:
            for measurement in sensor.measurements(stop_event=stop_event):
                data_queue.put(measurement)
        except Exception as exc:  # surfaced to the plotting thread below
            data_queue.put(exc)

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    times: "deque[float]" = deque()
    values: "deque[float]" = deque()
    t0 = time.monotonic()

    plt.style.use("dark_background")
    fig, ax = plt.subplots(figsize=(9, 5))
    fig.canvas.manager.set_window_title(f"ILD1420 -- {label}")
    ax.set_facecolor("black")
    (line,) = ax.plot([], [], color="#39ff14", linewidth=1.2)
    ax.set_xlabel("Time [s]")
    ax.set_ylabel(f"{label} [{unit}]" if unit else label)
    ax.grid(True, color="#333333", linestyle="--", linewidth=0.5)
    for spine in ax.spines.values():
        spine.set_color("#444444")
    ax.set_xlim(0, window_seconds)

    if y_range is not None:
        ax.set_ylim(*y_range)
    elif field == "distance_mm" and sensor.measuring_range_mm:
        mr = sensor.measuring_range_mm
        ax.set_ylim(-0.05 * mr, 1.05 * mr)

    readout = ax.text(
        0.99, 0.97, "", transform=ax.transAxes, ha="right", va="top",
        fontsize=20, color="#39ff14", family="monospace",
    )
    status_text = ax.text(
        0.01, 0.97, "", transform=ax.transAxes, ha="left", va="top",
        fontsize=10, color="#ff5555",
    )

    error_holder: list[BaseException] = []

    def on_close(_event) -> None:
        stop_event.set()

    fig.canvas.mpl_connect("close_event", on_close)

    def update(_frame):
        got_any = False
        latest_status = ""
        while True:
            try:
                item = data_queue.get_nowait()
            except queue.Empty:
                break
            if isinstance(item, BaseException):
                error_holder.append(item)
                stop_event.set()
                break
            got_any = True
            times.append(item.t)
            value = getattr(item, field, None)
            values.append(value if value is not None else float("nan"))
            if item.distance_status:
                latest_status = item.distance_status

        if times:
            cutoff = times[-1] - window_seconds
            while len(times) > 1 and times[0] < cutoff:
                times.popleft()
                values.popleft()

        if got_any and times:
            line.set_data(times, values)
            right = max(window_seconds, times[-1])
            ax.set_xlim(max(0.0, right - window_seconds), right)
            if y_range is None and field != "distance_mm":
                finite = [v for v in values if v == v]  # filter NaN
                if finite:
                    lo, hi = min(finite), max(finite)
                    pad = (hi - lo) * 0.1 or 1.0
                    ax.set_ylim(lo - pad, hi + pad)
            last = values[-1]
            readout.set_text(f"{last:.4f} {unit}" if last == last else "-- ")
            status_text.set_text(latest_status)

        if error_holder:
            # Stop the timer, but don't close the figure from inside this
            # callback: closing sets animation.event_source = None (to break
            # a reference cycle), and matplotlib's own _step() -- which is
            # what invoked this callback -- touches self.event_source right
            # after we return, so closing synchronously here crashes it with
            # an AttributeError. Defer the close to a one-shot timer so it
            # runs after _step() has already finished with event_source.
            animation.event_source.stop()
            closer = fig.canvas.new_timer(interval=10)
            closer.single_shot = True
            closer.add_callback(lambda: plt.close(fig))
            closer.start()

        return line, readout, status_text

    animation = FuncAnimation(fig, update, interval=refresh_ms, blit=False, cache_frame_data=False)
    try:
        plt.show()
    finally:
        stop_event.set()
        thread.join(timeout=2.0)

    if error_holder:
        raise error_holder[0]

    return animation
