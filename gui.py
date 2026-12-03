"""Desktop telemetry and controls for JESTER."""

import math
import time

import dearpygui.dearpygui as dpg

from robot import format_joints, format_pose
from teleop import Mode, TeleopSession

TELEM_W = 340
BODY_GAP = 12
HEADER_BUDGET = 90
INNER_PAD_X = 48
INNER_PAD_Y = 28


def apply_xray_theme() -> None:
    with dpg.theme() as theme:
        with dpg.theme_component(dpg.mvAll):
            dpg.add_theme_color(dpg.mvThemeCol_WindowBg, (14, 14, 16, 255))
            dpg.add_theme_color(dpg.mvThemeCol_ChildBg, (22, 22, 26, 255))
            dpg.add_theme_color(dpg.mvThemeCol_PopupBg, (22, 22, 26, 255))
            dpg.add_theme_color(dpg.mvThemeCol_Border, (48, 48, 54, 255))
            dpg.add_theme_color(dpg.mvThemeCol_Text, (230, 230, 235, 255))
            dpg.add_theme_color(dpg.mvThemeCol_TextDisabled, (110, 110, 120, 255))
            dpg.add_theme_color(dpg.mvThemeCol_FrameBg, (32, 32, 38, 255))
            dpg.add_theme_color(dpg.mvThemeCol_FrameBgHovered, (42, 42, 50, 255))
            dpg.add_theme_color(dpg.mvThemeCol_FrameBgActive, (52, 52, 60, 255))
            dpg.add_theme_color(dpg.mvThemeCol_TitleBg, (18, 18, 22, 255))
            dpg.add_theme_color(dpg.mvThemeCol_TitleBgActive, (18, 18, 22, 255))
            dpg.add_theme_color(dpg.mvThemeCol_Button, (38, 38, 44, 255))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (55, 55, 64, 255))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, (70, 70, 82, 255))
            dpg.add_theme_color(dpg.mvThemeCol_Header, (38, 38, 44, 255))
            dpg.add_theme_color(dpg.mvThemeCol_Separator, (48, 48, 54, 255))
            dpg.add_theme_color(dpg.mvThemeCol_PlotLines, (90, 230, 200, 255))
            dpg.add_theme_style(dpg.mvStyleVar_WindowRounding, 10)
            dpg.add_theme_style(dpg.mvStyleVar_ChildRounding, 10)
            dpg.add_theme_style(dpg.mvStyleVar_FrameRounding, 8)
            dpg.add_theme_style(dpg.mvStyleVar_GrabRounding, 6)
            dpg.add_theme_style(dpg.mvStyleVar_WindowPadding, 18, 16)
            dpg.add_theme_style(dpg.mvStyleVar_FramePadding, 10, 8)
            dpg.add_theme_style(dpg.mvStyleVar_ItemSpacing, 12, 10)
        with dpg.theme_component(dpg.mvPlot):
            dpg.add_theme_color(
                dpg.mvPlotCol_PlotBg, (10, 10, 12, 255), category=dpg.mvThemeCat_Plots
            )
            dpg.add_theme_color(
                dpg.mvPlotCol_FrameBg, (18, 18, 22, 255), category=dpg.mvThemeCat_Plots
            )
            dpg.add_theme_color(
                dpg.mvPlotCol_AxisGrid, (40, 40, 48, 255), category=dpg.mvThemeCat_Plots
            )
            dpg.add_theme_color(
                dpg.mvPlotCol_AxisText, (140, 140, 150, 255), category=dpg.mvThemeCat_Plots
            )
            dpg.add_theme_color(
                dpg.mvPlotCol_LegendBg, (18, 18, 22, 200), category=dpg.mvThemeCat_Plots
            )
    dpg.bind_theme(theme)

    with dpg.theme(tag="theme_do"):
        with dpg.theme_component(dpg.mvScatterSeries):
            dpg.add_theme_color(
                dpg.mvPlotCol_Line, (70, 160, 180, 255), category=dpg.mvThemeCat_Plots
            )
            dpg.add_theme_style(
                dpg.mvPlotStyleVar_Marker,
                dpg.mvPlotMarker_Circle,
                category=dpg.mvThemeCat_Plots,
            )
            dpg.add_theme_style(
                dpg.mvPlotStyleVar_MarkerSize, 10, category=dpg.mvThemeCat_Plots
            )

    with dpg.theme(tag="theme_follow"):
        with dpg.theme_component(dpg.mvScatterSeries):
            dpg.add_theme_color(
                dpg.mvPlotCol_Line, (90, 230, 200, 255), category=dpg.mvThemeCat_Plots
            )
            dpg.add_theme_style(
                dpg.mvPlotStyleVar_Marker,
                dpg.mvPlotMarker_Circle,
                category=dpg.mvThemeCat_Plots,
            )
            dpg.add_theme_style(
                dpg.mvPlotStyleVar_MarkerSize, 10, category=dpg.mvThemeCat_Plots
            )

    with dpg.theme(tag="theme_suck_on"):
        with dpg.theme_component(dpg.mvButton):
            dpg.add_theme_color(dpg.mvThemeCol_Button, (200, 70, 70, 255))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (230, 90, 90, 255))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, (255, 100, 100, 255))
            dpg.add_theme_color(dpg.mvThemeCol_Text, (255, 255, 255, 255))

    with dpg.theme(tag="theme_suck_off"):
        with dpg.theme_component(dpg.mvButton):
            dpg.add_theme_color(dpg.mvThemeCol_Button, (38, 38, 44, 255))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (55, 55, 64, 255))
            dpg.add_theme_color(dpg.mvThemeCol_Text, (140, 140, 150, 255))


def build_ui(session: TeleopSession) -> None:
    def act(action):
        try:
            action()
        except ValueError as error:
            session.detail = str(error)
        except Exception as error:
            session.fault(error)

    def start_pause():
        if session.mode == Mode.PAUSED:
            session.start()
        else:
            session.pause()

    def toggle_suction():
        follower = session.follower
        enabled = follower.read_suction()
        if session.mode == Mode.FAULT and not enabled:
            raise ValueError("Suction can only be turned off after a fault.")
        follower.set_suction(not enabled)

    with dpg.window(tag="main", label="JESTER", no_title_bar=True, no_move=True,
                    no_resize=True, no_collapse=True, width=1180, height=740):
        with dpg.group(horizontal=True):
            dpg.add_text("JESTER")
            dpg.add_button(label="Home both", tag="btn_home", callback=lambda: act(lambda: session.home("both")))
            dpg.add_button(label="Start", tag="btn_start", callback=lambda: act(start_pause))
            dpg.add_button(label="Swap roles", tag="btn_swap", callback=lambda: act(session.swap))
        dpg.add_text("", tag="status")
        dpg.add_separator()

        with dpg.group(horizontal=True, tag="body"):
            with dpg.child_window(tag="panel_scope", width=780, height=620, border=True):
                with dpg.plot(tag="scope", height=-1, width=-1, no_menus=True, equal_aspects=True):
                    dpg.add_plot_legend(location=dpg.mvPlot_Location_NorthEast)
                    dpg.add_plot_axis(dpg.mvXAxis, label="X mm", tag="scope_x")
                    dpg.set_axis_limits("scope_x", -15, 330)
                    with dpg.plot_axis(dpg.mvYAxis, label="Y mm", tag="scope_y"):
                        dpg.set_axis_limits("scope_y", -320, 320)
                        dpg.add_scatter_series([], [], label="Home", tag="series_home")
                        dpg.add_scatter_series([], [], label="Leader", tag="series_do")
                        dpg.add_scatter_series([], [], label="Follower", tag="series_follow")
                        dpg.add_line_series([], [], tag="series_link")
                dpg.bind_item_theme("series_do", "theme_do")
                dpg.bind_item_theme("series_follow", "theme_follow")

            dpg.add_spacer(width=BODY_GAP, tag="body_gap")

            with dpg.child_window(tag="panel_telem", width=TELEM_W, height=620, border=True):
                for role, color in (("leader", (70, 160, 180)), ("follower", (90, 230, 200))):
                    dpg.add_text(role.capitalize(), color=color)
                    dpg.add_text("", tag=f"{role}_port", wrap=240)
                    dpg.add_text("", tag=f"{role}_pose")
                    dpg.add_text("", tag=f"{role}_joints", wrap=240)
                    dpg.add_separator()
                dpg.add_text("", tag="txt_delta")
                dpg.add_button(tag="btn_suction", label="Follower suction off", width=-1,
                               callback=lambda: act(toggle_suction))
                dpg.add_text("S  Suction    Q  Quit")

    with dpg.handler_registry():
        dpg.add_key_press_handler(dpg.mvKey_Q, callback=lambda: dpg.stop_dearpygui())
        dpg.add_key_press_handler(dpg.mvKey_S, callback=lambda: act(toggle_suction))
        dpg.add_key_press_handler(dpg.mvKey_Escape, callback=lambda: act(session.pause))


def layout_for_viewport(width: int, height: int) -> None:
    """Fit scope + telemetry inside the primary window (never overflow)."""
    if width < 200 or height < 200:
        return

    inner_w = max(480, width - INNER_PAD_X)
    content_h = max(360, height - HEADER_BUDGET - INNER_PAD_Y)

    # Cap telemetry so scope always keeps room; remainder goes to scope.
    telem_w = min(TELEM_W, max(260, inner_w // 3))
    scope_w = inner_w - telem_w - BODY_GAP
    if scope_w < 360:
        # Prefer shrinking telem over overflowing the window.
        telem_w = max(240, inner_w - BODY_GAP - 360)
        scope_w = inner_w - telem_w - BODY_GAP

    dpg.configure_item("panel_scope", width=scope_w, height=content_h)
    dpg.configure_item("panel_telem", width=telem_w, height=content_h)
    dpg.configure_item("body_gap", width=BODY_GAP)


def on_viewport_resize(_sender, app_data) -> None:
    # Prefer the primary window's actual rect — viewport client can be wider
    # than the padded content area, which was clipping telemetry.
    size = dpg.get_item_rect_size("main")
    if size and size[0] >= 200 and size[1] >= 200:
        layout_for_viewport(int(size[0]), int(size[1]))
        return
    w = dpg.get_viewport_client_width()
    h = dpg.get_viewport_client_height()
    if isinstance(app_data, (list, tuple)) and len(app_data) >= 2:
        w = w or int(app_data[0])
        h = h or int(app_data[1])
    layout_for_viewport(w, h)


def update_ui(session: TeleopSession) -> None:
    dpg.set_value("status", f"{session.mode.capitalize()} | {session.detail}")
    paused = session.mode == Mode.PAUSED
    ready = bool(session.leader.home_pose and session.follower.home_pose)
    dpg.configure_item("btn_start", label="Start" if paused else "Pause",
                       enabled=(paused and ready) or session.mode in (Mode.FOLLOWING, Mode.HOMING))
    dpg.configure_item("btn_home", enabled=paused)
    dpg.configure_item("btn_swap", enabled=paused)

    sucking = session.follower.sucking
    dpg.set_item_label("btn_suction", "Follower suction on" if sucking else "Follower suction off")
    dpg.bind_item_theme("btn_suction", "theme_suck_on" if sucking else "theme_suck_off")

    if session.mode == Mode.FAULT:
        for role in ("leader", "follower"):
            dpg.set_value(f"{role}_pose", "Telemetry paused after fault")
            dpg.set_value(f"{role}_joints", "")
        for tag in ("series_do", "series_follow", "series_link", "series_home"):
            dpg.set_value(tag, [[], []])
        dpg.set_value("txt_delta", "")
        return

    for role in ("leader", "follower"):
        robot = session.robot(role)
        home = "home verified" if robot.home_pose else "home pending"
        dpg.set_value(f"{role}_port", f"{robot.port} | {home}")
        if robot.actual is not None:
            dpg.set_value(f"{role}_pose", format_pose(robot.actual))
            dpg.set_value(f"{role}_joints", format_joints(robot.actual.joints))

    lp, fp = session.leader.actual, session.follower.actual
    if lp is not None and fp is not None:
        dpg.set_value("series_do", [[lp.x], [lp.y]])
        dpg.set_value("series_follow", [[fp.x], [fp.y]])
        dpg.set_value("series_link", [[lp.x, fp.x], [lp.y, fp.y]])
        error = math.dist((lp.x, lp.y, lp.z), (fp.x, fp.y, fp.z))
        dpg.set_value("txt_delta", f"TCP separation  {error:.1f} mm")
    home = session.follower.home_pose
    dpg.set_value("series_home", [[home.x], [home.y]] if home else [[], []])



def run_gui(session: TeleopSession) -> int:
    dpg.create_context()
    try:
        dpg.configure_app(manual_callback_management=True)
        apply_xray_theme()
        build_ui(session)
        dpg.create_viewport(title="JESTER", width=1180, height=740, min_width=760, min_height=520,
                            clear_color=(14, 14, 16))
        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main", True)
        dpg.set_viewport_resize_callback(on_viewport_resize)
        layout_for_viewport(1180, 740)
        next_tick = 0.0

        while dpg.is_dearpygui_running():
            dpg.run_callbacks(dpg.get_callback_queue())
            if not dpg.is_dearpygui_running():
                break
            now = time.monotonic()
            if now >= next_tick:
                try:
                    if session.mode == Mode.PAUSED:
                        session.leader.read_pose()
                        session.follower.read_pose()
                    session.tick()
                except Exception as error:
                    session.fault(error)
                update_ui(session)
                next_tick = time.monotonic() + (0.2 if session.mode == Mode.PAUSED else 0.05)
            dpg.render_dearpygui_frame()
        session.pause()
        return int(session.mode == Mode.FAULT)
    finally:
        dpg.destroy_context()
