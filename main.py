"""
JESTER — monkey do / monkey follow
"""

from __future__ import annotations

import argparse
import math
import sys
from contextlib import ExitStack

import dearpygui.dearpygui as dpg

from robot import (
    FACTORY_HOME_JOINTS,
    HOME_TOLERANCE_DEG,
    RobotController,
    RobotPose,
    pair_leader_follower,
    print_serial_ports,
)

# Shared runtime (filled in main)
_state: dict = {}

TELEM_W = 320
BODY_GAP = 12
HEADER_BUDGET = 72
# Theme WindowPadding is (18, 16); keep a little extra for borders/scroll.
INNER_PAD_X = 48
INNER_PAD_Y = 28


class LeaderFilter:
    def __init__(self, alpha: float = 0.4) -> None:
        self.alpha = alpha
        self.value: RobotPose | None = None

    def update(self, sample: RobotPose) -> RobotPose:
        if self.value is None:
            self.value = sample
            return sample
        a, b = self.alpha, 1.0 - self.alpha
        v = self.value
        self.value = RobotPose(
            a * sample.x + b * v.x,
            a * sample.y + b * v.y,
            a * sample.z + b * v.z,
            a * sample.r + b * v.r,
            sample.j1,
            sample.j2,
            sample.j3,
            sample.j4,
        )
        return self.value


def parse_args():
    p = argparse.ArgumentParser(description="JESTER — monkey do / monkey follow")
    p.add_argument("--list-ports", action="store_true")
    p.add_argument("--leader", default=None)
    p.add_argument("--follower", default=None)
    p.add_argument("--swap", action="store_true")
    p.add_argument("--external-leader", action="store_true",
                   help="read the leader's pose while its external controller drives it")
    p.add_argument("--robot", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--port", default=None, help=argparse.SUPPRESS)
    return p.parse_args()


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


def _fmt_pose(p: RobotPose) -> str:
    return f"X {p.x:6.1f}  Y {p.y:6.1f}  Z {p.z:5.1f}  R {p.r:5.1f}"


def toggle_suction() -> None:
    follower: RobotController = _state["follower"]
    follower.set_suck(not follower.sucking)
    _refresh_suction_button()


def _refresh_suction_button() -> None:
    follower: RobotController = _state["follower"]
    if follower.sucking:
        dpg.set_item_label("btn_suction", "SUCTION  ACTIVE")
        dpg.bind_item_theme("btn_suction", "theme_suck_on")
    else:
        dpg.set_item_label("btn_suction", "SUCTION  STANDBY")
        dpg.bind_item_theme("btn_suction", "theme_suck_off")


def build_ui(leader: RobotController, follower: RobotController) -> None:
    lp, fp = leader.home, follower.home
    with dpg.window(
        tag="main",
        label="JESTER",
        no_title_bar=True,
        no_move=True,
        no_resize=True,
        no_collapse=True,
        no_bring_to_front_on_focus=True,
        width=1180,
        height=740,
    ):
        with dpg.group(horizontal=True, tag="header"):
            dpg.add_text("JESTER", tag="title")
            dpg.add_spacer(width=16)
            dpg.add_text("monkey do / monkey follow", color=(120, 120, 130))
            dpg.add_spacer(width=40)
            dpg.add_text("IMAGING", color=(90, 90, 100))
            dpg.add_spacer(width=12)
            dpg.add_text("LIVE", color=(90, 230, 200), tag="live_badge")

        dpg.add_separator()
        dpg.add_spacer(height=6)

        with dpg.group(horizontal=True, tag="body"):
            with dpg.child_window(tag="panel_scope", width=780, height=620, border=True):
                dpg.add_text("SCOPE  /  XY", color=(110, 110, 120))
                with dpg.plot(
                    tag="scope",
                    height=-1,
                    width=-1,
                    no_menus=True,
                    equal_aspects=True,
                ):
                    dpg.add_plot_legend(location=dpg.mvPlot_Location_NorthEast)
                    dpg.add_plot_axis(dpg.mvXAxis, label="X mm", tag="scope_x")
                    dpg.set_axis_limits("scope_x", 100, 300)
                    with dpg.plot_axis(dpg.mvYAxis, label="Y mm", tag="scope_y"):
                        dpg.set_axis_limits("scope_y", -250, 250)
                        dpg.add_scatter_series(
                            [lp.x], [lp.y], label="neutral", tag="series_neutral"
                        )
                        dpg.add_scatter_series(
                            [lp.x], [lp.y], label="do", tag="series_do"
                        )
                        dpg.add_scatter_series(
                            [fp.x], [fp.y], label="follow", tag="series_follow"
                        )
                        dpg.add_line_series(
                            [lp.x, fp.x],
                            [lp.y, fp.y],
                            label="link",
                            tag="series_link",
                        )
                dpg.bind_item_theme("series_do", "theme_do")
                dpg.bind_item_theme("series_follow", "theme_follow")

            dpg.add_spacer(width=BODY_GAP, tag="body_gap")

            with dpg.child_window(
                tag="panel_telem", width=TELEM_W, height=620, border=True
            ):
                dpg.add_text("TELEMETRY", color=(110, 110, 120))
                dpg.add_separator()
                dpg.add_spacer(height=4)

                dpg.add_text("LEADER  /  DO", color=(70, 160, 180))
                dpg.add_text(_fmt_pose(lp), tag="txt_leader", color=(200, 210, 220))
                dpg.add_text(
                    leader.port.replace("/dev/", ""),
                    color=(90, 90, 100),
                    tag="txt_leader_port",
                )

                dpg.add_spacer(height=10)
                dpg.add_separator()
                dpg.add_spacer(height=10)

                dpg.add_text("PRIMARY  /  FOLLOW", color=(90, 230, 200))
                dpg.add_text(_fmt_pose(fp), tag="txt_follow", color=(200, 210, 220))
                dpg.add_text(
                    follower.port.replace("/dev/", ""),
                    color=(90, 90, 100),
                    tag="txt_follow_port",
                )

                dpg.add_spacer(height=14)
                dpg.add_separator()
                dpg.add_spacer(height=10)

                dpg.add_text("DELTA", color=(110, 110, 120))
                dpg.add_text("0.0 mm", tag="txt_delta", color=(90, 230, 200))

                dpg.add_spacer(height=8)
                dpg.add_text("DEPTH  Z", color=(110, 110, 120))
                dpg.add_text("do", color=(90, 90, 100))
                dpg.add_slider_float(
                    tag="slider_z_leader",
                    label="",
                    default_value=lp.z,
                    min_value=-40,
                    max_value=140,
                    width=-1,
                    no_input=True,
                )
                dpg.add_text("follow", color=(90, 90, 100))
                dpg.add_slider_float(
                    tag="slider_z_follow",
                    label="",
                    default_value=fp.z,
                    min_value=-40,
                    max_value=140,
                    width=-1,
                    no_input=True,
                )

                dpg.add_spacer(height=18)
                dpg.add_button(
                    tag="btn_suction",
                    label="SUCTION  STANDBY",
                    width=-1,
                    height=48,
                    callback=lambda: toggle_suction(),
                )
                dpg.bind_item_theme("btn_suction", "theme_suck_off")

                dpg.add_spacer(height=12)
                dpg.add_text("S suction   Q quit", color=(80, 80, 90))

    with dpg.handler_registry():
        dpg.add_key_press_handler(dpg.mvKey_Q, callback=lambda: dpg.stop_dearpygui())
        dpg.add_key_press_handler(dpg.mvKey_S, callback=lambda: toggle_suction())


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


def update_ui(lp: RobotPose, fp: RobotPose, err: float) -> None:
    dpg.set_value("series_do", [[lp.x], [lp.y]])
    dpg.set_value("series_follow", [[fp.x], [fp.y]])
    dpg.set_value("series_link", [[lp.x, fp.x], [lp.y, fp.y]])
    dpg.set_value("txt_leader", _fmt_pose(lp))
    dpg.set_value("txt_follow", _fmt_pose(fp))
    dpg.set_value("txt_delta", f"{err:5.1f} mm")
    dpg.set_value("slider_z_leader", lp.z)
    dpg.set_value("slider_z_follow", fp.z)
    if err < 8:
        dpg.configure_item("txt_delta", color=(90, 230, 200))
    elif err < 25:
        dpg.configure_item("txt_delta", color=(80, 180, 255))
    else:
        dpg.configure_item("txt_delta", color=(90, 90, 255))


def main() -> None:
    args = parse_args()
    if args.list_ports:
        print_serial_ports()
        return

    leader_port, follower_port = pair_leader_follower(
        args.leader, args.follower, swap=args.swap
    )
    print("JESTER — monkey do / monkey follow")
    print(f"  Leader  (do):     {leader_port}")
    print(f"  Primary (follow): {follower_port}")
    if args.external_leader:
        print("  Leader input: external controller. Keep the sticks centered until startup verifies both poses.")

    with ExitStack() as arms:
        leader = RobotController(leader_port, name="leader", velocity=80.0, acceleration=80.0,
                                 read_only=args.external_leader)
        arms.callback(leader.close)
        leader_start = leader.check_homing_pose()
        target = FACTORY_HOME_JOINTS
        if args.external_leader:
            leader.check_following_workspace(leader_start)
            target = leader_start.joints
        follower = RobotController(follower_port, name="follower", velocity=150.0, acceleration=150.0)
        arms.callback(follower.close)
        follower.check_homing_pose()
        if args.external_leader:
            leader.verify_start_pose(target)
        else:
            leader.move_to_start_pose(target)
        follower.move_to_start_pose(target)
        leader_home = leader.verify_start_pose(target)
        follower_home = follower.verify_start_pose(target)
        if args.external_leader:
            leader.check_following_workspace(leader_home)
            follower.check_following_workspace(follower_home)
        if any(abs(a - b) > HOME_TOLERANCE_DEG for a, b in zip(leader_home.joints, follower_home.joints)):
            raise RuntimeError(f"Starting poses differ: leader {leader_home.joints}, follower {follower_home.joints}")
        label = "Shared starting pose" if args.external_leader else "Shared home"
        print(f"{label} verified: leader {leader_home.joints}, follower {follower_home.joints}")
        if args.external_leader:
            arms.callback(follower.stop_following)
        follower.start_following()
        run_console(leader, follower)


def run_console(leader: RobotController, follower: RobotController) -> None:
    _state["leader"] = leader
    _state["follower"] = follower

    filt = LeaderFilter()
    tick = 0

    dpg.create_context()
    apply_xray_theme()
    build_ui(leader, follower)
    dpg.create_viewport(
        title="JESTER",
        width=1180,
        height=740,
        min_width=760,
        min_height=520,
        resizable=True,
        clear_color=(14, 14, 16),
    )
    dpg.setup_dearpygui()
    dpg.show_viewport()
    dpg.set_primary_window("main", True)
    dpg.set_viewport_resize_callback(on_viewport_resize)
    layout_for_viewport(1180, 740)
    layout_for_viewport(
        dpg.get_viewport_client_width() or 1180,
        dpg.get_viewport_client_height() or 740,
    )

    try:
        while dpg.is_dearpygui_running():
            if tick < 2:
                on_viewport_resize(None, None)
            lp = filt.update(leader.read_pose())
            follower.follow_jester(lp, leader.home)
            tick += 1
            fp = follower.read_pose() if tick % 6 == 0 else follower.actual
            err = math.sqrt(
                (lp.x - fp.x) ** 2 + (lp.y - fp.y) ** 2 + (lp.z - fp.z) ** 2
            )
            update_ui(lp, fp, err)
            dpg.render_dearpygui_frame()
    finally:
        dpg.destroy_context()


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"Fatal: {e}", file=sys.stderr)
        sys.exit(1)
        raise
