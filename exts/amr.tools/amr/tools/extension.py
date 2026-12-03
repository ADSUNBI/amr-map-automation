"""AMR Tools - map2 export, live driving parameter tuning, AMR geometry and sensor.

Exports map2 straight from the scan log held in memory (builtins._scan_log).
Segment fitting and covariance come from map2_converter.py, imported at runtime
so both paths stay in sync.
"""

import builtins
import importlib.util
import math
import os

import omni.ext
import omni.ui as ui
import omni.usd

WINDOW_TITLE = "AMR Tools"

# map/ is four levels up: exts/amr.tools/amr/tools -> map/ (converter in map/core/)
_HERE = os.path.dirname(os.path.abspath(__file__))
_MAP_DIR = os.path.abspath(os.path.join(_HERE, "..", "..", "..", ".."))
_CONVERTER = os.path.join(_MAP_DIR, "core", "map2_converter.py")
_ROBOT_BUILDER = os.path.join(_MAP_DIR, "robots", "build_robot.py")
DEFAULT_SPEC = os.path.join(_MAP_DIR, "robots", "tr_amr", "robot.json")

# 실행 스크립트(virtual_driving.py)가 정한 결과 폴더가 있으면 그곳에 저장
_OUT_DIR = os.environ.get("AMR_MAP_OUTPUT_DIR") or os.path.join(_MAP_DIR, "output")
# virtual_driving.py 는 생성물 폴더로 output/<현장>/route 를 넘기고, 기준맵은 그 위 폴더에 둔다
_SITE_DIR = os.path.dirname(_OUT_DIR) if os.path.basename(os.path.normpath(_OUT_DIR)) == "route" else _OUT_DIR
DEFAULT_OUT = os.path.join(_SITE_DIR, os.path.basename(os.path.normpath(_SITE_DIR)) + "_standard.map2")

# Driving parameters, read live by robots/scripts/amr_driving_script_node.py
# through builtins. Keep the defaults in step with DEFAULTS in that file.
TURN_IN_PLACE = ("amr_turn_in_place", True)

# (group, [(builtins key, label, default, min, max), ...])
PARAM_GROUPS = [
    ("Drive", [
        ("amr_max_speed",     "max speed (m/s)",        1.5,  0.1,  4.0),
        ("amr_accel",         "accel / brake (m/s2)",   1.0,  0.1,  5.0),
        ("amr_heading_gain",  "line-follow gain",       1.5,  0.0,  5.0),
    ]),
    ("Turn in place", [
        ("amr_max_turn_rate", "max turn rate (rad/s)",  0.8,  0.1,  3.0),
        ("amr_turn_gain",     "turn gain",              2.0,  0.5,  8.0),
        ("amr_min_turn_rate", "min turn rate (rad/s)",  0.15, 0.0,  1.5),
        ("amr_align_tol_deg", "align tolerance (deg)",  1.5,  0.2, 10.0),
        ("amr_realign_deg",   "re-align above (deg)",   8.0,  2.0, 45.0),
    ]),
    ("Arrival", [
        ("amr_pos_tol",       "position tolerance (m)", 0.05, 0.01, 0.5),
        ("amr_settle_time",   "settle time (s)",        0.3,  0.0,  2.0),
        ("amr_arrive_dist",   "smooth: switch at (m)",  1.2,  0.2,  3.0),
    ]),
    ("Safety", [
        ("amr_obstacle_dist", "obstacle stop (m)",      1.5,  0.3,  5.0),
    ]),
    # Wheel radius / wheel base come from the AMR Geometry section (robot.json).
]
PARAMS = [row for _, rows in PARAM_GROUPS for row in rows]

# AMR geometry and sensor fields: (robot.json section, title, [(key, label), ...])
GEOM_GROUPS = [
    ("body", "Body", [
        ("length",                "length (m)"),
        ("width",                 "width (m)"),
        ("height",                "height (m)"),
        ("ground_clearance",      "ground clearance (m)"),
    ]),
    ("wheels", "Wheels", [
        ("radius",                "wheel radius (m)"),
        ("width",                 "wheel width (m)"),
        ("front_rear_distance",   "front-rear distance (m)"),
        ("side_inset",            "side inset (m)"),
    ]),
    ("lidar", "LiDAR", [
        ("x",                     "x from center (m)"),
        ("y",                     "y from center (m)"),
        ("z",                     "height (m)"),
        ("yaw",                   "yaw (deg)"),
        ("horizontal_fov",        "horizontal FOV (deg)"),
        ("horizontal_resolution", "resolution (deg)"),
        ("min_range",             "min range (m)"),
        ("max_range",             "max range (m)"),
    ]),
    ("lidar2", "LiDAR 2 (same height, FOV and range as LiDAR)", [
        ("enabled",               "enabled (1 = yes, 0 = no)"),
        ("x",                     "x from center (m)"),
        ("y",                     "y from center (m)"),
        ("yaw",                   "yaw (deg)"),
    ]),
]


def _load_module(path, name):
    if not os.path.exists(path):
        raise FileNotFoundError(path)
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load_converter():
    """Load map2_converter.py as a module."""
    if not os.path.exists(_CONVERTER):
        raise FileNotFoundError(_CONVERTER)
    spec = importlib.util.spec_from_file_location("_map2_converter", _CONVERTER)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class AmrToolsExtension(omni.ext.IExt):

    def on_startup(self, ext_id):
        self._window = ui.Window(WINDOW_TITLE, width=460, height=620)
        self._out_model = ui.SimpleStringModel(DEFAULT_OUT)
        self._status = None
        self._param_models = {}
        self._geom_models = {}
        self._geom_spec = None
        self._spec_model = ui.SimpleStringModel(DEFAULT_SPEC)
        self._geom_status = None
        self._geom_info = None

        # Seed defaults so the script node works whether or not this
        # extension is enabled - it reads via getattr(builtins, key, default).
        for key, _, default, _, _ in PARAMS:
            if not hasattr(builtins, key):
                setattr(builtins, key, default)
        key, default = TURN_IN_PLACE
        if not hasattr(builtins, key):
            setattr(builtins, key, 1.0 if default else 0.0)
        self._turn_model = None

        self._build_ui()
        self._dock_to_stage()

    def _dock_to_stage(self):
        """Dock next to the Stage panel as a tab."""
        import asyncio
        import omni.kit.app

        async def dock():
            # Stage window may not exist yet at startup
            for _ in range(20):
                await omni.kit.app.get_app().next_update_async()
                stage_win = ui.Workspace.get_window("Stage")
                if stage_win:
                    self._window.dock_in(stage_win, ui.DockPosition.SAME)
                    self._window.focus()
                    return

        asyncio.ensure_future(dock())

    def on_shutdown(self):
        if self._window:
            self._window.destroy()
            self._window = None

    # ------------------------------------------------------------------ UI

    def _build_ui(self):
        with self._window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=6, height=0):
                    with ui.CollapsableFrame("Map2 Export", height=0):
                        self._build_export_tab()
                    with ui.CollapsableFrame("AMR Params", height=0):
                        self._build_params_tab()
                    with ui.CollapsableFrame("AMR Geometry & Sensor", height=0):
                        self._build_geometry_tab()

    def _build_export_tab(self):
        with ui.VStack(spacing=6, height=0):
            ui.Spacer(height=2)
            with ui.HStack(height=24, spacing=6):
                ui.Label("Output", width=60)
                ui.StringField(model=self._out_model)

            ui.Button("Export map2", height=32, clicked_fn=self._on_export)

            self._status = ui.Label("Drive first, then press Export.",
                                    word_wrap=True)
            ui.Spacer(height=2)

    def _build_params_tab(self):
        with ui.VStack(spacing=4, height=0):
            ui.Spacer(height=2)

            key, _ = TURN_IN_PLACE
            with ui.HStack(height=22, spacing=6):
                ui.Label("turn in place", width=150)
                self._turn_model = ui.SimpleBoolModel(
                    getattr(builtins, key, 1.0) >= 0.5)
                ui.CheckBox(model=self._turn_model, width=20)
                ui.Label("off = smooth (cuts corners)",
                         style={"color": 0xFF888888})
                self._turn_model.add_value_changed_fn(
                    lambda m, k=key: setattr(
                        builtins, k, 1.0 if m.get_value_as_bool() else 0.0))

            for group, rows in PARAM_GROUPS:
                ui.Spacer(height=4)
                ui.Label(group, height=18, style={"color": 0xFFB0B0B0})
                for key, label, default, lo, hi in rows:
                    with ui.HStack(height=22, spacing=6):
                        ui.Label(label, width=150)
                        model = ui.SimpleFloatModel(
                            getattr(builtins, key, default))
                        ui.FloatSlider(model=model, min=lo, max=hi)
                        model.add_value_changed_fn(
                            lambda m, k=key: setattr(
                                builtins, k, float(m.get_value_as_float())))
                        self._param_models[key] = model

            ui.Spacer(height=4)
            ui.Button("Reset to defaults", height=26,
                      clicked_fn=self._on_reset)
            ui.Label("Applied live while driving.", word_wrap=True)
            ui.Spacer(height=2)

    def _build_geometry_tab(self):
        with ui.VStack(spacing=4, height=0):
            ui.Spacer(height=2)
            with ui.HStack(height=24, spacing=6):
                ui.Label("Spec", width=40)
                ui.StringField(model=self._spec_model)
                ui.Button("Load", width=50, clicked_fn=self._on_geom_load)

            for section, title, rows in GEOM_GROUPS:
                ui.Spacer(height=4)
                ui.Label(title, height=18, style={"color": 0xFFB0B0B0})
                for key, label in rows:
                    with ui.HStack(height=22, spacing=6):
                        ui.Label(label, width=170)
                        model = ui.SimpleFloatModel(0.0)
                        ui.FloatField(model=model)
                        model.add_value_changed_fn(lambda m: self._update_geom_info())
                        self._geom_models[(section, key)] = model

            self._geom_info = ui.Label("", word_wrap=True, style={"color": 0xFF888888})
            ui.Spacer(height=4)
            with ui.HStack(height=28, spacing=6):
                ui.Button("Apply to open scene", clicked_fn=self._on_geom_apply)
                ui.Button("Save robot.json", clicked_fn=self._on_geom_save)
                ui.Button("Rebuild robot USD", clicked_fn=self._on_geom_rebuild)
            self._geom_status = ui.Label(
                "Apply changes the robot in the open scene (stop the simulation first). "
                "Save + Rebuild writes robot.json and the robot USD used by virtual_driving.py.",
                word_wrap=True)
            ui.Spacer(height=2)
        self._on_geom_load()

    # -------------------------------------------------------------- actions

    def _geom_set_status(self, text):
        if self._geom_status:
            self._geom_status.text = text
        print("[AMR Tools] " + text.replace("\n", " | "))

    def _spec_path(self):
        return self._spec_model.get_value_as_string().strip() or DEFAULT_SPEC

    def _spec_from_fields(self):
        import copy
        spec = copy.deepcopy(self._geom_spec or {})
        for (section, key), model in self._geom_models.items():
            spec.setdefault(section, {})[key] = round(float(model.get_value_as_float()), 4)
        return spec

    def _update_geom_info(self):
        if not self._geom_info or not self._geom_spec:
            return
        try:
            b = _load_module(_ROBOT_BUILDER, "_build_robot")
            d = b.derived(self._spec_from_fields())
            self._geom_info.text = ("wheel track {:.2f} m, route clearance radius {:.2f} m. "
                                    "After changing size or LiDAR height, re-run virtual_driving.py "
                                    "(route and slice height use these).").format(
                                        d["wheel_track"], d["robot_radius"])
        except Exception:
            pass

    def _on_geom_load(self):
        try:
            b = _load_module(_ROBOT_BUILDER, "_build_robot")
            self._geom_spec = b.load_spec(self._spec_path())
            for (section, key), model in self._geom_models.items():
                model.set_value(float(self._geom_spec.get(section, {}).get(key, 0.0)))
            self._update_geom_info()
            self._geom_set_status("Loaded " + os.path.relpath(self._spec_path(), _MAP_DIR))
        except Exception as exc:
            self._geom_set_status("Load failed: " + str(exc))

    def _on_geom_apply(self):
        try:
            import omni.timeline
            if omni.timeline.get_timeline_interface().is_playing():
                self._geom_set_status("Stop the simulation first, then Apply.")
                return
            stage = omni.usd.get_context().get_stage()
            if stage is None or not stage.GetPrimAtPath("/World/simplerobot").IsValid():
                self._geom_set_status("No robot (/World/simplerobot) in the open scene.")
                return
            b = _load_module(_ROBOT_BUILDER, "_build_robot")
            spec = self._spec_from_fields()
            summary = b.apply_spec(stage, spec)
            d = b.derived(spec)
            setattr(builtins, "amr_wheel_radius", float(spec["wheels"]["radius"]))
            setattr(builtins, "amr_wheel_base", float(d["wheel_track"]))
            self._geom_set_status("Applied to open scene (not saved): " + summary
                                  + "\nPress Play to drive with it. Save + Rebuild to keep it.")
        except Exception as exc:
            self._geom_set_status("Apply failed: " + str(exc))

    def _on_geom_save(self):
        try:
            b = _load_module(_ROBOT_BUILDER, "_build_robot")
            spec = self._spec_from_fields()
            b.save_spec(spec, self._spec_path())
            self._geom_spec = spec
            self._geom_set_status("Saved " + os.path.relpath(self._spec_path(), _MAP_DIR))
        except Exception as exc:
            self._geom_set_status("Save failed: " + str(exc))

    def _on_geom_rebuild(self):
        try:
            self._on_geom_save()
            b = _load_module(_ROBOT_BUILDER, "_build_robot")
            out = b.build(self._spec_path())
            self._geom_set_status("Rebuilt " + os.path.relpath(out, _MAP_DIR)
                                  + ". Re-run virtual_driving.py to drive with it.")
        except Exception as exc:
            self._geom_set_status("Rebuild failed: " + str(exc))

    def _on_reset(self):
        for key, _, default, _, _ in PARAMS:
            setattr(builtins, key, default)
            if key in self._param_models:
                self._param_models[key].set_value(default)
        key, default = TURN_IN_PLACE
        setattr(builtins, key, 1.0 if default else 0.0)
        if self._turn_model is not None:
            self._turn_model.set_value(default)

    def _on_export(self):
        try:
            path = self._out_model.get_value_as_string().strip()
            if not path:
                self._set_status("Enter an output path.")
                return

            scans = getattr(builtins, "_scan_log", None)
            if not scans:
                self._set_status(
                    "No scan data. Press Play and let the lidar run, "
                    "then try again.")
                return

            conv = _load_converter()
            self._set_status(self._export(conv, scans, path))

        except FileNotFoundError as exc:
            self._set_status("map2_converter.py not found: " + str(exc))
        except Exception as exc:      # keep the UI alive on any failure
            self._set_status("Failed: " + str(exc))

    def _export(self, conv, scans, out_path):
        import numpy as np

        offset = getattr(builtins, "_lidar_off", (0.0, 0.0))

        # Same transform map2_converter.load_scans does for the NPZ, applied to
        # the in-memory log. Entries are (x, y, yaw, robot-frame points,
        # sensor x, sensor y); older 4-tuples are single-LiDAR, sensor-frame.
        world_scans = []
        for entry in scans:
            rx, ry, yaw, local = entry[:4]
            pts = np.asarray(local, dtype=np.float64).reshape(-1, 2)
            if len(entry) >= 6:
                sx, sy = float(entry[4]), float(entry[5])
            else:
                sx, sy = float(offset[0]), float(offset[1])
                pts = pts + np.array([sx, sy])
            scan = conv.scan_to_world(rx, ry, yaw, pts, sx, sy)
            if scan is not None:
                world_scans.append(scan)

        if not world_scans:
            return "Scan log holds no usable points."

        points, _, point_scan = conv.flatten(world_scans)
        origins = np.array([s["origin"] for s in world_scans])

        segments = conv.extract_segments(points)
        if not segments:
            return "No segments could be fitted. Drive further and retry."

        weak = 0
        for seg in segments:
            cov, views, incidence = conv.segment_covariance(
                seg, points, origins, point_scan)
            seg["cov"] = cov
            seg["viewpoints"] = views
            seg["incidence"] = incidence
            if views < 3 or incidence < 0.35:
                weak += 1

        nodes = self._waypoints_from_stage()

        parent = os.path.dirname(os.path.abspath(out_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        conv.write_map2(out_path, segments, nodes)

        msg = ("Saved " + os.path.basename(out_path) + "\n"
               + str(len(world_scans)) + " scans / "
               + str(len(segments)) + " segments / "
               + str(len(nodes)) + " nodes")
        if weak:
            msg += ("\n" + str(weak) + " weakly observed segment(s) - "
                    "re-drive those areas.")
        if not nodes:
            msg += "\nNo waypoints found (/World/Environment/Waypoints)."
        return msg

    def _waypoints_from_stage(self):
        """Read waypoints from the open stage."""
        from pxr import UsdGeom

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return []

        scope = None
        for path in ("/World/Environment/Waypoints", "/Environment/Waypoints"):
            prim = stage.GetPrimAtPath(path)
            if prim and prim.IsValid():
                scope = prim
                break
        if scope is None:
            return []

        nodes = []
        for child in scope.GetChildren():
            matrix = UsdGeom.Xformable(child).ComputeLocalToWorldTransform(0)
            t = matrix.ExtractTranslation()
            rot = matrix.ExtractRotationMatrix()
            heading = math.degrees(math.atan2(rot[0][1], rot[0][0]))

            node_id = -1
            name = child.GetName()
            links = []

            attr = child.GetAttribute("ant:nodeId")
            if attr and attr.IsValid() and attr.Get() is not None:
                node_id = int(attr.Get())
            attr = child.GetAttribute("ant:name")
            if attr and attr.IsValid() and attr.Get() is not None:
                name = str(attr.Get())
            attr = child.GetAttribute("ant:linksTo")
            if attr and attr.IsValid() and attr.Get() is not None:
                links = [int(v) for v in attr.Get()]

            nodes.append({"id": node_id, "name": name,
                          "x": float(t[0]), "y": float(t[1]),
                          "heading": heading, "links": links})

        nodes.sort(key=lambda n: n["id"])
        return nodes

    def _set_status(self, text):
        if self._status:
            self._status.text = text
        print("[AMR Tools] " + text.replace("\n", " | "))