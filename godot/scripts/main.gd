extends Control
## Nexus-World Godot UI — "AI Virtual Lab" (v3.3).
##
## Layout (Main.tscn): top status bar, left docked panels (environment,
## world generation, Nexus tools, prototypes, editor objects, tech
## components, blueprints, simulation, scene files), a centre
## SubViewportContainer stage (procedural sky, infinite grid floor,
## orbit camera rig, the bridge-exported nexus world GLB, and the
## editor objects), and a right dock (hierarchy tree + Inspector /
## Nexus tabs).
##
## Engine side: python/godot_bridge.py over localhost TCP (JSON
## lines). The bridge also carries the AI blueprint channel:
## ai_push -> poll_ai (this UI builds) -> ai_result.
##
## Editor model: every object is an EditorObject node under
## EditorRoot. All mutations go through UndoRedo (create/delete/
## duplicate/transform/material/params/AI batches). SIMULATE wraps
## objects in RigidBody3Ds via SimHarness; edits lock while active.
## Scene state round-trips through the validated nexus_scene JSON
## schema (SceneSerializer).
##
## Controls: WASD + Space move the nexus agent · middle/right-drag
## orbit (Shift = pan) · wheel zoom · click select · drag move ·
## F focus · Ctrl+D duplicate · Del delete · Ctrl+Z / Ctrl+Y undo/redo.

const HOST := "127.0.0.1"
const PORT := 31337

const TOOL_NONE := 0
const TOOL_GRAB_DROP := 1
const TOOL_SPAWN_BLOCK := 2
const TOOL_SCULPT_VOXEL := 3
const TOOL_WELD_MERGE := 4
const TOOL_WIRE_SIGNAL := 5
const TOOL_REPAIR_STRESS := 6
const TOOL_ROTATE := 7
const TOOL_BLAST := 8
const TOOL_ROPE := 9
const TOOL_COLLECT := 10
const TOOL_PLACE_INVENTORY := 11
const TOOL_SPAWN_CREATURE := 12
const TOOL_IGNITE := 13

const MATERIAL_NAMES := [
	"Empty", "Stone", "Wood", "Metal", "Wire", "Sensor", "Actuator",
	"Door", "Hazard", "Water", "Fire", "Leaf", "Snow",
]
const WEATHER_NAMES := ["Clear", "Rain", "Storm", "Snow"]
const MESH_KINDS := ["box", "sphere", "cylinder", "capsule", "torus"]
const TECH_IDS := ["thruster", "hinge_actuator", "proximity_sensor",
		"force_field_emitter", "energy_conduit", "logic_gate",
		"pid_stabilizer"]
const TECH_LABELS := ["Thruster", "Hinge actuator", "Proximity sensor",
		"Force field emitter", "Energy conduit", "Logic gate",
		"PID stabilizer"]
const HYPER_PRESETS := ["tesseract", "5-cell", "16-cell", "hypersphere"]

# ------------------------------------------------------------- bridge state
var tcp := StreamPeerTCP.new()
var recv_buffer := ""
var next_id := 1
var connected := false
var proto_list_sent := false
var last_status: Dictionary = {}
var last_revision := -1
var queued_tool: Dictionary = {}
var agent_pos := Vector3.ZERO
var has_agent := false
var bridge_gravity := 9.81
var _poll_tick := 0

# ---------------------------------------------------------------- stage refs
@onready var top_bar: HBoxContainer = %TopBar
@onready var left_box: VBoxContainer = %LeftBox
@onready var nexus_box: VBoxContainer = %NexusBox
@onready var inspector_box: VBoxContainer = %InspectorBox
@onready var hierarchy_tree: Tree = %HierarchyTree
@onready var stage_container: SubViewportContainer = %StageContainer
@onready var stage_viewport: SubViewport = %StageViewport

var stage_root: Node3D = null
var editor_root: Node3D = null
var world_root: Node3D = null
var rig: CameraRig = null
var harness: SimHarness = null
var _staging: Node3D = null
var sel_box: MeshInstance3D = null
var _sel_overlay_mat: StandardMaterial3D = null
var _overlay_applied: Array = []

# ------------------------------------------------------------- editor state
var undo_redo: UndoRedo = null
var objects_by_id: Dictionary = {}
var object_order: Array = []
var selected_id := ""
var sel_comp_owner := ""
var sel_comp_idx := -1
var _uid_counter := 0
var _insp_building := false
var _syncing_tree := false

var snap_enabled := true
var snap_step := 0.25
var rot_snap_deg := 15.0

# coalesced undo for live inspector edits
var _pend_kind := ""
var _pend_id := ""
var _pend_idx := -1
var _pend_before = null
var _pend_timer: Timer = null

# viewport drag state
var _drag_candidate := ""
var _drag_active := false
var _drag_moved := false
var _drag_press_pos := Vector2.ZERO
var _drag_plane := Plane(Vector3.UP, 0.0)
var _drag_offset := Vector3.ZERO
var _drag_before := Transform3D.IDENTITY

# simulate state
var sim_mode := false
var sim_snapshot: Dictionary = {}
var _sim_auto_stop_s := 0.0
var _sim_label_accum := 0.0
var _batch_running := false

# --------------------------------------------------------------- UI control refs
var status_label: Label
var readout_label: Label
var perf_label: Label
var log_label: Label
var auto_box: CheckBox
var follow_box: CheckBox
var seed_spin: SpinBox
var weather_opt: OptionButton
var weather_int: HSlider
var gravity_slider: HSlider
var gravity_val: Label
var wind_slider: HSlider
var time_slider: HSlider
var terrain_seed_spin: SpinBox
var terrain_max_spin: SpinBox
var structures_seed_spin: SpinBox
var mat_opt: OptionButton
var off_x_spin: SpinBox
var off_y_spin: SpinBox
var off_z_spin: SpinBox
var blast_spin: SpinBox
var proto_opt: OptionButton
var proto_names: Array = []
var proto_name_edit: LineEdit
var minimap: Control
var slice_spin: SpinBox
# editor controls
var mesh_opt: OptionButton
var dim_opt: OptionButton
var size_x_spin: SpinBox
var size_y_spin: SpinBox
var size_z_spin: SpinBox
var prim_color: ColorPickerButton
var hyper_opt: OptionButton
var tech_opt: OptionButton
var snap_box: CheckBox
var snap_opt: OptionButton
var rot_snap_opt: OptionButton
var blueprint_edit: LineEdit
var enter_sim_btn: Button
var exit_sim_btn: Button
var sim_speed_slider: HSlider
var sim_speed_val: Label
var test_seconds_spin: SpinBox
var sim_metrics_label: Label
# file dialogs
var save_dialog: FileDialog
var load_dialog: FileDialog
var import_dialog: FileDialog
var export_dialog: FileDialog
var batch_dialog: FileDialog


func _ready() -> void:
	set_anchors_preset(Control.PRESET_FULL_RECT)
	undo_redo = UndoRedo.new()
	_build_stage()
	_build_top_bar()
	_build_left_panel(left_box)
	_build_nexus_panel(nexus_box)
	hierarchy_tree.item_selected.connect(_on_tree_selected)
	hierarchy_tree.item_activated.connect(_on_tree_activated)
	stage_container.gui_input.connect(_on_stage_gui_input)
	stage_container.resized.connect(_sync_stage_size)
	_pend_timer = Timer.new()
	_pend_timer.one_shot = true
	_pend_timer.wait_time = 0.9
	_pend_timer.timeout.connect(_flush_pending_undo)
	add_child(_pend_timer)
	_make_dialogs()
	var timer := Timer.new()
	timer.wait_time = 0.1
	timer.timeout.connect(_on_timer)
	add_child(timer)
	timer.start()
	_try_connect()
	call_deferred("_sync_stage_size")
	_reload_world_glb()
	_refresh_hierarchy()
	_refresh_inspector()


# ============================================================ stage building
func _build_stage() -> void:
	stage_root = Node3D.new()
	stage_root.name = "Stage"
	stage_viewport.add_child(stage_root)
	var we := WorldEnvironment.new()
	we.name = "WorldEnvironment"
	var env := Environment.new()
	var sky := Sky.new()
	var sm := ProceduralSkyMaterial.new()
	sm.sky_top_color = Color(0.25, 0.45, 0.75)
	sm.sky_horizon_color = Color(0.72, 0.8, 0.94)
	sm.ground_bottom_color = Color(0.08, 0.09, 0.13)
	sm.ground_horizon_color = Color(0.34, 0.41, 0.54)
	sky.sky_material = sm
	env.background_mode = Environment.BG_SKY
	env.sky = sky
	env.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	env.reflected_light_source = Environment.REFLECTION_SOURCE_SKY
	env.tonemap_mode = Environment.TONE_MAPPER_AGX
	we.environment = env
	stage_root.add_child(we)
	var light := DirectionalLight3D.new()
	light.name = "Sun"
	light.rotation_degrees = Vector3(-50, -30, 0)
	light.light_energy = 1.15
	light.shadow_enabled = true
	light.directional_shadow_max_distance = 250.0
	stage_root.add_child(light)
	var grid := MeshInstance3D.new()
	grid.name = "InfiniteGrid"
	var plane := PlaneMesh.new()
	plane.size = Vector2(600, 600)
	grid.mesh = plane
	var sh := load("res://shaders/infinite_grid.gdshader") as Shader
	if sh != null:
		var smat := ShaderMaterial.new()
		smat.shader = sh
		grid.material_override = smat
	else:
		var dm := StandardMaterial3D.new()
		dm.albedo_color = Color(0.09, 0.1, 0.14)
		grid.material_override = dm
	grid.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	stage_root.add_child(grid)
	rig = CameraRig.new()
	rig.name = "CameraRig"
	stage_root.add_child(rig)
	editor_root = Node3D.new()
	editor_root.name = "EditorRoot"
	stage_root.add_child(editor_root)
	world_root = Node3D.new()
	world_root.name = "WorldRoot"
	stage_root.add_child(world_root)
	_staging = Node3D.new()
	_staging.name = "Staging"
	add_child(_staging)
	sel_box = MeshInstance3D.new()
	sel_box.name = "SelectionBox"
	sel_box.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	var bm := StandardMaterial3D.new()
	bm.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	bm.albedo_color = Color(1.0, 0.85, 0.3)
	bm.no_depth_test = true
	sel_box.material_override = bm
	sel_box.visible = false
	stage_root.add_child(sel_box)
	harness = SimHarness.new()
	harness.name = "SimHarness"
	harness.floor_y = 1.0
	stage_root.add_child(harness)


func _sync_stage_size() -> void:
	if stage_container == null or stage_viewport == null:
		return
	var s := stage_container.size
	if s.x > 2.0 and s.y > 2.0:
		stage_viewport.size = Vector2i(int(s.x), int(s.y))


func _reload_world_glb() -> void:
	var path: String = ProjectSettings.globalize_path("res://world.glb")
	if not FileAccess.file_exists(path):
		return
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	if doc.append_from_file(path, state) != OK:
		push_warning("Nexus UI: failed to load " + path)
		return
	var inst: Node = doc.generate_scene(state)
	if inst == null:
		return
	for c in world_root.get_children():
		c.queue_free()
	world_root.add_child(inst)


func _process(delta: float) -> void:
	_pump()
	if follow_box != null and follow_box.button_pressed and has_agent:
		rig.set_target(agent_pos + Vector3(0, 1.2, 0))
	_update_selection_box()
	if sim_mode:
		_sim_label_accum += delta
		if _sim_label_accum > 0.25:
			_sim_label_accum = 0.0
			_update_sim_metrics_label()
		if _sim_auto_stop_s > 0.0 and harness.sim_time_s() >= _sim_auto_stop_s:
			_exit_sim(false)


func _update_selection_box() -> void:
	if sel_box == null:
		return
	if sim_mode or selected_id == "" or not objects_by_id.has(selected_id):
		sel_box.visible = false
		return
	var obj := objects_by_id[selected_id] as EditorObject
	if obj == null or not is_instance_valid(obj):
		sel_box.visible = false
		return
	var e: Vector3 = obj.pick_extents * 1.06
	var corners: Array = []
	for i in range(8):
		corners.append(Vector3(
				e.x if (i & 1) == 1 else -e.x,
				e.y if (i & 2) == 2 else -e.y,
				e.z if (i & 4) == 4 else -e.z))
	var gt := obj.global_transform
	var im := ImmediateMesh.new()
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	for i in range(8):
		for b in [1, 2, 4]:
			var j: int = i | b
			if j > i:
				im.surface_add_vertex(gt * (corners[i] as Vector3))
				im.surface_add_vertex(gt * (corners[j] as Vector3))
	im.surface_end()
	sel_box.mesh = im
	sel_box.visible = true


# ================================================================ bridge client
func _try_connect() -> void:
	if tcp.get_status() == StreamPeerTCP.STATUS_CONNECTED:
		connected = true
		return
	if tcp.connect_to_host(HOST, PORT) == OK:
		connected = true
		proto_list_sent = false
		if status_label != null:
			status_label.text = "Bridge connected — requesting Trunk status…"
	else:
		connected = false
		if status_label != null:
			status_label.text = ("Bridge offline. Start it with:\n"
				+ "python3 python/godot_bridge.py")


func _send(obj: Dictionary) -> bool:
	if not connected:
		return false
	obj["id"] = next_id
	next_id += 1
	var line: String = JSON.stringify(obj) + "\n"
	return tcp.put_data(line.to_utf8_buffer()) == OK


func _pump() -> void:
	if not connected:
		return
	tcp.poll()
	if tcp.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		connected = false
		proto_list_sent = false
		if status_label != null:
			status_label.text = "Bridge disconnected. Restart: " + "python3 python/godot_bridge.py"
		return
	var avail: int = tcp.get_available_bytes()
	if avail <= 0:
		return
	var res: Array = tcp.get_data(avail)
	if res[0] != OK:
		return
	recv_buffer += (res[1] as PackedByteArray).get_string_from_utf8()
	while "\n" in recv_buffer:
		var nl: int = recv_buffer.find("\n")
		var line: String = recv_buffer.substr(0, nl)
		recv_buffer = recv_buffer.substr(nl + 1)
		if line.strip_edges().is_empty():
			continue
		var parsed: Variant = JSON.parse_string(line)
		if typeof(parsed) == TYPE_DICTIONARY:
			_handle_response(parsed as Dictionary)


func _handle_response(d: Dictionary) -> void:
	if not bool(d.get("ok", false)):
		if status_label != null:
			status_label.text = "Bridge error: " + str(d.get("error", "?"))
		return
	last_status = d
	var cmd: String = str(d.get("cmd", ""))
	bridge_gravity = float(d.get("gravity", bridge_gravity))
	if cmd == "list_prototypes":
		_fill_prototypes(d)
	if cmd == "save_prototype" or cmd == "delete_prototype":
		_send({"cmd": "list_prototypes"})
	if cmd == "apply_prototype" or cmd == "save_prototype":
		_register_nexus_from_response(cmd, d)
	if cmd == "poll_ai":
		var q = d.get("queue", [])
		if q is Array:
			_handle_ai_queue(q as Array)
	var pr: Array = d.get("proprio", []) as Array
	if pr.size() >= 5:
		agent_pos = Vector3(float(pr[2]), float(pr[3]), float(pr[4]))
		has_agent = true
	var bits: String = str(d.get("occ_bits", ""))
	if bits.length() == 4096 and minimap != null:
		minimap.call("set_bits", bits, int(slice_spin.value) + 8)
	var rev: int = int(d.get("revision", 0))
	if rev != last_revision:
		last_revision = rev
		_reload_world_glb()
	_update_readouts(d)
	if not proto_list_sent and cmd != "list_prototypes":
		proto_list_sent = true
		_send({"cmd": "list_prototypes"})


func _fill_prototypes(d: Dictionary) -> void:
	if proto_opt == null:
		return
	proto_names.clear()
	proto_opt.clear()
	for n in (d.get("builtins", []) as Array):
		proto_opt.add_item("[template] " + str(n))
		proto_names.append(str(n))
	for n in (d.get("user", []) as Array):
		proto_opt.add_item("[saved] " + str(n))
		proto_names.append(str(n))


func _fv(arr: Array, i: int) -> float:
	if i < 0 or i >= arr.size():
		return 0.0
	return float(arr[i])


func _update_readouts(d: Dictionary) -> void:
	if status_label == null or readout_label == null:
		return
	var pr: Array = d.get("proprio", []) as Array
	var te: Array = d.get("telemetry", []) as Array
	var wname: String = "?"
	var wi: int = int(d.get("weather", 0))
	if wi >= 0 and wi < WEATHER_NAMES.size():
		wname = WEATHER_NAMES[wi]
	status_label.text = ("Tick %d   Hash %s   Revision %d"
			% [int(d.get("tick", 0)), str(d.get("hash", "?")),
				int(d.get("revision", 0))])
	var lines: Array = []
	lines.append("Agent %s  yaw %.2f" % [str(agent_pos), float(d.get("yaw", 0.0))])
	lines.append("Sun %.2f  Weather %s %.1f  Gravity %.1f  Substeps %d"
			% [_fv(pr, 24), wname, float(d.get("weather_intensity", 0.0)),
				float(d.get("gravity", 9.81)), int(d.get("substeps", 4))])
	lines.append("Damage %.1f  Energy left %.0f  Signal %.0f"
			% [_fv(pr, 23), _fv(pr, 12), _fv(pr, 14)])
	lines.append("Enclosure %.2f  PeakStress %.2f  Fractures %.0f  Lightning %.1f"
			% [_fv(te, 2), _fv(te, 1), _fv(te, 6), _fv(te, 15)])
	lines.append("Creatures %.0f  Burning %.0f" % [_fv(pr, 39), _fv(pr, 40)])
	var inv: Array = []
	for mi in range(1, 13):
		var c: float = _fv(pr, 24 + mi)
		if c > 0.0:
			inv.append("%s×%d" % [MATERIAL_NAMES[mi], int(c)])
	lines.append("Inventory: " + (", ".join(inv) if inv.size() > 0 else "empty"))
	readout_label.text = "\n".join(lines)
	var perf: Dictionary = d.get("perf", {}) as Dictionary
	if perf.size() > 0 and perf_label != null:
		perf_label.text = ("Perf — substeps %d · chunk lookups %d (hits %d) · "
				+ "raycasts %d · signal cells %d · stress supports %d"
				% [int(perf.get("substeps", 0)), int(perf.get("chunk_lookups", 0)),
					int(perf.get("chunk_cache_hits", 0)),
					int(perf.get("raycasts", 0)),
					int(perf.get("signal_cells", 0)),
					int(perf.get("stress_supports", 0))])


func _on_timer() -> void:
	if not connected:
		_try_connect()
		return
	_poll_tick += 1
	if _poll_tick % 5 == 0:
		_send({"cmd": "poll_ai"})
	var typing := _is_typing()
	var mv: Array = [0.0, 0.0, 0.0]
	var moving := false
	if not typing:
		if Input.is_physical_key_pressed(KEY_W):
			mv[0] += 1.0
			moving = true
		if Input.is_physical_key_pressed(KEY_S):
			mv[0] -= 1.0
			moving = true
		if Input.is_physical_key_pressed(KEY_D):
			mv[1] += 1.0
			moving = true
		if Input.is_physical_key_pressed(KEY_A):
			mv[1] -= 1.0
			moving = true
		if Input.is_physical_key_pressed(KEY_SPACE):
			mv[2] = 1.0
			moving = true
	var want_act: bool = auto_box.button_pressed or moving \
			or not queued_tool.is_empty()
	if want_act:
		var act: Dictionary = {"cmd": "act", "move": mv, "look": [0, 0],
				"tool_op": TOOL_NONE, "tool_param": [0, 0, 0, 0]}
		if not queued_tool.is_empty():
			for k in queued_tool.keys():
				act[k] = queued_tool[k]
			queued_tool = {}
		_send(act)
	else:
		_send({"cmd": "status"})


func _is_typing() -> bool:
	var owner: Control = get_viewport().gui_get_focus_owner()
	return owner is LineEdit or owner is TextEdit


# ============================================================ stage input
func _on_stage_gui_input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_WHEEL_UP and mb.pressed:
			rig.zoom_by(0.9)
		elif mb.button_index == MOUSE_BUTTON_WHEEL_DOWN and mb.pressed:
			rig.zoom_by(1.1)
		elif mb.button_index == MOUSE_BUTTON_LEFT:
			if mb.pressed:
				stage_container.grab_focus()
				_on_stage_left_press(mb.position)
			else:
				_on_stage_left_release()
	elif event is InputEventMouseMotion:
		var mm := event as InputEventMouseMotion
		var lmb := Input.is_mouse_button_pressed(MOUSE_BUTTON_LEFT)
		var mmb := Input.is_mouse_button_pressed(MOUSE_BUTTON_MIDDLE)
		var rmb := Input.is_mouse_button_pressed(MOUSE_BUTTON_RIGHT)
		if mmb or rmb:
			if Input.is_physical_key_pressed(KEY_SHIFT):
				rig.pan_pixels(mm.relative)
				if follow_box != null:
					follow_box.button_pressed = false
			else:
				rig.orbit(mm.relative.x * 0.005, mm.relative.y * 0.005)
		elif lmb and _drag_candidate != "":
			_on_stage_drag_motion(mm.position)


func _stage_ray(screen_pos: Vector2) -> Dictionary:
	var cam: Camera3D = rig.get_camera() if rig != null else null
	if cam == null:
		return {}
	return {
		"origin": cam.project_ray_origin(screen_pos),
		"dir": cam.project_ray_normal(screen_pos),
	}


func _on_stage_left_press(pos: Vector2) -> void:
	_drag_candidate = ""
	_drag_active = false
	_drag_moved = false
	if sim_mode:
		return
	var picked := _pick_at(pos)
	if picked == "":
		_select_object("")
		return
	_select_object(picked)
	var obj := objects_by_id[picked] as EditorObject
	if obj == null:
		return
	_drag_candidate = picked
	_drag_press_pos = pos
	_drag_before = obj.transform
	_drag_plane = Plane(Vector3.UP, obj.global_position.y)
	var ray := _stage_ray(pos)
	if ray.size() == 2:
		var hit = _drag_plane.intersects_ray(ray["origin"] as Vector3,
				ray["dir"] as Vector3)
		if hit != null:
			_drag_offset = (hit as Vector3) - obj.global_position
		else:
			_drag_offset = Vector3.ZERO


func _on_stage_drag_motion(pos: Vector2) -> void:
	if _drag_active:
		pass
	elif pos.distance_to(_drag_press_pos) > 6.0:
		_drag_active = true
		_drag_moved = true
	if not _drag_active:
		return
	if not objects_by_id.has(_drag_candidate):
		return
	var obj := objects_by_id[_drag_candidate] as EditorObject
	if obj == null:
		return
	var ray := _stage_ray(pos)
	if ray.size() != 2:
		return
	var hit = _drag_plane.intersects_ray(ray["origin"] as Vector3,
			ray["dir"] as Vector3)
	if hit == null:
		return
	var np: Vector3 = (hit as Vector3) - _drag_offset
	np.y = obj.position.y
	if snap_enabled:
		np.x = snapf(np.x, snap_step)
		np.z = snapf(np.z, snap_step)
	obj.position = np


func _on_stage_left_release() -> void:
	if _drag_active and _drag_candidate != "" \
			and objects_by_id.has(_drag_candidate):
		var after := (objects_by_id[_drag_candidate] as EditorObject).transform
		undo_redo.create_action("Move object")
		undo_redo.add_do_method(self, "_apply_transform_id",
				_drag_candidate, after)
		undo_redo.add_undo_method(self, "_apply_transform_id",
				_drag_candidate, _drag_before)
		undo_redo.commit_action()
	_drag_candidate = ""
	_drag_active = false
	_drag_moved = false


func _ray_box(origin: Vector3, dir: Vector3, half: Vector3) -> float:
	var tmin := 0.0
	var tmax := 1e30
	for axis in range(3):
		var o := origin[axis]
		var d := dir[axis]
		var h := half[axis]
		if absf(d) < 1e-8:
			if o < -h or o > h:
				return -1.0
		else:
			var t1 := (-h - o) / d
			var t2 := (h - o) / d
			if t1 > t2:
				var tmp := t1
				t1 = t2
				t2 = tmp
			tmin = maxf(tmin, t1)
			tmax = minf(tmax, t2)
			if tmin > tmax:
				return -1.0
	return tmin


func _pick_at(screen_pos: Vector2) -> String:
	var cam: Camera3D = rig.get_camera() if rig != null else null
	if cam == null:
		return ""
	var o := cam.project_ray_origin(screen_pos)
	var d := cam.project_ray_normal(screen_pos)
	var best_id := ""
	var best_dist := 1e30
	for oid_v in object_order:
		var oid := str(oid_v)
		if not objects_by_id.has(oid):
			continue
		var obj := objects_by_id[oid] as EditorObject
		if obj == null or obj.mesh_kind == "nexus_prototype":
			continue
		var inv := obj.global_transform.affine_inverse()
		var lo: Vector3 = inv * o
		var ld: Vector3 = (inv.basis * d).normalized()
		var t := _ray_box(lo, ld, obj.pick_extents)
		if t >= 0.0:
			var dist := o.distance_to(o + d * t)
			if dist < best_dist:
				best_dist = dist
				best_id = oid
	return best_id


func _input(event: InputEvent) -> void:
	if not (event is InputEventKey):
		return
	var k := event as InputEventKey
	if not k.pressed or k.echo:
		return
	if _is_typing():
		return
	if k.keycode == KEY_F:
		_focus_selected_or_agent()
	elif k.keycode == KEY_DELETE:
		_delete_selected()
	elif k.keycode == KEY_D and k.ctrl_pressed:
		_duplicate_selected()
	elif k.keycode == KEY_Z and k.ctrl_pressed and not k.shift_pressed:
		if sim_mode:
			_set_log("Exit SIMULATE mode to undo.")
			return
		_flush_pending_undo()
		undo_redo.undo()
		_after_undo_redo()
	elif k.keycode == KEY_Y and k.ctrl_pressed:
		if sim_mode:
			_set_log("Exit SIMULATE mode to redo.")
			return
		_flush_pending_undo()
		undo_redo.redo()
		_after_undo_redo()
	elif k.keycode == KEY_Z and k.ctrl_pressed and k.shift_pressed:
		if sim_mode:
			_set_log("Exit SIMULATE mode to redo.")
			return
		_flush_pending_undo()
		undo_redo.redo()
		_after_undo_redo()
	elif k.keycode == KEY_ESCAPE and sim_mode:
		_exit_sim(false)


func _after_undo_redo() -> void:
	_refresh_hierarchy()
	_refresh_inspector()
	_apply_overlay()


func _focus_selected_or_agent() -> void:
	if follow_box != null:
		follow_box.button_pressed = false
	if selected_id != "" and objects_by_id.has(selected_id):
		var obj := objects_by_id[selected_id] as EditorObject
		if obj != null and is_instance_valid(obj):
			var r := maxf(obj.pick_extents.length(), 1.0)
			rig.focus_on(obj.global_position, r)
			return
	if has_agent:
		rig.focus_on(agent_pos + Vector3(0, 1.2, 0), 6.0)


# ============================================================ editor core
func _all_objects() -> Array:
	var out: Array = []
	for oid_v in object_order:
		var oid := str(oid_v)
		if objects_by_id.has(oid):
			var o = objects_by_id[oid]
			if is_instance_valid(o):
				out.append(o)
	return out


func _new_object_id() -> String:
	_uid_counter += 1
	return "obj_%d" % _uid_counter


func _uid_prefix() -> String:
	_uid_counter += 1
	return "u%d_" % _uid_counter


func _spawn_point() -> Vector3:
	var base := rig.current_target() if rig != null else Vector3.ZERO
	return Vector3(base.x, maxf(base.y + 1.2, 2.2), base.z)


func _register_object(obj: EditorObject, select_it: bool) -> void:
	if obj == null:
		return
	objects_by_id[obj.object_id] = obj
	if not object_order.has(obj.object_id):
		object_order.append(obj.object_id)
	_refresh_hierarchy()
	if select_it:
		_select_object(obj.object_id)


func _unregister_object(oid: String) -> void:
	objects_by_id.erase(oid)
	object_order.erase(oid)
	if selected_id == oid:
		selected_id = ""
		sel_comp_owner = ""
		sel_comp_idx = -1
		_clear_overlay()
	_refresh_hierarchy()
	_refresh_inspector()


func _insert_roots(roots: Array) -> void:
	for rv in roots:
		if not is_instance_valid(rv):
			continue
		var r := rv as EditorObject
		if r.get_parent() != null:
			r.get_parent().remove_child(r)
		editor_root.add_child(r)
		_register_object(r, false)


func _remove_roots(roots: Array) -> void:
	for rv in roots:
		if not is_instance_valid(rv):
			continue
		var r := rv as EditorObject
		_unregister_object(r.object_id)
		if r.get_parent() != null:
			r.get_parent().remove_child(r)
		_staging.add_child(r)


func _create_with_undo(roots: Array, label: String) -> void:
	undo_redo.create_action(label)
	undo_redo.add_do_method(self, "_insert_roots", roots)
	undo_redo.add_undo_method(self, "_remove_roots", roots)
	undo_redo.commit_action()


func _select_object(oid: String) -> void:
	_flush_pending_undo()
	selected_id = oid
	sel_comp_owner = ""
	sel_comp_idx = -1
	_apply_overlay()
	_sync_tree_selection()
	_refresh_inspector()


func _select_component(owner_id: String, idx: int) -> void:
	_flush_pending_undo()
	selected_id = owner_id
	sel_comp_owner = owner_id
	sel_comp_idx = idx
	_apply_overlay()
	_sync_tree_selection()
	_refresh_inspector()


func _clear_overlay() -> void:
	for mi_v in _overlay_applied:
		if is_instance_valid(mi_v):
			(mi_v as MeshInstance3D).material_overlay = null
	_overlay_applied.clear()


func _apply_overlay() -> void:
	_clear_overlay()
	if sim_mode or selected_id == "" or not objects_by_id.has(selected_id):
		return
	var obj := objects_by_id[selected_id] as EditorObject
	if obj == null or not is_instance_valid(obj):
		return
	if _sel_overlay_mat == null:
		_sel_overlay_mat = StandardMaterial3D.new()
		_sel_overlay_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		_sel_overlay_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		_sel_overlay_mat.albedo_color = Color(1.0, 0.85, 0.3, 0.20)
	for mi_v in obj.visual_instances():
		var mi := mi_v as MeshInstance3D
		if is_instance_valid(mi):
			mi.material_overlay = _sel_overlay_mat
			_overlay_applied.append(mi)


func _obj_by_id(oid: String) -> EditorObject:
	if not objects_by_id.has(oid):
		return null
	var o = objects_by_id[oid]
	if not is_instance_valid(o):
		return null
	return o as EditorObject


func _comp_by_index(owner_id: String, idx: int) -> TechComponent:
	var o := _obj_by_id(owner_id)
	if o == null or idx < 0:
		return null
	var comps := o.components()
	if idx >= comps.size():
		return null
	return comps[idx] as TechComponent


func _apply_transform_id(oid: String, t: Transform3D) -> void:
	var o := _obj_by_id(oid)
	if o != null:
		o.transform = t


func _apply_material_id(oid: String, d: Dictionary) -> void:
	var o := _obj_by_id(oid)
	if o == null:
		return
	var alb: Array = d.get("albedo", [0.8, 0.8, 0.85, 1.0]) as Array
	var col := Color(0.8, 0.8, 0.85, 1.0)
	if alb.size() >= 3:
		col = Color(float(alb[0]), float(alb[1]), float(alb[2]),
				float(alb[3]) if alb.size() >= 4 else 1.0)
	o.set_material_params(col, float(d.get("roughness", 0.6)),
			float(d.get("metallic", 0.0)))


func _apply_params_id(owner_id: String, idx: int, params: Dictionary) -> void:
	var c := _comp_by_index(owner_id, idx)
	if c != null:
		c.params = params.duplicate(true)
		c.build_gizmo()


func _apply_name_id(oid: String, nm: String) -> void:
	var o := _obj_by_id(oid)
	if o != null:
		o.display_name = nm
		_refresh_hierarchy()


func _apply_hyper_id(oid: String, d: Dictionary) -> void:
	var o := _obj_by_id(oid)
	if o != null and o.hyper != null:
		o.hyper.from_dict(d)


func _apply_physics_id(oid: String, d: Dictionary) -> void:
	var o := _obj_by_id(oid)
	if o == null:
		return
	o.phys_mass = float(d.get("mass", o.phys_mass))
	o.phys_friction = float(d.get("friction", o.phys_friction))
	o.phys_bounce = float(d.get("bounce", o.phys_bounce))
	o.phys_static = bool(d.get("static", o.phys_static))
	o.energy_max = float(d.get("energy_max", o.energy_max))
	o.energy_j = minf(o.energy_j, o.energy_max)


func _attach_component(owner_id: String, comp: TechComponent) -> void:
	var o := _obj_by_id(owner_id)
	if o == null or comp == null or not is_instance_valid(comp):
		return
	if comp.get_parent() != null:
		comp.get_parent().remove_child(comp)
	o.add_child(comp)
	comp.build_gizmo()
	EditorFactory.link_components(_all_objects())
	_refresh_hierarchy()


func _detach_component(owner_id: String, comp: TechComponent) -> void:
	var o := _obj_by_id(owner_id)
	if o == null or comp == null or not is_instance_valid(comp):
		return
	if comp.get_parent() == o:
		o.remove_child(comp)
	if sel_comp_owner == owner_id:
		var idx := o.components().find(comp)
		if idx == sel_comp_idx:
			sel_comp_owner = ""
			sel_comp_idx = -1
	_refresh_hierarchy()
	_refresh_inspector()


# ------------------------------------------------------------ coalesced undo
func _note_pending(kind: String, oid: String, idx: int, before) -> void:
	if _pend_kind == kind and _pend_id == oid and _pend_idx == idx:
		_pend_timer.start()
		return
	_flush_pending_undo()
	_pend_kind = kind
	_pend_id = oid
	_pend_idx = idx
	_pend_before = before
	_pend_timer.start()


func _current_pending_value(kind: String, oid: String, idx: int):
	match kind:
		"transform":
			var o := _obj_by_id(oid)
			return o.transform if o != null else Transform3D.IDENTITY
		"material":
			var o2 := _obj_by_id(oid)
			return o2.get_material_params() if o2 != null else {}
		"params":
			var c := _comp_by_index(oid, idx)
			return c.params.duplicate(true) if c != null else {}
		"name":
			var o3 := _obj_by_id(oid)
			return o3.display_name if o3 != null else ""
		"hyper":
			var o4 := _obj_by_id(oid)
			return o4.hyper.to_dict() if o4 != null and o4.hyper != null else {}
		"physics":
			var o5 := _obj_by_id(oid)
			if o5 == null:
				return {}
			return {"mass": o5.phys_mass, "friction": o5.phys_friction,
					"bounce": o5.phys_bounce, "static": o5.phys_static,
					"energy_max": o5.energy_max}
	return null


func _pending_equal(kind: String, a, b) -> bool:
	match kind:
		"transform":
			return (a as Transform3D).is_equal_approx(b as Transform3D)
		"name":
			return str(a) == str(b)
		_:
			return JSON.stringify(a) == JSON.stringify(b)


func _flush_pending_undo() -> void:
	if _pend_kind == "":
		return
	var kind := _pend_kind
	var oid := _pend_id
	var idx := _pend_idx
	var before = _pend_before
	_pend_kind = ""
	_pend_id = ""
	_pend_idx = -1
	_pend_before = null
	if _pend_timer != null:
		_pend_timer.stop()
	var after = _current_pending_value(kind, oid, idx)
	if after == null or _pending_equal(kind, before, after):
		return
	undo_redo.create_action("Edit %s" % kind)
	match kind:
		"transform":
			undo_redo.add_do_method(self, "_apply_transform_id", oid, after)
			undo_redo.add_undo_method(self, "_apply_transform_id", oid, before)
		"material":
			undo_redo.add_do_method(self, "_apply_material_id", oid, after)
			undo_redo.add_undo_method(self, "_apply_material_id", oid, before)
		"params":
			undo_redo.add_do_method(self, "_apply_params_id", oid, idx, after)
			undo_redo.add_undo_method(self, "_apply_params_id", oid, idx, before)
		"name":
			undo_redo.add_do_method(self, "_apply_name_id", oid, after)
			undo_redo.add_undo_method(self, "_apply_name_id", oid, before)
		"hyper":
			undo_redo.add_do_method(self, "_apply_hyper_id", oid, after)
			undo_redo.add_undo_method(self, "_apply_hyper_id", oid, before)
		"physics":
			undo_redo.add_do_method(self, "_apply_physics_id", oid, after)
			undo_redo.add_undo_method(self, "_apply_physics_id", oid, before)
	undo_redo.commit_action()


# ------------------------------------------------------------ hierarchy tree
func _refresh_hierarchy() -> void:
	if hierarchy_tree == null:
		return
	hierarchy_tree.clear()
	var root_item := hierarchy_tree.create_item(null)
	for oid_v in object_order:
		var oid := str(oid_v)
		var obj := _obj_by_id(oid)
		if obj == null:
			continue
		var it := hierarchy_tree.create_item(root_item)
		it.set_text(0, "%s  [%s]" % [obj.display_name, _kind_label(obj)])
		it.set_metadata(0, {"type": "object", "id": oid})
		var ci := 0
		for cv in obj.components():
			var comp := cv as TechComponent
			var cit := hierarchy_tree.create_item(it)
			cit.set_text(0, "[tech] %s" % comp.tech_id)
			cit.set_metadata(0, {"type": "comp", "owner": oid, "idx": ci})
			ci += 1
	_sync_tree_selection()


func _kind_label(obj: EditorObject) -> String:
	match obj.mesh_kind:
		"nexus_prototype":
			return "nexus:%s" % obj.prototype_name
		"hyper4d":
			return "4D %s" % (obj.hyper.preset if obj.hyper != null else "")
		"imported":
			return "glb"
		_:
			return "%s %dD" % [obj.mesh_kind, obj.dimension]


func _sync_tree_selection() -> void:
	if hierarchy_tree == null or _syncing_tree:
		return
	var target: TreeItem = null
	var root_item := hierarchy_tree.get_root()
	if root_item == null:
		return
	var stack: Array = []
	var c := root_item.get_first_child()
	while c != null:
		stack.append(c)
		c = c.get_next()
	while stack.size() > 0:
		var it: TreeItem = stack.pop_back() as TreeItem
		var m = it.get_metadata(0)
		if m is Dictionary:
			var md: Dictionary = m as Dictionary
			if sel_comp_owner != "" and str(md.get("type", "")) == "comp" \
					and str(md.get("owner", "")) == sel_comp_owner \
					and int(md.get("idx", -1)) == sel_comp_idx:
				target = it
				break
			if sel_comp_owner == "" and str(md.get("type", "")) == "object" \
					and str(md.get("id", "")) == selected_id:
				target = it
				break
		var ch := it.get_first_child()
		while ch != null:
			stack.append(ch)
			ch = ch.get_next()
	if target != null and target.has_method("select"):
		_syncing_tree = true
		target.select(0)
		_syncing_tree = false


func _on_tree_selected() -> void:
	if _syncing_tree:
		return
	var item := hierarchy_tree.get_selected_item()
	if item == null:
		return
	var m = item.get_metadata(0)
	if not (m is Dictionary):
		return
	var md: Dictionary = m as Dictionary
	if str(md.get("type", "")) == "comp":
		_select_component(str(md.get("owner", "")), int(md.get("idx", -1)))
	else:
		_select_object(str(md.get("id", "")))


func _on_tree_activated() -> void:
	_focus_selected_or_agent()


# ============================================================ inspector
func _clear_box(box: Container) -> void:
	for c in box.get_children():
		box.remove_child(c)
		c.queue_free()


func _refresh_inspector() -> void:
	if inspector_box == null:
		return
	_insp_building = true
	_clear_box(inspector_box)
	if sim_mode:
		_label(inspector_box, "SIMULATING — edits locked.", 14,
				Color(1.0, 0.8, 0.4))
		_label(inspector_box, "Watch the Simulation panel metrics, then " + "exit to edit. Esc also exits.", 12, Color(0.7, 0.75, 0.85))
	elif sel_comp_owner != "":
		var comp := _comp_by_index(sel_comp_owner, sel_comp_idx)
		if comp != null:
			_build_component_inspector(sel_comp_owner, sel_comp_idx, comp)
		else:
			_label(inspector_box, "Component unavailable.", 13,
					Color(0.7, 0.75, 0.85))
	elif selected_id != "":
		var obj := _obj_by_id(selected_id)
		if obj != null:
			_build_object_inspector(obj)
		else:
			_label(inspector_box, "Object unavailable.", 13,
					Color(0.7, 0.75, 0.85))
	else:
		_label(inspector_box, "Nothing selected.\n\nClick an object in the " + "stage or hierarchy, or add one from the Editor panel (left).", 13,
				Color(0.7, 0.75, 0.85))
	_insp_building = false


func _insp_spin(parent: Node, label_text: String, val: float, mn: float,
		mx: float, step: float, handler: Callable) -> SpinBox:
	var row := HBoxContainer.new()
	parent.add_child(row)
	var l := _label(row, label_text)
	l.custom_minimum_size = Vector2(86, 0)
	var s := SpinBox.new()
	s.min_value = mn
	s.max_value = mx
	s.step = step
	s.allow_lesser = true
	s.allow_greater = true
	s.value = val
	s.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(s)
	s.value_changed.connect(handler)
	return s


func _build_object_inspector(obj: EditorObject) -> void:
	var box := inspector_box
	var name_edit := LineEdit.new()
	name_edit.text = obj.display_name
	name_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	name_edit.text_submitted.connect(_on_insp_name_submit)
	box.add_child(name_edit)
	_label(box, "%s · %dD · id %s" % [_kind_label(obj), obj.dimension,
			obj.object_id], 12, Color(0.65, 0.72, 0.85))
	if obj.mesh_kind == "nexus_prototype":
		_label(box, ("Engine-bound prototype (%d voxels).\nTransforms are locked — manage it through the Prototypes panel; deleting clears its voxels from the Trunk." % obj.nexus_cells.size()), 12,
				Color(0.7, 0.75, 0.85))
		_button(box, "Delete (clear engine voxels)", _on_delete_selected)
		return
	_label(box, "Transform", 15, Color(1.0, 0.85, 0.4))
	var p := obj.position
	var r := obj.rotation
	var sc := obj.scale
	_insp_spin(box, "Pos X", p.x, -200, 200, 0.1,
			_on_insp_transform.bind(0))
	_insp_spin(box, "Pos Y", p.y, -50, 200, 0.1,
			_on_insp_transform.bind(1))
	_insp_spin(box, "Pos Z", p.z, -200, 200, 0.1,
			_on_insp_transform.bind(2))
	_insp_spin(box, "Rot X°", rad_to_deg(r.x), -180, 180, 1.0,
			_on_insp_transform.bind(3))
	_insp_spin(box, "Rot Y°", rad_to_deg(r.y), -180, 180, 1.0,
			_on_insp_transform.bind(4))
	_insp_spin(box, "Rot Z°", rad_to_deg(r.z), -180, 180, 1.0,
			_on_insp_transform.bind(5))
	_insp_spin(box, "Scale X", sc.x, 0.05, 10, 0.05,
			_on_insp_transform.bind(6))
	_insp_spin(box, "Scale Y", sc.y, 0.05, 10, 0.05,
			_on_insp_transform.bind(7))
	_insp_spin(box, "Scale Z", sc.z, 0.05, 10, 0.05,
			_on_insp_transform.bind(8))
	_label(box, "Material", 15, Color(1.0, 0.85, 0.4))
	var mp := obj.get_material_params()
	var alb: Array = mp.get("albedo", [0.8, 0.8, 0.85, 1.0]) as Array
	var mrow := HBoxContainer.new()
	box.add_child(mrow)
	_label(mrow, "Albedo")
	var picker := ColorPickerButton.new()
	if alb.size() >= 3:
		picker.color = Color(float(alb[0]), float(alb[1]), float(alb[2]),
				float(alb[3]) if alb.size() >= 4 else 1.0)
	picker.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	picker.color_changed.connect(_on_insp_material_color)
	mrow.add_child(picker)
	_insp_spin(box, "Roughness", float(mp.get("roughness", 0.6)), 0, 1, 0.05,
			_on_insp_rough)
	_insp_spin(box, "Metallic", float(mp.get("metallic", 0.0)), 0, 1, 0.05,
			_on_insp_metal)
	if obj.hyper != null:
		_build_hyper_inspector(obj)
	_label(box, "Physics / Energy", 15, Color(1.0, 0.85, 0.4))
	_insp_spin(box, "Mass (kg)", obj.phys_mass, 0.01, 1000, 0.1,
			_on_insp_mass)
	_insp_spin(box, "Friction", obj.phys_friction, 0, 2, 0.05,
			_on_insp_friction)
	_insp_spin(box, "Bounce", obj.phys_bounce, 0, 1, 0.05,
			_on_insp_bounce)
	var srow := HBoxContainer.new()
	box.add_child(srow)
	_label(srow, "Static (anchored)")
	var stat_box := CheckBox.new()
	stat_box.button_pressed = obj.phys_static
	stat_box.toggled.connect(_on_insp_static)
	srow.add_child(stat_box)
	_insp_spin(box, "Energy max (J)", obj.energy_max, 0, 100000, 50,
			_on_insp_energy_max)
	_label(box, "Energy %.0f / %.0f J · used this run %.0f J"
			% [obj.energy_j, obj.energy_max, obj.energy_used], 12,
			Color(0.75, 0.85, 0.9))
	var brow := HBoxContainer.new()
	brow.add_theme_constant_override("separation", 6)
	box.add_child(brow)
	_button(brow, "Duplicate", _on_duplicate_pressed)
	_button(brow, "Delete", _on_delete_selected)
	_button(brow, "Focus (F)", _on_focus_pressed)


func _build_hyper_inspector(obj: EditorObject) -> void:
	var box := inspector_box
	var h := obj.hyper
	_label(box, "4D Hyper-Object", 15, Color(1.0, 0.85, 0.4))
	var prow := HBoxContainer.new()
	box.add_child(prow)
	_label(prow, "Preset")
	var popt := OptionButton.new()
	for i in range(HYPER_PRESETS.size()):
		popt.add_item(HYPER_PRESETS[i], i)
	popt.selected = maxi(HYPER_PRESETS.find(h.preset), 0)
	popt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	popt.item_selected.connect(_on_insp_hyper_preset)
	prow.add_child(popt)
	_insp_spin(box, "W slice", h.w_slice, -2.0, 2.0, 0.05, _on_insp_wslice)
	_insp_spin(box, "Proj. distance", h.proj_dist, 0.8, 6.0, 0.1,
			_on_insp_projdist)
	_insp_spin(box, "Spin XW", float(h.speeds.get("xw", 0.0)), -3, 3, 0.05,
			_on_insp_hspeed.bind("xw"))
	_insp_spin(box, "Spin YW", float(h.speeds.get("yw", 0.0)), -3, 3, 0.05,
			_on_insp_hspeed.bind("yw"))
	_insp_spin(box, "Spin ZW", float(h.speeds.get("zw", 0.0)), -3, 3, 0.05,
			_on_insp_hspeed.bind("zw"))
	_insp_spin(box, "Spin XY", float(h.speeds.get("xy", 0.0)), -3, 3, 0.05,
			_on_insp_hspeed.bind("xy"))
	_insp_spin(box, "Spin XZ", float(h.speeds.get("xz", 0.0)), -3, 3, 0.05,
			_on_insp_hspeed.bind("xz"))
	_insp_spin(box, "Spin YZ", float(h.speeds.get("yz", 0.0)), -3, 3, 0.05,
			_on_insp_hspeed.bind("yz"))
	var trow := HBoxContainer.new()
	box.add_child(trow)
	_label(trow, "Auto-spin")
	var spin_box := CheckBox.new()
	spin_box.button_pressed = h.spin_enabled
	spin_box.toggled.connect(_on_insp_hspin_toggle)
	trow.add_child(spin_box)


func _build_component_inspector(owner_id: String, idx: int,
		comp: TechComponent) -> void:
	var box := inspector_box
	var owner := _obj_by_id(owner_id)
	_label(box, "Tech: %s" % comp.tech_id, 16, Color(1.0, 0.85, 0.4))
	if owner != null:
		_label(box, "on %s · output %.2f" % [owner.display_name,
				comp.output], 12, Color(0.65, 0.72, 0.85))
	for dv in comp.param_defs():
		var d: Dictionary = dv as Dictionary
		var pname := str(d.get("name", ""))
		var ptype := str(d.get("type", "float"))
		var plabel := str(d.get("label", pname))
		match ptype:
			"float":
				_insp_spin(box, plabel,
						float(comp.params.get(pname, d.get("default", 0.0))),
						float(d.get("min", 0.0)), float(d.get("max", 1.0)),
						float(d.get("step", 0.1)),
						_on_comp_param_float.bind(pname))
			"bool":
				var brow := HBoxContainer.new()
				box.add_child(brow)
				_label(brow, plabel)
				var cb := CheckBox.new()
				cb.button_pressed = bool(comp.params.get(pname, false))
				cb.toggled.connect(_on_comp_param_bool.bind(pname))
				brow.add_child(cb)
			"enum":
				var erow := HBoxContainer.new()
				box.add_child(erow)
				_label(erow, plabel)
				var eopt := OptionButton.new()
				var opts: Array = d.get("options", []) as Array
				for i in range(opts.size()):
					eopt.add_item(str(opts[i]), i)
				eopt.selected = maxi(opts.find(str(comp.params.get(pname,
						d.get("default", "")))), 0)
				eopt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
				eopt.item_selected.connect(_on_comp_param_enum.bind(pname))
				erow.add_child(eopt)
			"vec3":
				var v := comp.getv3(pname, Vector3.ZERO)
				_insp_spin(box, plabel + " X", v.x,
						float(d.get("min", -1.0)), float(d.get("max", 1.0)),
						float(d.get("step", 0.1)),
						_on_comp_param_vec3.bind(pname, 0))
				_insp_spin(box, plabel + " Y", v.y,
						float(d.get("min", -1.0)), float(d.get("max", 1.0)),
						float(d.get("step", 0.1)),
						_on_comp_param_vec3.bind(pname, 1))
				_insp_spin(box, plabel + " Z", v.z,
						float(d.get("min", -1.0)), float(d.get("max", 1.0)),
						float(d.get("step", 0.1)),
						_on_comp_param_vec3.bind(pname, 2))
			"string":
				var srow := HBoxContainer.new()
				box.add_child(srow)
				_label(srow, plabel)
				var le := LineEdit.new()
				le.text = str(comp.params.get(pname, ""))
				le.placeholder_text = "object name"
				le.size_flags_horizontal = Control.SIZE_EXPAND_FILL
				le.text_submitted.connect(_on_comp_param_string.bind(pname))
				srow.add_child(le)
	var links: Array = []
	if comp.linked_pid != null:
		links.append("PID-linked")
	if comp.gate_component != null:
		links.append("logic-gated")
	if comp.linked_a != null:
		links.append("input A ← sensor")
	if comp.linked_object != null:
		links.append("conduit ← %s" % comp.linked_object.display_name)
	if links.size() > 0:
		_label(box, "Wiring: " + ", ".join(links), 12, Color(0.6, 0.9, 0.75))
	_button(box, "Delete Component", _on_delete_component_pressed)


# ------------------------------------------------------------ inspector handlers
func _snap(v: float) -> float:
	if snap_enabled:
		return snapf(v, snap_step)
	return v


func _snap_rot(v_deg: float) -> float:
	if snap_enabled and rot_snap_deg > 0.0:
		return wrapf(snapf(v_deg, rot_snap_deg), -180.0, 180.0)
	return v_deg


func _sel_obj() -> EditorObject:
	return _obj_by_id(selected_id) if selected_id != "" else null


func _on_insp_transform(v: float, idx: int) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := obj.transform
	match idx:
		0:
			var p := obj.position
			p.x = _snap(v)
			obj.position = p
		1:
			var p := obj.position
			p.y = _snap(v)
			obj.position = p
		2:
			var p := obj.position
			p.z = _snap(v)
			obj.position = p
		3:
			var r := obj.rotation
			r.x = deg_to_rad(_snap_rot(v))
			obj.rotation = r
		4:
			var r := obj.rotation
			r.y = deg_to_rad(_snap_rot(v))
			obj.rotation = r
		5:
			var r := obj.rotation
			r.z = deg_to_rad(_snap_rot(v))
			obj.rotation = r
		6:
			var s := obj.scale
			s.x = maxf(v, 0.01)
			obj.scale = s
		7:
			var s := obj.scale
			s.y = maxf(v, 0.01)
			obj.scale = s
		8:
			var s := obj.scale
			s.z = maxf(v, 0.01)
			obj.scale = s
	_note_pending("transform", obj.object_id, -1, before)


func _on_insp_material_color(c: Color) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := obj.get_material_params()
	_apply_material_id(obj.object_id, {
		"albedo": [c.r, c.g, c.b, c.a],
		"roughness": float(before.get("roughness", 0.6)),
		"metallic": float(before.get("metallic", 0.0)),
	})
	_note_pending("material", obj.object_id, -1, before)


func _on_insp_rough(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := obj.get_material_params()
	_apply_material_id(obj.object_id, {
		"albedo": before.get("albedo", [0.8, 0.8, 0.85, 1.0]),
		"roughness": v,
		"metallic": float(before.get("metallic", 0.0)),
	})
	_note_pending("material", obj.object_id, -1, before)


func _on_insp_metal(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := obj.get_material_params()
	_apply_material_id(obj.object_id, {
		"albedo": before.get("albedo", [0.8, 0.8, 0.85, 1.0]),
		"roughness": float(before.get("roughness", 0.6)),
		"metallic": v,
	})
	_note_pending("material", obj.object_id, -1, before)


func _physics_dict(obj: EditorObject) -> Dictionary:
	return {"mass": obj.phys_mass, "friction": obj.phys_friction,
			"bounce": obj.phys_bounce, "static": obj.phys_static,
			"energy_max": obj.energy_max}


func _on_insp_mass(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := _physics_dict(obj)
	obj.phys_mass = maxf(v, 0.01)
	_note_pending("physics", obj.object_id, -1, before)


func _on_insp_friction(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := _physics_dict(obj)
	obj.phys_friction = v
	_note_pending("physics", obj.object_id, -1, before)


func _on_insp_bounce(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := _physics_dict(obj)
	obj.phys_bounce = v
	_note_pending("physics", obj.object_id, -1, before)


func _on_insp_static(on: bool) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := _physics_dict(obj)
	obj.phys_static = on
	_note_pending("physics", obj.object_id, -1, before)


func _on_insp_energy_max(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null:
		return
	var before := _physics_dict(obj)
	obj.energy_max = maxf(v, 0.0)
	obj.energy_j = minf(obj.energy_j, obj.energy_max)
	_note_pending("physics", obj.object_id, -1, before)


func _on_insp_name_submit(text: String) -> void:
	var obj := _sel_obj()
	if obj == null:
		return
	var nm := text.strip_edges()
	if nm.is_empty() or nm == obj.display_name:
		return
	_flush_pending_undo()
	undo_redo.create_action("Rename object")
	undo_redo.add_do_method(self, "_apply_name_id", obj.object_id, nm)
	undo_redo.add_undo_method(self, "_apply_name_id", obj.object_id,
			obj.display_name)
	undo_redo.commit_action()
	_refresh_hierarchy()


func _on_insp_hyper_preset(idx: int) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null or obj.hyper == null:
		return
	var before := obj.hyper.to_dict()
	obj.hyper.load_preset(HYPER_PRESETS[idx])
	_note_pending("hyper", obj.object_id, -1, before)


func _on_insp_wslice(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null or obj.hyper == null:
		return
	var before := obj.hyper.to_dict()
	obj.hyper.w_slice = v
	obj.hyper.rebuild()
	_note_pending("hyper", obj.object_id, -1, before)


func _on_insp_projdist(v: float) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null or obj.hyper == null:
		return
	var before := obj.hyper.to_dict()
	obj.hyper.proj_dist = v
	obj.hyper.rebuild()
	_note_pending("hyper", obj.object_id, -1, before)


func _on_insp_hspeed(v: float, axis: String) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null or obj.hyper == null:
		return
	var before := obj.hyper.to_dict()
	obj.hyper.speeds[axis] = v
	_note_pending("hyper", obj.object_id, -1, before)


func _on_insp_hspin_toggle(on: bool) -> void:
	if _insp_building:
		return
	var obj := _sel_obj()
	if obj == null or obj.hyper == null:
		return
	var before := obj.hyper.to_dict()
	obj.hyper.spin_enabled = on
	_note_pending("hyper", obj.object_id, -1, before)


func _sel_comp() -> TechComponent:
	if sel_comp_owner == "":
		return null
	return _comp_by_index(sel_comp_owner, sel_comp_idx)


func _on_comp_param_float(v: float, pname: String) -> void:
	if _insp_building:
		return
	var comp := _sel_comp()
	if comp == null:
		return
	var before: Dictionary = comp.params.duplicate(true)
	comp.params[pname] = v
	comp.build_gizmo()
	_note_pending("params", sel_comp_owner, sel_comp_idx, before)


func _on_comp_param_bool(on: bool, pname: String) -> void:
	if _insp_building:
		return
	var comp := _sel_comp()
	if comp == null:
		return
	var before: Dictionary = comp.params.duplicate(true)
	comp.params[pname] = on
	if pname == "link_pid" and on:
		_relink_all()
	if pname == "gate_linked" and on:
		_relink_all()
	_note_pending("params", sel_comp_owner, sel_comp_idx, before)


func _on_comp_param_enum(idx: int, pname: String) -> void:
	if _insp_building:
		return
	var comp := _sel_comp()
	if comp == null:
		return
	var opts: Array = []
	for dv in comp.param_defs():
		var d: Dictionary = dv as Dictionary
		if str(d.get("name", "")) == pname:
			opts = d.get("options", []) as Array
			break
	if idx < 0 or idx >= opts.size():
		return
	var before: Dictionary = comp.params.duplicate(true)
	comp.params[pname] = str(opts[idx])
	_note_pending("params", sel_comp_owner, sel_comp_idx, before)


func _on_comp_param_vec3(v: float, pname: String, axis: int) -> void:
	if _insp_building:
		return
	var comp := _sel_comp()
	if comp == null:
		return
	var before: Dictionary = comp.params.duplicate(true)
	var cur := comp.getv3(pname, Vector3.ZERO)
	var arr := [cur.x, cur.y, cur.z]
	arr[axis] = v
	comp.params[pname] = arr
	comp.build_gizmo()
	_note_pending("params", sel_comp_owner, sel_comp_idx, before)


func _on_comp_param_string(text: String, pname: String) -> void:
	var comp := _sel_comp()
	if comp == null:
		return
	var before: Dictionary = comp.params.duplicate(true)
	comp.params[pname] = text.strip_edges()
	_relink_all()
	_note_pending("params", sel_comp_owner, sel_comp_idx, before)
	_refresh_inspector()


func _relink_all() -> void:
	EditorFactory.link_components(_all_objects())


# ============================================================ object operations
func _guard_edit() -> bool:
	if sim_mode:
		_set_log("Exit SIMULATE mode to edit.")
		return true
	return false


func _on_add_primitive_pressed() -> void:
	if _guard_edit():
		return
	_flush_pending_undo()
	var kind := MESH_KINDS[clampi(mesh_opt.selected, 0, MESH_KINDS.size() - 1)]
	var dim_mode := dim_opt.selected
	var dimension := 3 if dim_mode == 0 else 2
	var workplane := "XY" if dim_mode == 2 else "XZ"
	var pos := _spawn_point()
	var c := prim_color.color
	var obj := EditorFactory.create_primitive(_staging, {
		"id": _new_object_id(),
		"name": "%s %d" % [kind.capitalize(), object_order.size() + 1],
		"dimension": dimension,
		"kind": kind,
		"workplane": workplane,
		"size": _primitive_size(kind, dim_mode),
		"transform": {"pos": [pos.x, pos.y, pos.z],
				"rot_deg": [0, 0, 0], "scale": [1, 1, 1]},
		"material": {"albedo": [c.r, c.g, c.b, 1.0], "roughness": 0.5,
				"metallic": 0.1},
		"physics": {"mass": 1.0, "friction": 0.6, "bounce": 0.05},
		"components": [],
	})
	_create_with_undo([obj], "Add " + kind)
	_select_object(obj.object_id)
	_set_log("Added %s '%s' (%dD)." % [kind, obj.display_name, dimension])


func _primitive_size(kind: String, dim_mode: int) -> Dictionary:
	var sx := size_x_spin.value
	var sy := size_y_spin.value
	var sz := size_z_spin.value
	if dim_mode == 1:
		return {"size": [sx, 0.08, sz]}
	if dim_mode == 2:
		return {"size": [sx, sy, 0.08]}
	match kind:
		"sphere":
			return {"radius": sx}
		"cylinder":
			return {"top_radius": sx, "bottom_radius": sx, "height": sy}
		"capsule":
			return {"radius": sx, "height": sy}
		"torus":
			return {"inner_radius": sx, "outer_radius": sy}
		_:
			return {"size": [sx, sy, sz]}


func _on_add_hyper_pressed() -> void:
	if _guard_edit():
		return
	_flush_pending_undo()
	var preset := HYPER_PRESETS[clampi(hyper_opt.selected, 0,
			HYPER_PRESETS.size() - 1)]
	var pos := _spawn_point()
	var obj := EditorFactory.create_hyper(_staging, {
		"id": _new_object_id(),
		"name": "Hyper " + preset,
		"dimension": 4,
		"kind": "hyper4d",
		"size": {"radius": 1.0},
		"hyper": {"preset": preset},
		"transform": {"pos": [pos.x, pos.y, pos.z],
				"rot_deg": [0, 0, 0], "scale": [1, 1, 1]},
		"material": {"albedo": [0.45, 0.9, 1.0, 1.0], "roughness": 0.5,
				"metallic": 0.0},
		"physics": {"mass": 2.0, "friction": 0.4, "bounce": 0.2},
		"components": [],
	})
	_create_with_undo([obj], "Add 4D " + preset)
	_select_object(obj.object_id)
	_set_log("Added 4D %s — select it to tune W slice and rotations."
			% preset)


func _on_attach_component_pressed() -> void:
	if _guard_edit():
		return
	var obj := _sel_obj()
	if obj == null:
		_set_log("Select an object first, then attach a tech component.")
		return
	_flush_pending_undo()
	var tech := TECH_IDS[clampi(tech_opt.selected, 0, TECH_IDS.size() - 1)]
	var comp := EditorFactory.make_component(tech, {})
	if comp == null:
		_set_log("Unknown tech '%s'." % tech)
		return
	comp.position = Vector3(0, obj.pick_extents.y + 0.28, 0)
	undo_redo.create_action("Attach " + tech)
	undo_redo.add_do_method(self, "_attach_component", obj.object_id, comp)
	undo_redo.add_undo_method(self, "_detach_component", obj.object_id, comp)
	undo_redo.commit_action()
	_select_component(obj.object_id, obj.components().size() - 1)
	_set_log("Attached %s to '%s'." % [tech, obj.display_name])


func _on_duplicate_pressed() -> void:
	_duplicate_selected()


func _duplicate_selected() -> void:
	if _guard_edit():
		return
	var src_id := sel_comp_owner if sel_comp_owner != "" else selected_id
	var src := _obj_by_id(src_id)
	if src == null:
		_set_log("Nothing to duplicate.")
		return
	if src.mesh_kind == "nexus_prototype":
		_set_log("Engine prototypes can't be duplicated — stamp again " + "from the Prototypes panel.")
		return
	_flush_pending_undo()
	var d := src.to_dict()
	d["id"] = _new_object_id()
	d["name"] = src.display_name + " copy"
	var t: Dictionary = d["transform"] as Dictionary
	var pp: Array = (t.get("pos", [0, 0, 0]) as Array).duplicate()
	pp[0] = float(pp[0]) + 0.8
	pp[1] = float(pp[1]) + 0.4
	t["pos"] = pp
	d["transform"] = t
	var obj := EditorFactory.create_from_dict(_staging, d)
	EditorFactory.link_components(_all_objects() + [obj])
	_create_with_undo([obj], "Duplicate " + src.display_name)
	_select_object(obj.object_id)


func _on_delete_selected() -> void:
	_delete_selected()


func _delete_selected() -> void:
	if _guard_edit():
		return
	if sel_comp_owner != "":
		_delete_component(sel_comp_owner, sel_comp_idx)
		return
	if selected_id == "":
		_set_log("Nothing selected to delete.")
		return
	_delete_object_by_id(selected_id)


func _delete_object_by_id(oid: String) -> void:
	var obj := _obj_by_id(oid)
	if obj == null:
		return
	if obj.mesh_kind == "nexus_prototype":
		_clear_nexus_cells(obj)
		_remove_roots([obj])
		_set_log("Nexus prototype '%s' removed; engine voxels cleared."
				% obj.display_name)
		return
	undo_redo.create_action("Delete " + obj.display_name)
	undo_redo.add_do_method(self, "_remove_roots", [obj])
	undo_redo.add_undo_method(self, "_insert_roots", [obj])
	undo_redo.commit_action()


func _delete_component(owner_id: String, idx: int) -> void:
	var comp := _comp_by_index(owner_id, idx)
	if comp == null:
		return
	_flush_pending_undo()
	undo_redo.create_action("Remove " + comp.tech_id)
	undo_redo.add_do_method(self, "_detach_component", owner_id, comp)
	undo_redo.add_undo_method(self, "_attach_component", owner_id, comp)
	undo_redo.commit_action()
	sel_comp_owner = ""
	sel_comp_idx = -1
	_refresh_inspector()


func _on_delete_component_pressed() -> void:
	if sel_comp_owner != "":
		_delete_component(sel_comp_owner, sel_comp_idx)


func _on_focus_pressed() -> void:
	_focus_selected_or_agent()


func _clear_nexus_cells(obj: EditorObject) -> void:
	var origin := obj.position
	for cv in obj.nexus_cells:
		var cell: Array = cv as Array
		if cell.size() < 4:
			continue
		_send({"cmd": "act", "tool_op": TOOL_SCULPT_VOXEL,
				"tool_param": [int(origin.x) + int(cell[0]),
						int(origin.y) + int(cell[1]),
						int(origin.z) + int(cell[2]), 0]})


func _register_nexus_from_response(cmd: String, d: Dictionary) -> void:
	var cells = d.get("proto_cells", null)
	var origin = d.get("proto_origin", null)
	if not (cells is Array) or not (origin is Array) or (cells as Array).is_empty():
		return
	var pname := str(d.get("prototype", ""))
	if pname.is_empty():
		return
	var oa: Array = origin as Array
	if oa.size() < 3:
		return
	var pos := Vector3(float(oa[0]), float(oa[1]), float(oa[2]))
	var label := pname if cmd == "apply_prototype" else pname + " (captured)"
	var obj := EditorFactory.create_nexus_prototype(_staging,
			_new_object_id(), label, pname, cells as Array, pos)
	_create_with_undo([obj], "Nexus prototype " + pname)


# ============================================================ blueprints / AI
func _build_one_from_bp(bp: Dictionary) -> Dictionary:
	if sim_mode:
		return {"ok": false, "message": "Exit SIMULATE mode first.",
				"ids": []}
	var built := BlueprintBuilder.build_assembly(_staging, bp,
			_spawn_point(), _uid_prefix())
	var roots: Array = built.get("roots", []) as Array
	var errs: Array = built.get("errors", []) as Array
	if roots.is_empty():
		var msg := "Build failed"
		if not errs.is_empty():
			msg += ": " + "; ".join(_strs(errs))
		return {"ok": false, "message": msg, "ids": []}
	var nm := str(bp.get("name", "Assembly"))
	_create_with_undo(roots, "Assembly: " + nm)
	var ids: Array = []
	for rv in roots:
		ids.append((rv as EditorObject).object_id)
	_select_object(str(ids[0]))
	var msg := "Built '%s' (%d objects)" % [nm, roots.size()]
	if not errs.is_empty():
		msg += " with warnings: " + "; ".join(_strs(errs))
	return {"ok": errs.is_empty(), "message": msg, "ids": ids}


func _strs(a: Array) -> Array:
	var out: Array = []
	for v in a:
		out.append(str(v))
	return out


func _build_ai_value(v) -> Array:
	## Returns an Array of result dictionaries {ok, message, ids}.
	var out: Array = []
	if v is Array:
		for sub in (v as Array):
			out.append_array(_build_ai_value(sub))
		return out
	if not (v is Dictionary):
		out.append({"ok": false, "message": "blueprint must be an object",
				"ids": []})
		return out
	var bd: Dictionary = v as Dictionary
	var bp: Dictionary = {}
	if bd.has("text"):
		bp = BlueprintBuilder.parse_text(str(bd.get("text", "")))
	elif bd.has("blueprint") and bd.get("blueprint") is Dictionary:
		bp = bd.get("blueprint") as Dictionary
	else:
		bp = bd
	out.append(_build_one_from_bp(bp))
	return out


func _handle_ai_queue(queue: Array) -> void:
	if queue.is_empty():
		return
	var results: Array = []
	for item in queue:
		results.append_array(_build_ai_value(item))
	var all_ok := true
	var ids: Array = []
	var msgs: Array = []
	for rv in results:
		var r: Dictionary = rv as Dictionary
		if not bool(r.get("ok", false)):
			all_ok = false
		msgs.append(str(r.get("message", "")))
		ids.append_array(r.get("ids", []) as Array)
	_set_log("AI blueprint: " + "; ".join(msgs))
	_send({"cmd": "ai_result", "ok": all_ok,
			"message": "; ".join(msgs), "objects": ids})


func _on_preset_pressed(kind: String) -> void:
	if _guard_edit():
		return
	var res := _build_one_from_bp(BlueprintBuilder.preset(kind))
	_set_log(str(res.get("message", "")))


func _on_build_text_pressed() -> void:
	if _guard_edit():
		return
	var text := blueprint_edit.text.strip_edges()
	if text.is_empty():
		_set_log("Describe a design first, e.g.: build a drone with four 600N thrusters and a PID stabilizer.")
		return
	var bp := BlueprintBuilder.parse_text(text)
	var res := _build_one_from_bp(bp)
	_set_log(str(res.get("message", "")))


# ============================================================ simulation
func _reset_energies() -> void:
	for ov in _all_objects():
		var o := ov as EditorObject
		o.energy_j = o.energy_max
		o.energy_used = 0.0


func _enter_sim(auto_stop_s: float = 0.0) -> void:
	if sim_mode or _batch_running:
		return
	_flush_pending_undo()
	_sim_snapshot = SceneSerializer.scene_to_dict(_all_objects())
	_reset_energies()
	harness.gravity_scale = clampf(bridge_gravity / 9.81, 0.0, 4.0)
	harness.enter_simulation(_all_objects(), stage_root)
	sim_mode = true
	_sim_auto_stop_s = auto_stop_s
	var ts := sim_speed_slider.value if sim_speed_slider != null else 1.0
	Engine.time_scale = ts
	Engine.max_physics_steps_per_frame = 64 if ts > 1.0 else 8
	enter_sim_btn.disabled = true
	exit_sim_btn.disabled = false
	_clear_overlay()
	_refresh_inspector()
	_set_log("SIMULATE — physics live, edits locked. Esc exits.")
	_update_sim_metrics_label()


func _exit_sim(restore_snapshot: bool) -> void:
	if not sim_mode:
		return
	var m: Dictionary = harness.get_metrics()
	harness.exit_simulation()
	Engine.time_scale = 1.0
	Engine.max_physics_steps_per_frame = 8
	sim_mode = false
	_sim_auto_stop_s = 0.0
	enter_sim_btn.disabled = false
	exit_sim_btn.disabled = true
	if restore_snapshot and not sim_snapshot.is_empty():
		_load_scene_dict(sim_snapshot)
		_set_log("Snapshot restored.")
	else:
		_refresh_inspector()
		_set_log("Test finished — tilt %.0f° · displacement %.1f m · top speed %.1f m/s · energy %.0f J (over %.1f sim-s)"
				% [float(m.get("max_tilt_deg", 0.0)),
					float(m.get("max_displacement_m", 0.0)),
					float(m.get("top_speed_mps", 0.0)),
					float(m.get("energy_used_j", 0.0)),
					float(m.get("sim_time_s", 0.0))])
		if sim_metrics_label != null:
			sim_metrics_label.text = _metrics_text(m)


func _metrics_text(m: Dictionary) -> String:
	return ("time %.1fs · tilt %.0f° · disp %.1fm · top %.1fm/s · energy %.0fJ · steps %d"
			% [float(m.get("sim_time_s", 0.0)),
				float(m.get("max_tilt_deg", 0.0)),
				float(m.get("max_displacement_m", 0.0)),
				float(m.get("top_speed_mps", 0.0)),
				float(m.get("energy_used_j", 0.0)),
				int(m.get("steps", 0))])


func _update_sim_metrics_label() -> void:
	if sim_metrics_label != null and sim_mode:
		sim_metrics_label.text = _metrics_text(harness.get_metrics())


func _on_enter_sim_pressed() -> void:
	_enter_sim(0.0)


func _on_exit_sim_pressed() -> void:
	_exit_sim(false)


func _on_restore_snapshot_pressed() -> void:
	if sim_mode:
		_exit_sim(true)
	elif not sim_snapshot.is_empty():
		_load_scene_dict(sim_snapshot)
		_set_log("Snapshot restored.")


func _on_run_test_pressed() -> void:
	if _guard_edit():
		return
	_enter_sim(float(test_seconds_spin.value))
	_set_log("Running %.0fs test (auto-stop)…" % float(test_seconds_spin.value))


# ============================================================ batch testing
func _on_batch_pressed() -> void:
	if _batch_running:
		_set_log("Batch already running.")
		return
	batch_dialog.popup_centered_ratio(0.7)


func _on_batch_path(path: String) -> void:
	if _batch_running:
		return
	_run_batch(path)


func _run_batch(path: String) -> void:
	_batch_running = true
	_flush_pending_undo()
	var saved: Dictionary = SceneSerializer.scene_to_dict(_all_objects())
	var f := FileAccess.open(path, FileAccess.READ)
	if f == null:
		_set_log("Batch: cannot open " + path)
		_batch_running = false
		return
	var parsed = JSON.parse_string(f.get_as_text())
	f.close()
	var designs: Array = []
	if parsed is Dictionary and (parsed as Dictionary).has("designs"):
		designs = (parsed as Dictionary)["designs"] as Array
	elif parsed is Array:
		designs = parsed as Array
	else:
		_set_log("Batch: expected {designs:[...]} or a bare array.")
		_batch_running = false
		return
	_clear_editor_objects()
	undo_redo = UndoRedo.new()
	harness.gravity_scale = clampf(bridge_gravity / 9.81, 0.0, 4.0)
	Engine.time_scale = 10.0
	Engine.max_physics_steps_per_frame = 64
	var lines: Array = []
	var di := 0
	for dv in designs:
		_clear_editor_objects()
		var roots: Array = []
		var nm := "design_%d" % di
		var bad := ""
		if dv is Dictionary:
			var dd: Dictionary = dv as Dictionary
			nm = str(dd.get("name", nm))
			if dd.has("scene"):
				var errs := SceneSerializer.validate(dd.get("scene"))
				if not errs.is_empty():
					bad = "invalid scene: " + str(errs[0])
				else:
					var sc: Dictionary = dd.get("scene") as Dictionary
					for ov in (sc.get("objects", []) as Array):
						roots.append(EditorFactory.create_from_dict(
								editor_root, ov as Dictionary))
					EditorFactory.link_components(roots)
			elif dd.has("blueprint") or dd.has("text"):
				var bp: Dictionary = {}
				if dd.has("text"):
					bp = BlueprintBuilder.parse_text(str(dd.get("text", "")))
				else:
					var bpv = dd.get("blueprint")
					if bpv is Dictionary:
						bp = bpv as Dictionary
					else:
						bad = "blueprint must be an object"
				var built := BlueprintBuilder.build_assembly(editor_root, bp,
						Vector3(0, 2.0, 0), "batch%d_" % di)
				roots = built.get("roots", []) as Array
				var berrs: Array = built.get("errors", []) as Array
				if not berrs.is_empty():
					lines.append("%s warnings: %s"
							% [nm, "; ".join(_strs(berrs))])
			else:
				bad = "needs scene/blueprint/text"
		else:
			bad = "entry must be an object"
		if bad != "":
			lines.append("%s: SKIPPED (%s)" % [nm, bad])
			di += 1
			continue
		for rv in roots:
			var ro := rv as EditorObject
			_register_object(ro, false)
			ro.energy_j = ro.energy_max
			ro.energy_used = 0.0
		harness.enter_simulation(roots, stage_root)
		var target := int(float(test_seconds_spin.value) * 60.0)
		while harness.sim_steps < target:
			await get_tree().physics_frame
		var m: Dictionary = harness.get_metrics()
		harness.exit_simulation()
		lines.append("%s: tilt %.0f° · disp %.1fm · top %.1fm/s · energy %.0fJ"
				% [nm, float(m.get("max_tilt_deg", 0.0)),
					float(m.get("max_displacement_m", 0.0)),
					float(m.get("top_speed_mps", 0.0)),
					float(m.get("energy_used_j", 0.0))])
		di += 1
	Engine.time_scale = 1.0
	Engine.max_physics_steps_per_frame = 8
	_clear_editor_objects()
	_load_scene_dict(saved)
	undo_redo = UndoRedo.new()
	_set_log("Batch (%d designs):\n%s" % [lines.size(), "\n".join(lines)])
	_batch_running = false


func _clear_editor_objects() -> void:
	for oid_v in object_order.duplicate():
		var o = objects_by_id.get(str(oid_v), null)
		if is_instance_valid(o):
			if o.get_parent() != null:
				o.get_parent().remove_child(o)
			o.free()
	objects_by_id.clear()
	object_order.clear()
	selected_id = ""
	sel_comp_owner = ""
	sel_comp_idx = -1
	_clear_overlay()
	_refresh_hierarchy()
	_refresh_inspector()


func _load_scene_dict(data: Dictionary) -> void:
	_clear_editor_objects()
	var roots: Array = []
	for ov in (data.get("objects", []) as Array):
		if ov is Dictionary:
			roots.append(EditorFactory.create_from_dict(editor_root,
					ov as Dictionary))
	EditorFactory.link_components(roots)
	for rv in roots:
		_register_object(rv as EditorObject, false)
	_refresh_hierarchy()
	_refresh_inspector()


# ============================================================ scene files
func _make_dialogs() -> void:
	save_dialog = _file_dialog("Save Scene JSON",
			FileDialog.FILE_MODE_SAVE_FILE, ["*.json ; Nexus scene JSON"])
	save_dialog.file_selected.connect(_on_save_path)
	load_dialog = _file_dialog("Load Scene JSON",
			FileDialog.FILE_MODE_OPEN_FILE, ["*.json ; Nexus scene JSON"])
	load_dialog.file_selected.connect(_on_load_path)
	import_dialog = _file_dialog("Import GLB / glTF",
			FileDialog.FILE_MODE_OPEN_FILE, ["*.glb, *.gltf ; glTF scenes"])
	import_dialog.file_selected.connect(_on_import_path)
	export_dialog = _file_dialog("Export Editor GLB",
			FileDialog.FILE_MODE_SAVE_FILE, ["*.glb ; glTF binary"])
	export_dialog.file_selected.connect(_on_export_path)
	batch_dialog = _file_dialog("Batch Designs JSON",
			FileDialog.FILE_MODE_OPEN_FILE, ["*.json ; Designs"])
	batch_dialog.file_selected.connect(_on_batch_path)


func _file_dialog(title: String, mode: int, filters: Array) -> FileDialog:
	var fd := FileDialog.new()
	fd.title = title
	fd.file_mode = mode
	fd.access = FileDialog.ACCESS_FILESYSTEM
	var fs := PackedStringArray()
	for fv in filters:
		fs.append(str(fv))
	fd.filters = fs
	add_child(fd)
	return fd


func _on_save_pressed() -> void:
	save_dialog.popup_centered_ratio(0.7)


func _on_load_pressed() -> void:
	load_dialog.popup_centered_ratio(0.7)


func _on_import_pressed() -> void:
	if _guard_edit():
		return
	import_dialog.popup_centered_ratio(0.7)


func _on_export_pressed() -> void:
	export_dialog.popup_centered_ratio(0.7)


func _on_save_path(path: String) -> void:
	var text := SceneSerializer.dumps(_all_objects())
	var f := FileAccess.open(path, FileAccess.WRITE)
	if f == null:
		_set_log("Save failed: cannot write " + path)
		return
	f.store_string(text)
	f.close()
	_set_log("Scene saved: %s (%d objects)"
			% [path.get_file(), object_order.size()])


func _on_load_path(path: String) -> void:
	if _guard_edit():
		return
	var f := FileAccess.open(path, FileAccess.READ)
	if f == null:
		_set_log("Load failed: cannot open " + path)
		return
	var text := f.get_as_text()
	f.close()
	var parsed = JSON.parse_string(text)
	if typeof(parsed) != TYPE_DICTIONARY:
		_set_log("Load refused: not a JSON object.")
		return
	var errs := SceneSerializer.validate(parsed)
	if not errs.is_empty():
		var shown: Array = _strs(errs).slice(0, mini(5, errs.size()))
		_set_log("Load refused — %d schema error(s):\n%s"
				% [errs.size(), "\n".join(shown)])
		return
	_flush_pending_undo()
	_load_scene_dict(parsed as Dictionary)
	undo_redo = UndoRedo.new()
	_set_log("Scene loaded: %s (%d objects)"
			% [path.get_file(), object_order.size()])


func _on_import_path(path: String) -> void:
	if _guard_edit():
		return
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	if doc.append_from_file(path, state) != OK:
		_set_log("Import failed to parse: " + path)
		return
	var inst: Node = doc.generate_scene(state)
	if inst == null:
		_set_log("Import produced no scene: " + path)
		return
	var nm := path.get_file().get_basename()
	var obj := EditorFactory.create_imported(_staging, _new_object_id(),
			nm, inst, _spawn_point())
	obj.source_path = path
	_create_with_undo([obj], "Import " + nm)
	_select_object(obj.object_id)
	_set_log("Imported '%s'." % nm)


func _on_export_path(path: String) -> void:
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	var err := doc.append_from_scene(editor_root, state)
	if err != OK:
		_set_log("Export failed (append_from_scene err %d)." % err)
		return
	var err2 := doc.write_to_filesystem(state, path)
	var tail := "" if err2 == OK else " (err %d)" % err2
	_set_log("Exported editor scene to %s%s" % [path, tail])


func _on_clear_pressed() -> void:
	if _guard_edit():
		return
	_flush_pending_undo()
	_clear_editor_objects()
	undo_redo = UndoRedo.new()
	_set_log("Editor cleared.")


# ============================================================ UI construction
func _label(parent: Node, text: String, fontsize: int = 14,
		color: Color = Color(0.92, 0.94, 1.0)) -> Label:
	var l := Label.new()
	l.text = text
	l.add_theme_font_size_override("font_size", fontsize)
	l.add_theme_color_override("font_color", color)
	parent.add_child(l)
	return l


func _section(parent: Node, title: String) -> VBoxContainer:
	_label(parent, title, 17, Color(1.0, 0.85, 0.4))
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 4)
	parent.add_child(v)
	return v


func _button(parent: Node, text: String, method: Callable) -> Button:
	var b := Button.new()
	b.text = text
	b.pressed.connect(method)
	parent.add_child(b)
	return b


func _opt_row(parent: Node, label_text: String, items: Array) -> OptionButton:
	var row := HBoxContainer.new()
	parent.add_child(row)
	_label(row, label_text)
	var o := OptionButton.new()
	for i in range(items.size()):
		o.add_item(str(items[i]), i)
	o.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(o)
	return o


func _spin(parent: Node, label_text: String, mn: float, mx: float,
		step: float, val: float) -> SpinBox:
	var row := HBoxContainer.new()
	parent.add_child(row)
	_label(row, label_text)
	var s := SpinBox.new()
	s.min_value = mn
	s.max_value = mx
	s.step = step
	s.allow_lesser = true
	s.allow_greater = true
	s.value = val
	s.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(s)
	return s


func _add_slider(parent: Node, label_text: String, mn: float, mx: float,
		step: float, val: float) -> HSlider:
	var row := HBoxContainer.new()
	parent.add_child(row)
	_label(row, label_text)
	var s := HSlider.new()
	s.min_value = mn
	s.max_value = mx
	s.step = step
	s.value = val
	s.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(s)
	return s


func _set_log(msg: String) -> void:
	if log_label != null:
		log_label.text = msg


func _build_top_bar() -> void:
	var th := top_bar
	_label(th, "NEXUS WORLD — AI Virtual Lab", 20, Color(1.0, 0.85, 0.4))
	status_label = _label(th, "Connecting…")
	status_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	seed_spin = _spin(th, "Seed", 0, 999999, 1, 42)
	_button(th, "Reset", _on_reset)
	_button(th, "Step", _on_step1)
	_button(th, "Step ×60", _on_step60)
	auto_box = CheckBox.new()
	auto_box.text = "Auto-run"
	th.add_child(auto_box)
	_button(th, "Undo", _on_undo_pressed)
	_button(th, "Redo", _on_redo_pressed)


func _on_undo_pressed() -> void:
	if sim_mode:
		_set_log("Exit SIMULATE mode first.")
		return
	_flush_pending_undo()
	undo_redo.undo()
	_after_undo_redo()


func _on_redo_pressed() -> void:
	if sim_mode:
		_set_log("Exit SIMULATE mode first.")
		return
	_flush_pending_undo()
	undo_redo.redo()
	_after_undo_redo()


func _build_left_panel(left: VBoxContainer) -> void:
	# Environment
	var env := _section(left, "Environment")
	weather_opt = _opt_row(env, "Weather", WEATHER_NAMES)
	weather_int = _add_slider(env, "Intensity", 0.0, 1.0, 0.05, 1.0)
	_button(env, "Apply Weather", _on_apply_weather)
	gravity_slider = _add_slider(env, "Gravity", 0.0, 25.0, 0.1, 9.81)
	gravity_val = _label(env, "9.81 m/s²")
	gravity_slider.value_changed.connect(_on_gravity_changed)
	_button(env, "Apply Gravity", _on_apply_gravity)
	wind_slider = _add_slider(env, "Wind +X", -30.0, 30.0, 0.5, 0.0)
	_button(env, "Apply Wind", _on_apply_wind)
	time_slider = _add_slider(env, "Time of day", 0.0, 1.0, 0.01, 0.3)
	_button(env, "Apply Time", _on_apply_time)

	# World generation
	var gen := _section(left, "World Generation")
	terrain_seed_spin = _spin(gen, "Terrain seed", 0, 999999, 1, 1234)
	terrain_max_spin = _spin(gen, "Max height", 0, 4, 1, 3)
	_button(gen, "Generate Terrain", _on_gen_terrain)
	structures_seed_spin = _spin(gen, "Structures seed", 0, 999999, 1, 777)
	_button(gen, "Scatter Structures", _on_gen_structures)

	# Create objects in the engine (Nexus tools)
	var create := _section(left, "Create Objects (Nexus tools)")
	mat_opt = _opt_row(create, "Material", MATERIAL_NAMES)
	off_x_spin = _spin(create, "Offset X", -8, 8, 1, 2)
	off_y_spin = _spin(create, "Offset Y", -2, 8, 1, 0)
	off_z_spin = _spin(create, "Offset Z", -8, 8, 1, 0)
	blast_spin = _spin(create, "Blast radius", 0.5, 4.0, 0.5, 2.0)
	var grid := GridContainer.new()
	grid.columns = 2
	grid.add_theme_constant_override("h_separation", 6)
	grid.add_theme_constant_override("v_separation", 4)
	create.add_child(grid)
	_tool_button(grid, "Spawn Block", TOOL_SPAWN_BLOCK)
	_tool_button(grid, "Sculpt Voxel", TOOL_SCULPT_VOXEL)
	_tool_button(grid, "Collect", TOOL_COLLECT)
	_tool_button(grid, "Place Inventory", TOOL_PLACE_INVENTORY)
	_tool_button(grid, "Ignite", TOOL_IGNITE)
	_tool_button(grid, "Spawn Creature", TOOL_SPAWN_CREATURE)
	_tool_button(grid, "Blast", TOOL_BLAST)
	_tool_button(grid, "Rope Toggle", TOOL_ROPE)
	_tool_button(grid, "Grab / Drop", TOOL_GRAB_DROP)
	_tool_button(grid, "Weld Merge", TOOL_WELD_MERGE)
	_tool_button(grid, "Rotate", TOOL_ROTATE)
	_tool_button(grid, "Repair Stress", TOOL_REPAIR_STRESS)
	_tool_button(grid, "Wire Signal", TOOL_WIRE_SIGNAL)

	# Prototypes (engine-side, Nexus memory)
	var proto := _section(left, "Prototypes — Nexus Memory")
	proto_opt = OptionButton.new()
	proto_opt.add_item("(none loaded yet)")
	proto_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	proto.add_child(proto_opt)
	_button(proto, "Stamp Prototype at Agent", _on_stamp_prototype)
	proto_name_edit = LineEdit.new()
	proto_name_edit.placeholder_text = "prototype name (e.g. mybase)"
	proto.add_child(proto_name_edit)
	_button(proto, "Capture Area as Prototype", _on_capture_prototype)
	_button(proto, "Delete Selected Saved", _on_delete_prototype)
	_label(proto, "Capture grabs non-empty voxels in a 5×4×5 box around " + "the agent's feet. Stamped/captured prototypes also appear in the " + "hierarchy as engine-bound objects (deleting clears their voxels).", 12,
			Color(0.7, 0.75, 0.85))

	# Editor objects (Godot-side)
	var ed := _section(left, "Editor Objects")
	var mesh_items: Array = []
	for k in MESH_KINDS:
		mesh_items.append(str(k).capitalize())
	mesh_opt = _opt_row(ed, "Mesh", mesh_items)
	dim_opt = _opt_row(ed, "Dimension",
			["3D solid", "2D plane (XZ floor)", "2D plane (XY wall)"])
	size_x_spin = _spin(ed, "Size X / radius", 0.05, 10, 0.05, 1.2)
	size_y_spin = _spin(ed, "Size Y / height", 0.05, 10, 0.05, 1.2)
	size_z_spin = _spin(ed, "Size Z", 0.05, 10, 0.05, 1.2)
	var crow := HBoxContainer.new()
	ed.add_child(crow)
	_label(crow, "Color")
	prim_color = ColorPickerButton.new()
	prim_color.color = Color(0.9, 0.5, 0.2)
	prim_color.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	crow.add_child(prim_color)
	_button(ed, "Add Primitive", _on_add_primitive_pressed)
	hyper_opt = _opt_row(ed, "4D preset", HYPER_PRESETS)
	_button(ed, "Add 4D Hyper-Object", _on_add_hyper_pressed)
	tech_opt = _opt_row(ed, "Tech module", TECH_LABELS)
	_button(ed, "Attach Tech to Selected", _on_attach_component_pressed)
	var snaprow := HBoxContainer.new()
	ed.add_child(snaprow)
	snap_box = CheckBox.new()
	snap_box.text = "Snap"
	snap_box.button_pressed = true
	snap_box.toggled.connect(_on_snap_toggled)
	snaprow.add_child(snap_box)
	snap_opt = OptionButton.new()
	for it in ["0.25 m", "0.5 m", "1.0 m"]:
		snap_opt.add_item(str(it))
	snap_opt.item_selected.connect(_on_snap_opt_selected)
	snaprow.add_child(snap_opt)
	rot_snap_opt = OptionButton.new()
	for it2 in ["15°", "45°", "Off"]:
		rot_snap_opt.add_item(str(it2))
	rot_snap_opt.item_selected.connect(_on_rot_snap_selected)
	snaprow.add_child(rot_snap_opt)
	_label(ed, "Select: click / hierarchy. Drag moves. F focus · " + "Ctrl+D duplicate · Del delete · Ctrl+Z/Y undo/redo.", 12,
			Color(0.7, 0.75, 0.85))

	# Blueprints & AI synthesis
	var bp := _section(left, "Blueprints & AI Synthesis")
	var prow := HBoxContainer.new()
	bprow_add(prow)
	bp.add_child(prow)
	blueprint_edit = LineEdit.new()
	blueprint_edit.placeholder_text = "build a drone with four 600N " + "thrusters and a PID stabilizer"
	blueprint_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bp.add_child(blueprint_edit)
	_button(bp, "Build from Text", _on_build_text_pressed)
	_label(bp, "Nexus can also push blueprints over the bridge " + "(ai_push) — they build live and report back via ai_result.", 12,
			Color(0.7, 0.75, 0.85))

	# Simulation sandbox
	var sim := _section(left, "Simulation Sandbox")
	var srow := HBoxContainer.new()
	sim.add_child(srow)
	enter_sim_btn = _button(srow, "Enter SIMULATE", _on_enter_sim_pressed)
	exit_sim_btn = _button(srow, "Exit", _on_exit_sim_pressed)
	exit_sim_btn.disabled = true
	sim_speed_slider = _add_slider(sim, "Time scale", 0.25, 20.0, 0.25, 1.0)
	sim_speed_val = _label(sim, "1.00×")
	sim_speed_slider.value_changed.connect(_on_sim_speed_changed)
	test_seconds_spin = _spin(sim, "Test seconds", 1, 60, 1, 4)
	var trow := HBoxContainer.new()
	sim.add_child(trow)
	_button(trow, "Run Test", _on_run_test_pressed)
	_button(trow, "Restore Snapshot", _on_restore_snapshot_pressed)
	_button(sim, "Batch Test from JSON…", _on_batch_pressed)
	sim_metrics_label = _label(sim, "no run yet", 12, Color(0.75, 0.85, 0.9))
	sim_metrics_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART

	# Scene files
	var sc := _section(left, "Scene Files")
	_button(sc, "Save Scene JSON…", _on_save_pressed)
	_button(sc, "Load Scene JSON…", _on_load_pressed)
	_button(sc, "Import GLB / glTF…", _on_import_pressed)
	_button(sc, "Export Editor GLB…", _on_export_pressed)
	_button(sc, "Clear Editor", _on_clear_pressed)

	# Log
	_label(left, "Editor Log", 17, Color(1.0, 0.85, 0.4))
	log_label = _label(left, "Ready. Bridge: see top bar.", 12,
			Color(0.8, 0.87, 0.95))
	log_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	log_label.custom_minimum_size = Vector2(0, 64)


func bprow_add(prow: HBoxContainer) -> void:
	_button(prow, "Quadcopter", _on_preset_pressed.bind("quadcopter"))
	_button(prow, "Rover", _on_preset_pressed.bind("rover"))
	_button(prow, "Station", _on_preset_pressed.bind("station"))


func _on_snap_toggled(on: bool) -> void:
	snap_enabled = on


func _on_snap_opt_selected(idx: int) -> void:
	snap_step = [0.25, 0.5, 1.0][clampi(idx, 0, 2)]


func _on_rot_snap_selected(idx: int) -> void:
	rot_snap_deg = [15.0, 45.0, 0.0][clampi(idx, 0, 2)]


func _on_sim_speed_changed(v: float) -> void:
	if sim_speed_val != null:
		sim_speed_val.text = "%.2f×" % v
	if sim_mode:
		Engine.time_scale = v
		Engine.max_physics_steps_per_frame = 64 if v > 1.0 else 8


func _build_nexus_panel(right: VBoxContainer) -> void:
	var frow := HBoxContainer.new()
	right.add_child(frow)
	_label(frow, "Stage camera follows agent")
	follow_box = CheckBox.new()
	follow_box.button_pressed = true
	frow.add_child(follow_box)
	var st := _section(right, "Trunk Telemetry")
	readout_label = _label(st, "—")
	readout_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	perf_label = _label(st, "Perf —", 12, Color(0.7, 0.85, 0.7))
	perf_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	var occs := _section(right, "Occupancy (egocentric)")
	minimap = Control.new()
	minimap.set_script(load("res://scripts/occ_minimap.gd"))
	minimap.custom_minimum_size = Vector2(256, 256)
	minimap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	occs.add_child(minimap)
	slice_spin = _spin(occs, "Slice Y (world)", -8, 7, 1, 0)
	slice_spin.value_changed.connect(_on_slice_changed)
	_button(occs, "Refresh 3D World (.glb)", _on_export_glb)
	_label(occs, "Camera: middle/right-drag orbit · Shift+drag pan · " + "wheel zoom · WASD + Space move the agent.", 12, Color(0.7, 0.75, 0.85))


func _tool_button(parent: Node, text: String, op: int) -> Button:
	var b := Button.new()
	b.text = text
	b.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	b.pressed.connect(_on_tool_pressed.bind(op))
	parent.add_child(b)
	return b


# ============================================================ bridge handlers
func _on_slice_changed(_v: float) -> void:
	var bits: String = str(last_status.get("occ_bits", ""))
	if bits.length() == 4096 and minimap != null:
		minimap.call("set_bits", bits, int(slice_spin.value) + 8)


func _on_reset() -> void:
	_send({"cmd": "reset", "seed": int(seed_spin.value)})


func _on_step1() -> void:
	_send({"cmd": "step", "n": 1})


func _on_step60() -> void:
	_send({"cmd": "step", "n": 60})


func _on_apply_weather() -> void:
	_send({"cmd": "set_weather", "weather": weather_opt.get_selected_id(),
			"intensity": weather_int.value})


func _on_gravity_changed(v: float) -> void:
	gravity_val.text = "%.2f m/s²" % v


func _on_apply_gravity() -> void:
	_send({"cmd": "set_gravity", "gravity": gravity_slider.value})


func _on_apply_wind() -> void:
	_send({"cmd": "set_wind", "x": wind_slider.value, "y": 0.0, "z": 0.0})


func _on_apply_time() -> void:
	_send({"cmd": "set_time", "frac": time_slider.value})


func _on_gen_terrain() -> void:
	_send({"cmd": "gen_terrain", "seed": int(terrain_seed_spin.value),
			"max_height": int(terrain_max_spin.value)})


func _on_gen_structures() -> void:
	_send({"cmd": "gen_structures", "seed": int(structures_seed_spin.value)})


func _on_tool_pressed(op: int) -> void:
	var mat: int = mat_opt.get_selected_id()
	var tp: Array = [off_x_spin.value, off_y_spin.value, off_z_spin.value,
			float(mat)]
	if op == TOOL_BLAST:
		tp[3] = blast_spin.value
	queued_tool = {
			"tool_op": op,
			"tool_param": tp,
			"signal_out": 1 if op == TOOL_WIRE_SIGNAL else 0,
	}
	var act: Dictionary = {"cmd": "act", "move": [0, 0, 0], "look": [0, 0],
			"tool_op": op, "tool_param": tp,
			"signal_out": 1 if op == TOOL_WIRE_SIGNAL else 0}
	queued_tool = {}
	_send(act)


func _on_stamp_prototype() -> void:
	var idx: int = proto_opt.selected
	if idx < 0 or idx >= proto_names.size():
		_set_log("No prototype selected (waiting for bridge list…).")
		return
	_send({"cmd": "apply_prototype", "name": proto_names[idx]})


func _on_capture_prototype() -> void:
	var nm: String = proto_name_edit.text.strip_edges()
	if nm.is_empty():
		_set_log("Enter a prototype name first.")
		return
	_send({"cmd": "save_prototype", "name": nm})


func _on_delete_prototype() -> void:
	var idx: int = proto_opt.selected
	if idx < 0 or idx >= proto_names.size():
		return
	var nm: String = str(proto_names[idx])
	_send({"cmd": "delete_prototype", "name": nm})
	for oid_v in object_order.duplicate():
		var o := _obj_by_id(str(oid_v))
		if o != null and o.mesh_kind == "nexus_prototype" \
				and o.prototype_name == nm:
			_remove_roots([o])
	_set_log("Prototype '%s' deleted." % nm)


func _on_export_glb() -> void:
	_send({"cmd": "export"})

