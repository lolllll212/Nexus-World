extends Node3D
## Nexus-World Godot UI.
##
## Talks to python/godot_bridge.py over localhost TCP (JSON lines).
## The 3D viewport shows the Trunk world re-exported as world.glb by the
## bridge (hot-reloaded whenever the bridge `revision` changes); the
## occupancy minimap + proprio/telemetry readouts update every poll.
## Nexus creates objects through the Create panel (tools), environment
## controls (weather/gravity/wind/time), world generators, and the
## prototype library (stamp a template, or capture the area around the
## agent as a reusable prototype).
##
## Start the bridge first:  python3 python/godot_bridge.py
## Controls: WASD move, Space jump, right-drag orbit, wheel zoom.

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

# 3D nodes
var camera: Camera3D
var world_root: Node3D
var cam_yaw := 0.7
var cam_pitch := 0.55
var cam_dist := 16.0

# UI refs
var status_label: Label
var readout_label: Label
var perf_label: Label
var auto_box: CheckBox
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


func _ready() -> void:
	_build_world()
	_build_ui()
	var timer := Timer.new()
	timer.wait_time = 0.1
	timer.timeout.connect(_on_timer)
	add_child(timer)
	timer.start()
	_try_connect()


# ------------------------------------------------------------------- 3D world
func _build_world() -> void:
	camera = Camera3D.new()
	camera.position = Vector3(10, 12, 16)
	camera.current = true
	add_child(camera)
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-50, -30, 0)
	light.light_energy = 1.1
	add_child(light)
	world_root = Node3D.new()
	world_root.name = "WorldRoot"
	add_child(world_root)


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
	if has_agent:
		var target: Vector3 = agent_pos + Vector3(0, 1.2, 0)
		var off := Vector3(
			sin(cam_yaw) * cos(cam_pitch),
			sin(cam_pitch),
			cos(cam_yaw) * cos(cam_pitch)) * cam_dist
		var desired: Vector3 = target + off
		camera.global_position = camera.global_position.lerp(
			desired, clampf(delta * 6.0, 0.0, 1.0))
		camera.look_at(target, Vector3.UP)


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseMotion and Input.is_mouse_button_pressed(MOUSE_BUTTON_RIGHT):
		var mm := event as InputEventMouseMotion
		cam_yaw -= mm.relative.x * 0.005
		cam_pitch = clampf(cam_pitch - mm.relative.y * 0.005, 0.08, 1.35)
	elif event is InputEventMouseButton and event.pressed:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_WHEEL_UP:
			cam_dist = maxf(4.0, cam_dist - 1.5)
		elif mb.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			cam_dist = minf(60.0, cam_dist + 1.5)


# --------------------------------------------------------------------- bridge
func _try_connect() -> void:
	if tcp.get_status() == StreamPeerTCP.STATUS_CONNECTED:
		connected = true
		return
	if tcp.connect_to_host(HOST, PORT) == OK:
		connected = true
		proto_list_sent = false
		status_label.text = "Bridge connected — requesting Trunk status…"
	else:
		connected = false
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
		status_label.text = "Bridge disconnected. Restart: python3 python/godot_bridge.py"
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
			_handle_response(parsed)


func _handle_response(d: Dictionary) -> void:
	if not bool(d.get("ok", false)):
		status_label.text = "Bridge error: " + str(d.get("error", "?"))
		return
	last_status = d
	var cmd: String = str(d.get("cmd", ""))
	if cmd == "list_prototypes":
		_fill_prototypes(d)
	if cmd == "save_prototype" or cmd == "delete_prototype":
		_send({"cmd": "list_prototypes"})
	var pr: Array = d.get("proprio", [])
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
	proto_names.clear()
	proto_opt.clear()
	for n in d.get("builtins", []):
		proto_opt.add_item("[template] " + str(n))
		proto_names.append(str(n))
	for n in d.get("user", []):
		proto_opt.add_item("[saved] " + str(n))
		proto_names.append(str(n))


func _fv(arr: Array, i: int) -> float:
	if i < 0 or i >= arr.size():
		return 0.0
	return float(arr[i])


func _update_readouts(d: Dictionary) -> void:
	var pr: Array = d.get("proprio", [])
	var te: Array = d.get("telemetry", [])
	var weather_names := WEATHER_NAMES
	var wname: String = "?"
	var wi: int = int(d.get("weather", 0))
	if wi >= 0 and wi < weather_names.size():
		wname = weather_names[wi]
	status_label.text = ("Tick %d   Hash %s   Revision %d"
		% [int(d.get("tick", 0)), str(d.get("hash", "?")),
			int(d.get("revision", 0))])
	var lines: Array = []
	lines.append("Agent %s  yaw %.2f" % [str(agent_pos), float(d.get("yaw", 0.0))])
	lines.append("Sun %.2f  Weather %s %.1f  Gravity %.1f  Substeps %d"
		% [_fv(pr, 24), wname, float(d.get("weather_intensity", 0.0)),
			float(d.get("gravity", 9.81)), int(d.get("substeps", 4))])
	lines.append("Damage %.1f  Energy left %.0f  Signal %.0f"
		% [float(pr[23]) if pr.size() > 23 else 0.0,
			float(pr[12]) if pr.size() > 12 else 0.0,
			float(pr[14]) if pr.size() > 14 else 0.0])
	lines.append("Enclosure %.2f  PeakStress %.2f  Fractures %.0f  Lightning %.1f"
		% [float(te[2]) if te.size() > 2 else 0.0,
			float(te[1]) if te.size() > 1 else 0.0,
			float(te[6]) if te.size() > 6 else 0.0,
			float(te[15]) if te.size() > 15 else 0.0])
	lines.append("Creatures %.0f  Burning %.0f" % [_fv(pr, 39), _fv(pr, 40)])
	var inv: Array = []
	for mi in range(1, 13):
		var c: float = float(pr[24 + mi]) if pr.size() > 24 + mi else 0.0
		if c > 0.0:
			inv.append("%s×%d" % [MATERIAL_NAMES[mi], int(c)])
	lines.append("Inventory: " + (", ".join(inv) if inv.size() > 0 else "empty"))
	readout_label.text = "\n".join(lines)
	var perf: Dictionary = d.get("perf", {})
	if perf.size() > 0:
		perf_label.text = ("Perf — substeps %d · chunk lookups %d (hits %d) · "
			+ "raycasts %d · signal cells %d · stress supports %d"
			% [int(perf.get("substeps", 0)), int(perf.get("chunk_lookups", 0)),
				int(perf.get("chunk_cache_hits", 0)), int(perf.get("raycasts", 0)),
				int(perf.get("signal_cells", 0)), int(perf.get("stress_supports", 0))])


func _on_timer() -> void:
	if not connected:
		_try_connect()
		return
	var mv: Array = [0.0, 0.0, 0.0]
	var moving := false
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
	var want_act: bool = auto_box.button_pressed or moving or not queued_tool.is_empty()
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


# ------------------------------------------------------------------------- UI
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


func _spin(parent: Node, label: String, mn: float, mx: float,
		step: float, val: float) -> SpinBox:
	var row := HBoxContainer.new()
	parent.add_child(row)
	_label(row, label)
	var s := SpinBox.new()
	s.min_value = mn
	s.max_value = mx
	s.step = step
	s.value = val
	s.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(s)
	return s


func _build_ui() -> void:
	var layer := CanvasLayer.new()
	add_child(layer)
	var margin := MarginContainer.new()
	margin.set_anchors_preset(Control.PRESET_FULL_RECT)
	margin.add_theme_constant_override("margin_left", 10)
	margin.add_theme_constant_override("margin_right", 10)
	margin.add_theme_constant_override("margin_top", 8)
	margin.add_theme_constant_override("margin_bottom", 8)
	layer.add_child(margin)
	var root := VBoxContainer.new()
	root.add_theme_constant_override("separation", 8)
	margin.add_child(root)

	# ---- top bar
	var top := PanelContainer.new()
	root.add_child(top)
	var th := HBoxContainer.new()
	th.add_theme_constant_override("separation", 8)
	top.add_child(th)
	_label(th, "NEXUS WORLD — Live Trunk", 20, Color(1.0, 0.85, 0.4))
	status_label = _label(th, "Connecting…")
	status_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	seed_spin = _spin(th, "Seed", 0, 999999, 1, 42)
	_button(th, "Reset", _on_reset)
	_button(th, "Step", _on_step1)
	_button(th, "Step ×60", _on_step60)
	auto_box = CheckBox.new()
	auto_box.text = "Auto-run"
	th.add_child(auto_box)

	# ---- main row: left panel | 3D spacer | right panel
	var main_row := HBoxContainer.new()
	main_row.add_theme_constant_override("separation", 8)
	main_row.size_flags_vertical = Control.SIZE_EXPAND_FILL
	root.add_child(main_row)

	var left_panel := PanelContainer.new()
	left_panel.custom_minimum_size = Vector2(308, 0)
	main_row.add_child(left_panel)
	var left_scroll := ScrollContainer.new()
	left_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	left_panel.add_child(left_scroll)
	var left := VBoxContainer.new()
	left.custom_minimum_size = Vector2(288, 0)
	left.add_theme_constant_override("separation", 6)
	left_scroll.add_child(left)

	var center := Control.new()
	center.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	center.size_flags_vertical = Control.SIZE_EXPAND_FILL
	center.mouse_filter = Control.MOUSE_FILTER_IGNORE
	main_row.add_child(center)

	var right_panel := PanelContainer.new()
	right_panel.custom_minimum_size = Vector2(292, 0)
	main_row.add_child(right_panel)
	var right := VBoxContainer.new()
	right.add_theme_constant_override("separation", 6)
	right_panel.add_child(right)

	_build_left_panel(left)
	_build_right_panel(right)


func _build_left_panel(left: VBoxContainer) -> void:
	# Environment
	var env := _section(left, "Environment")
	var wrow := HBoxContainer.new()
	env.add_child(wrow)
	_label(wrow, "Weather")
	weather_opt = OptionButton.new()
	for i in range(WEATHER_NAMES.size()):
		weather_opt.add_item(WEATHER_NAMES[i], i)
	weather_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	wrow.add_child(weather_opt)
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

	# Create objects
	var create := _section(left, "Create Objects (Nexus tools)")
	var mrow := HBoxContainer.new()
	create.add_child(mrow)
	_label(mrow, "Material")
	mat_opt = OptionButton.new()
	for i in range(MATERIAL_NAMES.size()):
		mat_opt.add_item(MATERIAL_NAMES[i], i)
	mat_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mrow.add_child(mat_opt)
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

	# Prototypes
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
	_label(proto, "Capture grabs non-empty voxels in a 5×4×5 box "
		+ "around the agent's feet.", 12, Color(0.7, 0.75, 0.85))


func _build_right_panel(right: VBoxContainer) -> void:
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
	_label(occs, "Camera: right-drag orbit · wheel zoom · WASD + Space move.",
		12, Color(0.7, 0.75, 0.85))


func _add_slider(parent: Node, label: String, mn: float, mx: float,
		step: float, val: float) -> HSlider:
	var row := HBoxContainer.new()
	parent.add_child(row)
	_label(row, label)
	var s := HSlider.new()
	s.min_value = mn
	s.max_value = mx
	s.step = step
	s.value = val
	s.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_child(s)
	return s


# ------------------------------------------------------------------ handlers
func _on_slice_changed(_v: float) -> void:
	var bits: String = str(last_status.get("occ_bits", ""))
	if bits.length() == 4096:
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


func _tool_button(parent: Node, text: String, op: int) -> Button:
	var b := Button.new()
	b.text = text
	b.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	b.pressed.connect(_on_tool_pressed.bind(op))
	parent.add_child(b)
	return b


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
	# fire it immediately rather than waiting for the next timer tick
	var act: Dictionary = {"cmd": "act", "move": [0, 0, 0], "look": [0, 0],
		"tool_op": op, "tool_param": tp,
		"signal_out": 1 if op == TOOL_WIRE_SIGNAL else 0}
	queued_tool = {}
	_send(act)


func _on_stamp_prototype() -> void:
	var idx: int = proto_opt.selected
	if idx < 0 or idx >= proto_names.size():
		status_label.text = "No prototype selected (waiting for bridge list…)"
		return
	_send({"cmd": "apply_prototype", "name": proto_names[idx]})


func _on_capture_prototype() -> void:
	var nm: String = proto_name_edit.text.strip_edges()
	if nm.is_empty():
		status_label.text = "Enter a prototype name first."
		return
	_send({"cmd": "save_prototype", "name": nm})


func _on_delete_prototype() -> void:
	var idx: int = proto_opt.selected
	if idx < 0 or idx >= proto_names.size():
		return
	_send({"cmd": "delete_prototype", "name": proto_names[idx]})


func _on_export_glb() -> void:
	_send({"cmd": "export"})
