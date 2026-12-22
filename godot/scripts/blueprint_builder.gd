class_name BlueprintBuilder
extends RefCounted
## Turns assembly blueprints into live EditorObject assemblies
## (Phase 4). Two input forms:
##   * structured: {"op":"assemble", "name":..., "base":{...},
##       "components":[{tech, params, offset}], "extra_objects":[...]}
##   * natural language: parse_text() compiles sentences like
##       "build a drone with four 600N thrusters wired to a PID
##        stabilizer and a proximity sensor"
##     into the structured form (deterministic subset parser —
##     numbers, counts, sides, tech keywords, materials).
## build_assembly() validates/clamps params against each component's
## Inspector schema, so bad AI output degrades to errors, not crashes.

const COLOR_WORDS := {
	"red": [0.85, 0.2, 0.15, 1.0], "orange": [0.9, 0.5, 0.15, 1.0],
	"yellow": [0.95, 0.85, 0.2, 1.0], "green": [0.25, 0.8, 0.3, 1.0],
	"blue": [0.2, 0.45, 0.95, 1.0], "purple": [0.65, 0.35, 0.95, 1.0],
	"brown": [0.5, 0.33, 0.18, 1.0], "wood": [0.55, 0.38, 0.22, 1.0],
	"gray": [0.55, 0.55, 0.6, 1.0], "grey": [0.55, 0.55, 0.6, 1.0],
	"silver": [0.8, 0.82, 0.88, 1.0], "black": [0.12, 0.12, 0.14, 1.0],
	"white": [0.95, 0.95, 0.97, 1.0],
}
const MESH_WORDS := {
	"sphere": "sphere", "ball": "sphere", "orb": "sphere",
	"cylinder": "cylinder", "canister": "cylinder", "tank": "cylinder",
	"capsule": "capsule", "torus": "torus", "donut": "torus",
	"ring": "torus",
}


static func build_assembly(parent: Node, bp: Dictionary, base_pos: Vector3,
		uid_prefix: String) -> Dictionary:
	var errors: Array = []
	var roots: Array = []
	var base_v = bp.get("base", {})
	var base_spec: Dictionary = base_v as Dictionary if base_v is Dictionary else {}
	var mesh := str(base_spec.get("mesh", "box"))
	if not ["box", "sphere", "cylinder", "capsule", "torus"].has(mesh):
		errors.append("unknown base mesh '%s' (using box)" % mesh)
		mesh = "box"
	var half := Vector3(0.6, 0.15, 0.6)
	var size := _size_for(mesh, base_spec.get("size", null))
	if mesh == "box":
		half = EditorFactory.arr3(size.get("size", [1.2, 0.3, 1.2]),
				Vector3.ONE) * 0.5
	var comp_dicts: Array = []
	var comps = bp.get("components", [])
	if comps is Array:
		for cv in (comps as Array):
			if not (cv is Dictionary):
				continue
			var cd: Dictionary = (cv as Dictionary).duplicate(true)
			var tech := str(cd.get("tech", ""))
			if not EditorFactory.TECH_IDS.has(tech):
				errors.append("unknown tech '%s' skipped" % tech)
				continue
			var prm_v = cd.get("params", {})
			cd["params"] = _clamp_params(tech,
					prm_v as Dictionary if prm_v is Dictionary else {})
			comp_dicts.append(cd)
	elif comps != null:
		errors.append("'components' must be an array")
	var base := {
		"id": uid_prefix + "base",
		"name": str(base_spec.get("name", bp.get("name", "Assembly"))),
		"dimension": int(base_spec.get("dimension", 3)),
		"kind": mesh,
		"workplane": str(base_spec.get("workplane", "XZ")),
		"size": size,
		"transform": {
			"pos": [base_pos.x, base_pos.y, base_pos.z],
			"rot_deg": base_spec.get("rot_deg", [0, 0, 0]),
			"scale": base_spec.get("scale", [1, 1, 1]),
		},
		"material": base_spec.get("material",
				{"albedo": [0.78, 0.36, 0.24, 1.0], "roughness": 0.45,
				"metallic": 0.15}),
		"physics": base_spec.get("physics",
				{"mass": 2.0, "friction": 0.6, "bounce": 0.1}),
		"components": comp_dicts,
	}
	var base_obj := EditorFactory.create_primitive(parent, base)
	roots.append(base_obj)
	var extras = bp.get("extra_objects", [])
	if extras is Array:
		var ei := 0
		for ev in (extras as Array):
			if not (ev is Dictionary):
				continue
			var ed: Dictionary = ev as Dictionary
			var emesh := str(ed.get("mesh", "box"))
			if not ["box", "sphere", "cylinder", "capsule", "torus"].has(emesh):
				errors.append("extra_objects[%d]: unknown mesh '%s' (using box)"
						% [ei, emesh])
				emesh = "box"
			var eoff := EditorFactory.arr3(ed.get("offset", [0, 1, 0]),
					Vector3(0, 1, 0))
			var eobj := EditorFactory.create_primitive(parent, {
				"id": "%sx%d" % [uid_prefix, ei],
				"name": str(ed.get("name", "Extra %d" % ei)),
				"dimension": int(ed.get("dimension", 3)),
				"kind": emesh,
				"size": _size_for(emesh, ed.get("size", null)),
				"transform": {"pos": [base_pos.x + eoff.x,
						base_pos.y + eoff.y, base_pos.z + eoff.z],
						"rot_deg": ed.get("rot_deg", [0, 0, 0]),
						"scale": ed.get("scale", [1, 1, 1])},
				"material": ed.get("material",
						{"albedo": [0.7, 0.7, 0.75, 1.0],
						"roughness": 0.5, "metallic": 0.2}),
				"physics": ed.get("physics", {"mass": 0.5}),
				"components": ed.get("components", []),
			})
			roots.append(eobj)
			ei += 1
	EditorFactory.link_components(roots)
	return {"ok": errors.is_empty(), "errors": errors, "roots": roots}


static func _is_num(v) -> bool:
	return typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT


static func _size_for(mesh: String, size_val) -> Dictionary:
	var def := EditorFactory.default_size(mesh)
	if size_val is Dictionary:
		var d: Dictionary = (size_val as Dictionary).duplicate(true)
		for k in def.keys():
			if not d.has(k):
				d[k] = def[k]
		return d
	if size_val is Array:
		var a: Array = size_val as Array
		match mesh:
			"box":
				if a.size() >= 3:
					return {"size": [float(a[0]), float(a[1]), float(a[2])]}
			"sphere":
				if a.size() >= 1:
					return {"radius": absf(float(a[0]))}
			"cylinder":
				if a.size() >= 2:
					var r := absf(float(a[0]))
					return {"top_radius": r, "bottom_radius": r,
							"height": absf(float(a[1]))}
			"capsule":
				if a.size() >= 2:
					return {"radius": absf(float(a[0])),
							"height": absf(float(a[1]))}
			"torus":
				if a.size() >= 2:
					return {"inner_radius": absf(float(a[0])),
							"outer_radius": maxf(absf(float(a[1])),
									absf(float(a[0])) + 0.05)}
		return def
	if _is_num(size_val):
		var f := absf(float(size_val))
		match mesh:
			"sphere":
				return {"radius": f}
			"box":
				return {"size": [f, f, f]}
			"cylinder":
				return {"top_radius": f * 0.5, "bottom_radius": f * 0.5,
						"height": f}
			"capsule":
				return {"radius": f * 0.3, "height": f}
			"torus":
				return {"inner_radius": f * 0.3, "outer_radius": f * 0.5}
	return def


static func _clamp_params(tech_id: String, params: Dictionary) -> Dictionary:
	var tc := EditorFactory.make_component(tech_id, {})
	if tc == null:
		return params.duplicate(true)
	var out: Dictionary = params.duplicate(true)
	for dv in tc.param_defs():
		var d: Dictionary = dv as Dictionary
		var pname := str(d.get("name", ""))
		if pname == "" or pname == "link_object_name":
			continue
		var dtype := str(d.get("type", "float"))
		if not out.has(pname):
			continue
		var v = out[pname]
		match dtype:
			"float":
				if _is_num(v):
					out[pname] = clampf(float(v), float(d.get("min", 0.0)),
							float(d.get("max", 0.0))) \
							if float(d.get("max", 0.0)) > float(d.get("min", 0.0)) \
							else float(v)
			"bool":
				out[pname] = bool(v)
			"enum":
				var opts: Array = d.get("options", []) as Array
				if not opts.has(str(v)):
					out[pname] = d.get("default", str(v))
			"vec3":
				var vv := EditorFactory.arr3(v, Vector3.ZERO)
				var lo := float(d.get("min", -1.0))
				var hi := float(d.get("max", 1.0))
				vv = Vector3(clampf(vv.x, lo, hi), clampf(vv.y, lo, hi),
						clampf(vv.z, lo, hi))
				out[pname] = [vv.x, vv.y, vv.z]
	tc.free()
	return out


# ------------------------------------------------------- natural language
static func parse_text(text: String) -> Dictionary:
	var lower := text.to_lower()
	if lower.contains("quadcopter") or lower.contains("drone") \
			or lower.contains("quad copter"):
		return _apply_text_overrides(preset("quadcopter"), lower)
	if lower.contains("rover") or lower.contains("buggy"):
		return _apply_text_overrides(preset("rover"), lower)
	if lower.contains("station") or lower.contains("satellite"):
		return _apply_text_overrides(preset("station"), lower)
	var name := _design_name(text)
	var mesh := "box"
	for word in MESH_WORDS.keys():
		if lower.contains(str(word)):
			mesh = str(MESH_WORDS[word])
			break
	var size_val = null
	var dims := RegEx.create_from_string(
			"(\\d+(?:\\.\\d+)?)\\s*[x×*]\\s*(\\d+(?:\\.\\d+)?)\\s*[x×*]\\s*(\\d+(?:\\.\\d+)?)").search(lower)
	if dims != null:
		size_val = [float(dims.get_string(1)), float(dims.get_string(2)),
				float(dims.get_string(3))]
	elif mesh == "sphere":
		var rm := RegEx.create_from_string(
				"radius\\s*(?:of\\s*)?(\\d+(?:\\.\\d+)?)").search(lower)
		if rm != null:
			size_val = absf(float(rm.get_string(1)))
	var size := _size_for(mesh, size_val)
	var half := Vector3(0.6, 0.15, 0.6)
	if mesh == "box":
		half = EditorFactory.arr3(size.get("size", [1.2, 0.3, 1.2]),
				Vector3.ONE) * 0.5
	elif mesh == "sphere":
		half = Vector3.ONE * float(size.get("radius", 0.6))
	var material := _material_from_text(lower)
	var volume := 1.0
	if mesh == "box":
		volume = maxf(half.x * 2.0 * half.y * 2.0 * half.z * 2.0, 0.05)
	var mass := clampf(volume * 2.0, 0.5, 25.0)
	if lower.contains("heavy"):
		mass = 20.0
	elif lower.contains("light") or lower.contains("lightweight"):
		mass = 0.5
	var bp := {
		"op": "assemble",
		"name": name,
		"base": {
			"mesh": mesh,
			"size": size,
			"material": material,
			"physics": {"mass": mass, "friction": 0.6, "bounce": 0.1},
		},
		"components": [],
		"extra_objects": [],
	}
	var comps: Array = bp["components"] as Array
	var thruster_n := 0.0
	var tm := RegEx.create_from_string(
			"(\\d+(?:\\.\\d+)?)\\s*n\\b").search(lower)
	if tm != null:
		thruster_n = float(tm.get_string(1))
	var has_pid := lower.contains("pid") or lower.contains("stabil")
	var has_sensor := lower.contains("sensor") or lower.contains("proxim") \
			or lower.contains("detect")
	var has_gate := lower.contains("logic gate") \
			or RegEx.create_from_string("\\b(and|or|not|xor)\\s+gate\\b").search(lower) != null
	if lower.contains("thruster") or lower.contains("jet") \
			or lower.contains("propel") or lower.contains("rocket"):
		var count := _nearby_count(lower, "thruster")
		if count <= 0:
			count = _nearby_count(lower, "jet")
		var setup := _thruster_setup(lower, count, half)
		for s_v in setup:
			var s: Dictionary = s_v as Dictionary
			var off: Vector3 = s["offset"] as Vector3
			var dir: Vector3 = s["dir"] as Vector3
			comps.append({
				"tech": "thruster",
				"params": {
					"thrust_n": thruster_n if thruster_n > 0.0 else 400.0,
					"level": 1.0,
					"dir": [dir.x, dir.y, dir.z],
					"link_pid": has_pid,
					"gate_linked": has_gate,
				},
				"offset": [off.x, off.y, off.z],
			})
	if has_pid:
		comps.append({
			"tech": "pid_stabilizer",
			"params": {"kp": 2.0, "kd": 0.8},
			"offset": [0.0, half.y + 0.28, 0.0],
		})
	if has_sensor:
		var sr := 6.0
		var sm := RegEx.create_from_string(
				"within\\s*(\\d+(?:\\.\\d+)?)\\s*m").search(lower)
		if sm != null:
			sr = float(sm.get_string(1))
		comps.append({
			"tech": "proximity_sensor",
			"params": {"radius": sr},
			"offset": [0.0, half.y + 0.35, 0.0],
		})
	if has_gate:
		var gate := "AND"
		var gm := RegEx.create_from_string(
				"\\b(and|or|not|xor)\\b[^.]{0,12}gate").search(lower)
		if gm != null:
			gate = gm.get_string(1).to_upper()
		comps.append({
			"tech": "logic_gate",
			"params": {"gate": gate, "in_a": 1.0, "in_b": 1.0},
			"offset": [half.x * 0.6, half.y + 0.2, half.z * 0.6],
		})
	if lower.contains("force field") or lower.contains("shield") \
			or lower.contains("repulsor"):
		var strength := 800.0
		var fm := RegEx.create_from_string(
				"(\\d+(?:\\.\\d+)?)\\s*n").search(lower)
		if fm != null and thruster_n <= 0.0:
			strength = float(fm.get_string(1))
		comps.append({
			"tech": "force_field_emitter",
			"params": {"radius": 5.0, "strength_n": strength,
					"mode": "repel"},
			"offset": [0.0, half.y + 0.4, 0.0],
		})
	if lower.contains("hinge") or lower.contains("joint") \
			or lower.contains("wheel") or lower.contains("motor"):
		var hcount := _nearby_count(lower, "wheel")
		if hcount <= 0:
			hcount = _nearby_count(lower, "hinge")
		if hcount <= 0:
			hcount = 2
		var torque := 300.0
		var hm := RegEx.create_from_string(
				"(\\d+(?:\\.\\d+)?)\\s*nm").search(lower)
		if hm != null:
			torque = float(hm.get_string(1))
		var amps := _hinge_offsets(hcount, half)
		for off_v in amps:
			var off: Vector3 = off_v as Vector3
			comps.append({
				"tech": "hinge_actuator",
				"params": {"torque_nm": torque, "axis": [1, 0, 0]},
				"offset": [off.x, off.y, off.z],
			})
	if lower.contains("conduit") or lower.contains("power cable") \
			or (lower.contains("wire") and (lower.contains("energy")
					or lower.contains("power") or lower.contains("battery"))):
		var batt_name := name + " Battery"
		var link_name := ""
		if lower.contains("battery") or lower.contains("power"):
			link_name = batt_name
			(bp["extra_objects"] as Array).append({
				"mesh": "box",
				"size": {"size": [0.7, 0.3, 0.7]},
				"name": batt_name,
				"offset": [0.0, half.y + 0.32, half.z * 0.5],
				"material": {"albedo": [0.25, 0.5, 0.3, 1.0],
						"roughness": 0.4, "metallic": 0.3},
				"physics": {"mass": 1.5},
			})
		comps.append({
			"tech": "energy_conduit",
			"params": {"capacity_j_s": 300.0,
					"link_object_name": link_name},
			"offset": [half.x * 0.5, half.y + 0.2, 0.0],
		})
	return bp


static func _apply_text_overrides(bp: Dictionary, lower: String) -> Dictionary:
	var out: Dictionary = bp.duplicate(true)
	var tm := RegEx.create_from_string(
			"(\\d+(?:\\.\\d+)?)\\s*n\\b").search(lower)
	if tm != null:
		var n := float(tm.get_string(1))
		for cv in (out.get("components", []) as Array):
			var cd: Dictionary = cv as Dictionary
			if str(cd.get("tech", "")) == "thruster":
				(cd["params"] as Dictionary)["thrust_n"] = n
	return out


static func _design_name(text: String) -> String:
	var m := RegEx.create_from_string(
			"(?:assemble|build|create|make)\\s+(?:a\\s+|an\\s+|the\\s+)?([a-z][a-z0-9 _-]{1,28})").search(text.to_lower())
	if m != null:
		var nm := m.get_string(1).strip_edges()
		var cut := nm.find(" with")
		if cut > 0:
			nm = nm.substr(0, cut).strip_edges()
		var cut2 := nm.find(" and")
		if cut2 > 0:
			nm = nm.substr(0, cut2).strip_edges()
		if nm.length() > 1:
			return nm.capitalize()
	return "Assembly"


static func _count_word(w: String) -> int:
	match w:
		"one":
			return 1
		"two":
			return 2
		"three":
			return 3
		"four":
			return 4
		"five":
			return 5
		"six":
			return 6
		"seven":
			return 7
		"eight":
			return 8
	return 0


static func _nearby_count(text: String, keyword: String) -> int:
	var pos := text.find(keyword)
	if pos < 0:
		return 0
	var start := maxi(0, pos - 36)
	var window := text.substr(start, pos - start)
	if window.contains("pair"):
		return 2
	var m := RegEx.create_from_string("\\b(\\d+)\\b").search(window)
	if m != null:
		return int(m.get_string(1))
	for w in ["one", "two", "three", "four", "five", "six", "seven", "eight"]:
		if window.contains(" " + str(w) + " "):
			return _count_word(str(w))
	return 0


static func _thruster_setup(lower: String, count: int, half: Vector3) -> Array:
	var side := "lift"
	if lower.contains("rear") or lower.contains("back"):
		side = "rear"
	elif lower.contains("front"):
		side = "front"
	elif lower.contains("left"):
		side = "left"
	elif lower.contains("right"):
		side = "right"
	elif lower.contains("bottom") or lower.contains("under"):
		side = "bottom"
	if count <= 0:
		count = 4 if side == "lift" or side == "bottom" else 2
	var out: Array = []
	match side:
		"rear":
			for i in range(count):
				var t := 0.0 if count == 1 else -1.0 + 2.0 * float(i) / float(count - 1)
				out.append({"offset": Vector3(t * half.x * 0.8, 0.0, half.z + 0.06),
						"dir": Vector3(0, 0, -1)})
		"front":
			for i in range(count):
				var t := 0.0 if count == 1 else -1.0 + 2.0 * float(i) / float(count - 1)
				out.append({"offset": Vector3(t * half.x * 0.8, 0.0, -half.z - 0.06),
						"dir": Vector3(0, 0, 1)})
		"left":
			for i in range(count):
				var t := 0.0 if count == 1 else -1.0 + 2.0 * float(i) / float(count - 1)
				out.append({"offset": Vector3(-half.x - 0.06, 0.0, t * half.z * 0.8),
						"dir": Vector3(1, 0, 0)})
		"right":
			for i in range(count):
				var t := 0.0 if count == 1 else -1.0 + 2.0 * float(i) / float(count - 1)
				out.append({"offset": Vector3(half.x + 0.06, 0.0, t * half.z * 0.8),
						"dir": Vector3(-1, 0, 0)})
		"bottom":
			for i in range(count):
				var a := TAU * float(i) / float(maxi(count, 1)) + PI * 0.25
				out.append({"offset": Vector3(cos(a) * half.x * 0.85,
						-half.y - 0.08, sin(a) * half.z * 0.85),
						"dir": Vector3(0, -1, 0)})
		_:
			for i in range(count):
				var a := TAU * float(i) / float(maxi(count, 1)) + PI * 0.25
				out.append({"offset": Vector3(cos(a) * half.x * 0.85,
						half.y + 0.08, sin(a) * half.z * 0.85),
						"dir": Vector3(0, 1, 0)})
	return out


static func _hinge_offsets(count: int, half: Vector3) -> Array:
	var out: Array = []
	if count == 4:
		out = [
			Vector3(-half.x - 0.12, -half.y * 0.2, -half.z * 0.62),
			Vector3(half.x + 0.12, -half.y * 0.2, -half.z * 0.62),
			Vector3(-half.x - 0.12, -half.y * 0.2, half.z * 0.62),
			Vector3(half.x + 0.12, -half.y * 0.2, half.z * 0.62),
		]
	else:
		for i in range(count):
			var t := 0.0 if count == 1 else -1.0 + 2.0 * float(i) / float(count - 1)
			var sx := -1.0 if i % 2 == 0 else 1.0
			out.append(Vector3(sx * (half.x + 0.12), -half.y * 0.2,
					t * half.z * 0.62))
	return out


static func _material_from_text(lower: String) -> Dictionary:
	var albedo: Array = [0.78, 0.36, 0.24, 1.0]
	for word in COLOR_WORDS.keys():
		if lower.contains(str(word)):
			albedo = (COLOR_WORDS[word] as Array).duplicate()
			break
	var rough := 0.45
	var metal := 0.15
	if lower.contains("wood") or lower.contains("timber"):
		rough = 0.85
		metal = 0.0
	elif lower.contains("metal") or lower.contains("steel") \
			or lower.contains("silver") or lower.contains("chrome"):
		metal = 0.85
		rough = 0.3
	if lower.contains("matte"):
		rough = 0.95
	elif lower.contains("gloss") or lower.contains("shiny") \
			or lower.contains("polished"):
		rough = 0.12
	return {"albedo": albedo, "roughness": rough, "metallic": metal}


# ------------------------------------------------------------------ presets
static func preset(kind: String) -> Dictionary:
	match kind:
		"quadcopter":
			var comps: Array = []
			for sx in [-0.62, 0.62]:
				for sz in [-0.62, 0.62]:
					comps.append({
						"tech": "thruster",
						"params": {"thrust_n": 600.0, "level": 1.0,
								"dir": [0, 1, 0], "link_pid": true},
						"offset": [sx, 0.2, sz],
					})
			comps.append({"tech": "pid_stabilizer",
					"params": {"kp": 2.2, "kd": 0.9},
					"offset": [0.0, 0.32, 0.0]})
			comps.append({"tech": "proximity_sensor",
					"params": {"radius": 8.0}, "offset": [0.0, 0.4, 0.0]})
			return {
				"op": "assemble", "name": "Quadcopter",
				"base": {"mesh": "box", "size": {"size": [1.4, 0.25, 1.4]},
						"material": {"albedo": [0.9, 0.5, 0.15, 1.0],
								"roughness": 0.35, "metallic": 0.4},
						"physics": {"mass": 3.0, "friction": 0.5,
								"bounce": 0.2}},
				"components": comps,
				"extra_objects": [{
					"mesh": "sphere", "size": {"radius": 0.3},
					"name": "Canopy", "offset": [0.0, 0.35, -0.2],
					"material": {"albedo": [0.25, 0.45, 0.95, 1.0],
							"roughness": 0.15, "metallic": 0.1},
					"physics": {"mass": 0.3},
				}],
			}
		"rover":
			var rcomps: Array = []
			var hoffs := _hinge_offsets(4, Vector3(0.8, 0.25, 1.1))
			for off_v in hoffs:
				var off: Vector3 = off_v as Vector3
				rcomps.append({
					"tech": "hinge_actuator",
					"params": {"torque_nm": 450.0, "axis": [1, 0, 0]},
					"offset": [off.x, off.y, off.z],
				})
			rcomps.append({"tech": "proximity_sensor",
					"params": {"radius": 7.0}, "offset": [0.0, 0.5, -1.0]})
			rcomps.append({"tech": "energy_conduit",
					"params": {"capacity_j_s": 400.0,
							"link_object_name": "Rover Battery"},
					"offset": [0.4, 0.45, 0.6]})
			return {
				"op": "assemble", "name": "Rover",
				"base": {"mesh": "box", "size": {"size": [1.6, 0.5, 2.2]},
						"material": {"albedo": [0.3, 0.55, 0.35, 1.0],
								"roughness": 0.5, "metallic": 0.3},
						"physics": {"mass": 8.0, "friction": 0.8,
								"bounce": 0.1}},
				"components": rcomps,
				"extra_objects": [{
					"mesh": "box", "size": {"size": [0.7, 0.3, 0.7]},
					"name": "Rover Battery", "offset": [0.0, 0.45, 0.6],
					"material": {"albedo": [0.25, 0.5, 0.3, 1.0],
							"roughness": 0.4, "metallic": 0.3},
					"physics": {"mass": 1.5},
				}],
			}
		"station":
			return {
				"op": "assemble", "name": "Station",
				"base": {"mesh": "torus",
						"size": {"inner_radius": 0.8, "outer_radius": 1.6},
						"material": {"albedo": [0.8, 0.82, 0.88, 1.0],
								"roughness": 0.3, "metallic": 0.85},
						"physics": {"mass": 50.0, "friction": 0.5,
								"bounce": 0.2, "static": true}},
				"components": [
					{"tech": "proximity_sensor",
							"params": {"radius": 10.0},
							"offset": [0.0, 0.4, 0.0]},
					{"tech": "force_field_emitter",
							"params": {"radius": 6.0, "strength_n": 1200.0,
									"mode": "repel"},
							"offset": [0.0, 0.5, 0.0]},
					{"tech": "logic_gate",
							"params": {"gate": "AND", "in_a": 1.0, "in_b": 1.0},
							"offset": [1.2, 0.3, 0.0]},
					{"tech": "energy_conduit",
							"params": {"capacity_j_s": 500.0,
									"link_object_name": "Station Core"},
							"offset": [-1.2, 0.3, 0.0]},
				],
				"extra_objects": [{
					"mesh": "sphere", "size": {"radius": 0.5},
					"name": "Station Core", "offset": [0.0, 0.0, 0.0],
					"material": {"albedo": [0.45, 0.75, 1.0, 1.0],
							"roughness": 0.2, "metallic": 0.2},
					"physics": {"mass": 5.0, "static": true},
				}],
			}
	return {}
