class_name SceneSerializer
extends RefCounted
## Scene schema ("nexus_scene" v1.0) + strict validation (Phase 3).
##
## Every editor object serializes to a plain dictionary; validate()
## checks structure, types and ranges and returns a list of human /
## AI-readable error strings (empty = valid). Main refuses to apply
## invalid data, so malformed AI output can never crash the stage.

const SCHEMA := "nexus_scene"
const VERSION := "1.0"
const KINDS := ["box", "sphere", "cylinder", "capsule", "torus",
		"hyper4d", "imported", "nexus_prototype"]
const TECHS := ["thruster", "hinge_actuator", "proximity_sensor",
		"force_field_emitter", "energy_conduit", "logic_gate",
		"pid_stabilizer"]
const HYPER_PRESETS := ["tesseract", "5-cell", "16-cell", "hypersphere"]

const TECH_RANGES := {
	"thruster": {"thrust_n": [0.0, 5000.0], "level": [0.0, 1.0],
			"energy_per_n_s": [0.0, 1.0]},
	"hinge_actuator": {"torque_nm": [-5000.0, 5000.0],
			"osc_hz": [0.05, 10.0], "energy_per_nm_s": [0.0, 1.0]},
	"proximity_sensor": {"radius": [0.5, 100.0]},
	"force_field_emitter": {"radius": [0.5, 60.0],
			"strength_n": [0.0, 20000.0], "energy_per_ns": [0.0, 5.0]},
	"energy_conduit": {"capacity_j_s": [0.0, 10000.0]},
	"logic_gate": {"in_a": [0.0, 1.0], "in_b": [0.0, 1.0]},
	"pid_stabilizer": {"kp": [0.0, 10.0], "kd": [0.0, 10.0],
			"energy_j_s": [0.0, 100.0]},
}


static func scene_to_dict(objects: Array) -> Dictionary:
	var arr: Array = []
	for ov in objects:
		var o := ov as EditorObject
		if o != null:
			arr.append(o.to_dict())
	return {"schema": SCHEMA, "version": VERSION, "objects": arr}


static func dumps(objects: Array) -> String:
	return JSON.stringify(scene_to_dict(objects), "\t")


static func validate(data) -> Array:
	var errs: Array = []
	if typeof(data) != TYPE_DICTIONARY:
		return ["scene root must be a JSON object"]
	var d: Dictionary = data as Dictionary
	if str(d.get("schema", "")) != SCHEMA:
		errs.append("missing or invalid 'schema' (expected '%s')" % SCHEMA)
	if typeof(d.get("version", null)) != TYPE_STRING:
		errs.append("'version' must be a string like \"1.0\"")
	var objs = d.get("objects", null)
	if typeof(objs) != TYPE_ARRAY:
		errs.append("'objects' must be an array")
		return errs
	var seen: Dictionary = {}
	var index := 0
	for ov in (objs as Array):
		_validate_object(ov, index, seen, errs)
		index += 1
	return errs


static func _is_num(v) -> bool:
	return typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT


static func _is_finite_num(v) -> bool:
	return _is_num(v) and is_finite(float(v))


static func _check_vec3(v, label: String, errs: Array) -> void:
	if typeof(v) != TYPE_ARRAY:
		errs.append("%s must be an array of 3 numbers" % label)
		return
	var a: Array = v as Array
	if a.size() != 3:
		errs.append("%s must have exactly 3 components" % label)
		return
	for i in range(3):
		if not _is_finite_num(a[i]):
			errs.append("%s[%d] must be a finite number" % [label, i])


static func _check_range(v, lo: float, hi: float, label: String,
		errs: Array) -> void:
	if not _is_finite_num(v):
		errs.append("%s must be a finite number" % label)
		return
	var f := float(v)
	if f < lo or f > hi:
		errs.append("%s = %s is outside [%s, %s]" % [label, str(f), str(lo), str(hi)])


static func _validate_object(ov, index: int, seen: Dictionary,
		errs: Array) -> void:
	var pfx := "objects[%d]" % index
	if typeof(ov) != TYPE_DICTIONARY:
		errs.append("%s must be an object" % pfx)
		return
	var o: Dictionary = ov as Dictionary
	var oid = o.get("id", null)
	if typeof(oid) != TYPE_STRING or str(oid).is_empty():
		errs.append("%s.id must be a non-empty string" % pfx)
	else:
		if seen.has(str(oid)):
			errs.append("%s.id '%s' is duplicated" % [pfx, str(oid)])
		seen[str(oid)] = true
		pfx = "%s ('%s')" % [pfx, str(oid)]
	if o.has("name") and typeof(o.get("name")) != TYPE_STRING:
		errs.append("%s.name must be a string" % pfx)
	if o.has("dimension"):
		var dim = o.get("dimension")
		if not _is_num(dim) or int(dim) < 2 or int(dim) > 4:
			errs.append("%s.dimension must be 2, 3 or 4" % pfx)
	var kind := str(o.get("kind", "box"))
	if not KINDS.has(kind):
		errs.append("%s.kind '%s' is not one of %s" % [pfx, kind, str(KINDS)])
	var tr = o.get("transform", null)
	if tr != null:
		if typeof(tr) != TYPE_DICTIONARY:
			errs.append("%s.transform must be an object" % pfx)
		else:
			var td: Dictionary = tr as Dictionary
			if td.has("pos"):
				_check_vec3(td.get("pos"), pfx + ".transform.pos", errs)
			if td.has("rot_deg"):
				_check_vec3(td.get("rot_deg"), pfx + ".transform.rot_deg", errs)
			if td.has("scale"):
				_check_vec3(td.get("scale"), pfx + ".transform.scale", errs)
				var sc: Array = td.get("scale") as Array
				if sc.size() == 3:
					for i in range(3):
						if _is_finite_num(sc[i]) and absf(float(sc[i])) < 0.001:
							errs.append("%s.transform.scale[%d] must be non-zero" % [pfx, i])
	var md = o.get("material", null)
	if md != null and typeof(md) == TYPE_DICTIONARY:
		var mdd: Dictionary = md as Dictionary
		if mdd.has("albedo"):
			var alb = mdd.get("albedo")
			if typeof(alb) != TYPE_ARRAY or (alb as Array).size() < 3 \
					or (alb as Array).size() > 4:
				errs.append("%s.material.albedo must be an array of 3-4 numbers" % pfx)
			else:
				var aa: Array = alb as Array
				for i in range(aa.size()):
					_check_range(aa[i], 0.0, 1.0,
							"%s.material.albedo[%d]" % [pfx, i], errs)
		if mdd.has("roughness"):
			_check_range(mdd.get("roughness"), 0.0, 1.0,
					pfx + ".material.roughness", errs)
		if mdd.has("metallic"):
			_check_range(mdd.get("metallic"), 0.0, 1.0,
					pfx + ".material.metallic", errs)
	var ph = o.get("physics", null)
	if ph != null and typeof(ph) == TYPE_DICTIONARY:
		var phd: Dictionary = ph as Dictionary
		if phd.has("mass"):
			_check_range(phd.get("mass"), 0.0001, 1000000.0,
					pfx + ".physics.mass", errs)
		if phd.has("friction"):
			_check_range(phd.get("friction"), 0.0, 10.0,
					pfx + ".physics.friction", errs)
		if phd.has("bounce"):
			_check_range(phd.get("bounce"), 0.0, 1.0,
					pfx + ".physics.bounce", errs)
	if kind == "hyper4d":
		var hd = o.get("hyper", null)
		if hd != null and typeof(hd) == TYPE_DICTIONARY:
			var preset := str((hd as Dictionary).get("preset", "tesseract"))
			if not HYPER_PRESETS.has(preset):
				errs.append("%s.hyper.preset '%s' not in %s"
						% [pfx, preset, str(HYPER_PRESETS)])
	var cells = o.get("cells", null)
	if cells != null:
		if typeof(cells) != TYPE_ARRAY:
			errs.append("%s.cells must be an array" % pfx)
		else:
			var ci := 0
			for cv in (cells as Array):
				if typeof(cv) != TYPE_ARRAY or (cv as Array).size() != 4:
					errs.append("%s.cells[%d] must be [x, y, z, mat]" % [pfx, ci])
				else:
					var ca: Array = cv as Array
					for i in range(3):
						if not _is_finite_num(ca[i]):
							errs.append("%s.cells[%d][%d] must be a finite number"
									% [pfx, ci, i])
					if not _is_finite_num(ca[3]) or int(ca[3]) < 0 or int(ca[3]) > 12:
						errs.append("%s.cells[%d][3] material must be int 0..12"
								% [pfx, ci])
				ci += 1
	_validate_components(o.get("components", []), pfx, errs)


static func _validate_components(comps, pfx: String, errs: Array) -> void:
	if comps == null:
		return
	if typeof(comps) != TYPE_ARRAY:
		errs.append("%s.components must be an array" % pfx)
		return
	var ca: Array = comps as Array
	for i in range(ca.size()):
		var cv = ca[i]
		var cp := "%s.components[%d]" % [pfx, i]
		if typeof(cv) != TYPE_DICTIONARY:
			errs.append("%s must be an object" % cp)
			continue
		var cd: Dictionary = cv as Dictionary
		var tech := str(cd.get("tech", ""))
		if not TECHS.has(tech):
			errs.append("%s.tech '%s' is not one of %s" % [cp, tech, str(TECHS)])
			continue
		var prm = cd.get("params", {})
		if typeof(prm) == TYPE_DICTIONARY:
			var ranges: Dictionary = TECH_RANGES.get(tech, {})
			for k in (prm as Dictionary).keys():
				var key := str(k)
				if ranges.has(key):
					var rr: Array = ranges[key] as Array
					_check_range((prm as Dictionary)[k], float(rr[0]),
							float(rr[1]), "%s.params.%s" % [cp, key], errs)
		if cd.has("offset"):
			_check_vec3(cd.get("offset"), cp + ".offset", errs)
