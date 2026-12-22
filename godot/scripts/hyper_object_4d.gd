class_name HyperObject4D
extends Node3D
## A 4D polytope projected into 3D (Phase 2). Vertices live in
## Vector4 space; six plane rotations (XY XZ XW YZ YW ZW) spin the
## object through the 3D hyperplane; `w_slice` offsets it along W so
## you can watch cross-sections swell and shrink as it passes.
## Projection is the classic perspective divide:
##   s = proj_dist / (proj_dist - w);  (x, y, z) *= s
## matching how a 3D object's near side looms larger than its far side.

var preset: String = "tesseract"
var verts: Array = []  # Array of Vector4
var edges: Array = []  # Array of Vector2i
var faces: Array = []  # Array of Array[int] (polygons, fan-triangulated)
var angles: Dictionary = {"xy": 0.0, "xz": 0.0, "xw": 0.0,
		"yz": 0.0, "yw": 0.0, "zw": 0.0}
var speeds: Dictionary = {"xy": 0.0, "xz": 0.0, "xw": 0.4,
		"yz": 0.0, "yw": 0.7, "zw": 0.3}
var spin_enabled: bool = true
var w_slice: float = 0.0
var proj_dist: float = 2.6
var line_color: Color = Color(0.45, 0.9, 1.0)
var face_color: Color = Color(0.3, 0.6, 1.0, 0.30)

var lines_instance: MeshInstance3D = null
var faces_instance: MeshInstance3D = null


func _ready() -> void:
	_ensure_instances()
	if verts.is_empty():
		load_preset(preset)
	rebuild()


func _process(delta: float) -> void:
	if not spin_enabled:
		return
	var changed := false
	for k in speeds.keys():
		var sp := float(speeds[k])
		if absf(sp) > 1e-6:
			angles[k] = wrapf(float(angles[k]) + sp * delta, -PI, PI)
			changed = true
	if changed:
		rebuild()


func _ensure_instances() -> void:
	if lines_instance == null:
		lines_instance = MeshInstance3D.new()
		lines_instance.name = "HyperLines"
		lines_instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		var lm := StandardMaterial3D.new()
		lm.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		lm.albedo_color = line_color
		lines_instance.material_override = lm
		add_child(lines_instance)
	if faces_instance == null:
		faces_instance = MeshInstance3D.new()
		faces_instance.name = "HyperFaces"
		faces_instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		var fm := StandardMaterial3D.new()
		fm.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		fm.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		fm.cull_mode = BaseMaterial3D.CULL_DISABLED
		fm.albedo_color = face_color
		faces_instance.material_override = fm
		add_child(faces_instance)


func apply_colors() -> void:
	_ensure_instances()
	var lm := lines_instance.material_override as StandardMaterial3D
	if lm != null:
		lm.albedo_color = line_color
	var fm := faces_instance.material_override as StandardMaterial3D
	if fm != null:
		fm.albedo_color = face_color


# ------------------------------------------------------------------ presets
func load_preset(p: String) -> void:
	preset = p
	match p:
		"5-cell":
			_gen_5cell()
		"16-cell":
			_gen_16cell()
		"hypersphere":
			_gen_hypersphere()
		_:
			preset = "tesseract"
			_gen_tesseract()
	rebuild()


func _gen_tesseract() -> void:
	verts.clear()
	edges.clear()
	faces.clear()
	var s := 0.72
	for i in range(16):
		var c: Array = []
		for a in range(4):
			c.append(s if ((i >> a) & 1) == 1 else -s)
		verts.append(Vector4(float(c[0]), float(c[1]), float(c[2]), float(c[3])))
	for i in range(16):
		for j in range(i + 1, 16):
			var x := i ^ j
			var bits := 0
			for a in range(4):
				if ((x >> a) & 1) == 1:
					bits += 1
			if bits == 1:
				edges.append(Vector2i(i, j))
	var axis_pairs := [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]]
	for pair_v in axis_pairs:
		var pair: Array = pair_v as Array
		var a0: int = int(pair[0])
		var a1: int = int(pair[1])
		var others: Array = []
		for a in range(4):
			if a != a0 and a != a1:
				others.append(a)
		for mask in range(4):
			var base := [0, 0, 0, 0]
			base[int(others[0])] = (mask >> 0) & 1
			base[int(others[1])] = (mask >> 1) & 1
			var quad: Array = []
			var combos := [[0, 0], [1, 0], [1, 1], [0, 1]]
			for combo_v in combos:
				var combo: Array = combo_v as Array
				var b: Array = base.duplicate()
				b[a0] = int(combo[0])
				b[a1] = int(combo[1])
				var idx := 0
				for a2 in range(4):
					idx |= int(b[a2]) << a2
				quad.append(idx)
			faces.append(quad)


func _all_pairs_edges_and_triples(n: int, skip_antipodal: bool) -> void:
	edges.clear()
	faces.clear()
	for i in range(n):
		for j in range(i + 1, n):
			if skip_antipodal and (i ^ 1) == j:
				continue
			edges.append(Vector2i(i, j))
	for i in range(n):
		for j in range(i + 1, n):
			if skip_antipodal and (i ^ 1) == j:
				continue
			for k in range(j + 1, n):
				if skip_antipodal and ((i ^ 1) == k or (j ^ 1) == k):
					continue
				faces.append([i, j, k])


func _gen_5cell() -> void:
	verts.clear()
	var k := 1.0 - sqrt(5.0)
	var raw := [
		Vector4(1, 1, 1, 1), Vector4(1, -1, -1, 1),
		Vector4(-1, 1, -1, 1), Vector4(-1, -1, 1, 1),
		Vector4(0, 0, 0, k),
	]
	for v in raw:
		verts.append((v as Vector4) * 0.75)
	_all_pairs_edges_and_triples(5, false)


func _gen_16cell() -> void:
	verts.clear()
	var raw := [
		Vector4(1, 0, 0, 0), Vector4(-1, 0, 0, 0),
		Vector4(0, 1, 0, 0), Vector4(0, -1, 0, 0),
		Vector4(0, 0, 1, 0), Vector4(0, 0, -1, 0),
		Vector4(0, 0, 0, 1), Vector4(0, 0, 0, -1),
	]
	for v in raw:
		verts.append((v as Vector4) * 0.95)
	_all_pairs_edges_and_triples(8, true)


func _gen_hypersphere() -> void:
	verts.clear()
	edges.clear()
	faces.clear()
	var nt := 6
	var np := 10
	var nc := 14
	for it in range(nt + 1):
		var t := PI * float(it) / float(nt)
		for ip in range(np):
			var p := TAU * float(ip) / float(np)
			for ic in range(nc):
				var c := TAU * float(ic) / float(nc)
				var st := sin(t)
				verts.append(Vector4(cos(t), st * cos(p),
						st * sin(p) * cos(c), st * sin(p) * sin(c)) * 0.95)
	for it in range(nt + 1):
		for ip in range(np):
			var ip2 := (ip + 1) % np
			for ic in range(nc):
				var ic2 := (ic + 1) % nc
				var here: int = (it * np + ip) * nc + ic
				edges.append(Vector2i(here, (it * np + ip2) * nc + ic))
				edges.append(Vector2i(here, (it * np + ip) * nc + ic2))
				if it < nt:
					edges.append(Vector2i(here, ((it + 1) * np + ip) * nc + ic))


# --------------------------------------------------------------- projection
func _rot2(a: float, b: float, ang: float) -> Vector2:
	var c := cos(ang)
	var s := sin(ang)
	return Vector2(a * c - b * s, a * s + b * c)


func _apply_rotations(v: Vector4) -> Vector4:
	var r := _rot2(v.x, v.y, float(angles.get("xy", 0.0)))
	v.x = r.x
	v.y = r.y
	r = _rot2(v.x, v.z, float(angles.get("xz", 0.0)))
	v.x = r.x
	v.z = r.y
	r = _rot2(v.x, v.w, float(angles.get("xw", 0.0)))
	v.x = r.x
	v.w = r.y
	r = _rot2(v.y, v.z, float(angles.get("yz", 0.0)))
	v.y = r.x
	v.z = r.y
	r = _rot2(v.y, v.w, float(angles.get("yw", 0.0)))
	v.y = r.x
	v.w = r.y
	r = _rot2(v.z, v.w, float(angles.get("zw", 0.0)))
	v.z = r.x
	v.w = r.y
	return v


func _project(v: Vector4) -> Vector3:
	var w := v.w + w_slice
	var denom := proj_dist - w
	if denom < 0.08:
		denom = 0.08
	var s := proj_dist / denom
	return Vector3(v.x * s, v.y * s, v.z * s)


func rebuild() -> void:
	_ensure_instances()
	if verts.is_empty():
		return
	var pts: Array = []
	for v in verts:
		pts.append(_project(_apply_rotations(v as Vector4)))
	var im := ImmediateMesh.new()
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	for e in edges:
		var ei: Vector2i = e as Vector2i
		im.surface_add_vertex(pts[ei.x] as Vector3)
		im.surface_add_vertex(pts[ei.y] as Vector3)
	im.surface_end()
	lines_instance.mesh = im
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for f in faces:
		var fa: Array = f as Array
		if fa.size() < 3:
			continue
		for k in range(1, fa.size() - 1):
			st.add_vertex(pts[int(fa[0])] as Vector3)
			st.add_vertex(pts[int(fa[k])] as Vector3)
			st.add_vertex(pts[int(fa[k + 1])] as Vector3)
	faces_instance.mesh = st.commit()


# ------------------------------------------------------------- serialization
func to_dict() -> Dictionary:
	return {
		"preset": preset,
		"angles": angles.duplicate(true),
		"speeds": speeds.duplicate(true),
		"w_slice": w_slice,
		"proj_dist": proj_dist,
		"spin": spin_enabled,
		"line_color": [line_color.r, line_color.g, line_color.b, line_color.a],
		"face_color": [face_color.r, face_color.g, face_color.b, face_color.a],
	}


func from_dict(d: Dictionary) -> void:
	var angs = d.get("angles", null)
	if angs is Dictionary:
		for k in (angs as Dictionary).keys():
			angles[str(k)] = float((angs as Dictionary)[k])
	var sps = d.get("speeds", null)
	if sps is Dictionary:
		for k in (sps as Dictionary).keys():
			speeds[str(k)] = float((sps as Dictionary)[k])
	w_slice = float(d.get("w_slice", 0.0))
	proj_dist = clampf(float(d.get("proj_dist", 2.6)), 0.5, 20.0)
	spin_enabled = bool(d.get("spin", true))
	var lc = d.get("line_color", null)
	if lc is Array and (lc as Array).size() >= 3:
		var la: Array = lc as Array
		line_color = Color(float(la[0]), float(la[1]), float(la[2]),
				float(la[3]) if la.size() >= 4 else 1.0)
	var fc = d.get("face_color", null)
	if fc is Array and (fc as Array).size() >= 3:
		var fa: Array = fc as Array
		face_color = Color(float(fa[0]), float(fa[1]), float(fa[2]),
				float(fa[3]) if fa.size() >= 4 else 0.3)
	load_preset(str(d.get("preset", "tesseract")))
	apply_colors()
	rebuild()
