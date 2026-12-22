class_name EditorFactory
extends RefCounted
## Static constructors that turn plain dictionaries (the serialization
## schema of SceneSerializer, or blueprint-builder output) into live
## EditorObject nodes. Shared by the interactive UI, the AI blueprint
## builder and the headless batch runner — no dependency on Main.

const TECH_IDS := ["thruster", "hinge_actuator", "proximity_sensor",
		"force_field_emitter", "energy_conduit", "logic_gate",
		"pid_stabilizer"]


static func arr3(v, fallback: Vector3) -> Vector3:
	if v is Array and (v as Array).size() >= 3:
		var a: Array = v as Array
		return Vector3(float(a[0]), float(a[1]), float(a[2]))
	if v is Vector3:
		return v as Vector3
	return fallback


static func default_size(kind: String) -> Dictionary:
	match kind:
		"sphere":
			return {"radius": 0.6}
		"cylinder":
			return {"top_radius": 0.45, "bottom_radius": 0.45, "height": 1.4}
		"capsule":
			return {"radius": 0.4, "height": 1.4}
		"torus":
			return {"inner_radius": 0.35, "outer_radius": 0.7}
		_:
			return {"size": [1.2, 1.2, 1.2]}


static func primitive_mesh(kind: String, size: Dictionary) -> Mesh:
	match kind:
		"sphere":
			var r := float(size.get("radius", 0.6))
			var m := SphereMesh.new()
			m.radius = r
			m.height = r * 2.0
			m.radial_segments = 32
			m.rings = 16
			return m
		"cylinder":
			var m := CylinderMesh.new()
			m.top_radius = float(size.get("top_radius", 0.45))
			m.bottom_radius = float(size.get("bottom_radius", 0.45))
			m.height = float(size.get("height", 1.4))
			m.radial_segments = 32
			return m
		"capsule":
			var m := CapsuleMesh.new()
			m.radius = float(size.get("radius", 0.4))
			m.height = float(size.get("height", 1.4))
			m.radial_segments = 24
			m.rings = 8
			return m
		"torus":
			var m := TorusMesh.new()
			m.inner_radius = float(size.get("inner_radius", 0.35))
			m.outer_radius = float(size.get("outer_radius", 0.7))
			m.rings = 48
			m.ring_segments = 16
			return m
		_:
			var m := BoxMesh.new()
			m.size = arr3(size.get("size", [1.2, 1.2, 1.2]), Vector3.ONE * 1.2)
			return m


static func pick_extents_for(kind: String, size: Dictionary) -> Vector3:
	var e := Vector3.ONE
	match kind:
		"sphere":
			var r := float(size.get("radius", 0.6))
			e = Vector3(r, r, r)
		"cylinder":
			var r := maxf(float(size.get("top_radius", 0.45)),
					float(size.get("bottom_radius", 0.45)))
			e = Vector3(r, float(size.get("height", 1.4)) * 0.5, r)
		"capsule":
			var r := float(size.get("radius", 0.4))
			e = Vector3(r, float(size.get("height", 1.4)) * 0.5, r)
		"torus":
			var outer := float(size.get("outer_radius", 0.7))
			var inner := float(size.get("inner_radius", 0.35))
			e = Vector3(outer, maxf((outer - inner) * 0.5, 0.05), outer)
		_:
			e = arr3(size.get("size", [1.2, 1.2, 1.2]), Vector3.ONE) * 0.5
	return Vector3(maxf(e.x, 0.05) * 1.1, maxf(e.y, 0.05) * 1.1,
			maxf(e.z, 0.05) * 1.1)


static func mat_from_dict(md: Dictionary) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	var alb = md.get("albedo", [0.8, 0.8, 0.85, 1.0])
	var col := Color(0.8, 0.8, 0.85, 1.0)
	if alb is Array and (alb as Array).size() >= 3:
		var a: Array = alb as Array
		col = Color(float(a[0]), float(a[1]), float(a[2]),
				float(a[3]) if a.size() >= 4 else 1.0)
	m.albedo_color = col
	m.roughness = float(md.get("roughness", 0.6))
	m.metallic = float(md.get("metallic", 0.0))
	if col.a < 0.999:
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	return m


static func color_from_dict(md: Dictionary) -> Color:
	var m := mat_from_dict(md)
	return m.albedo_color


static func apply_transform_dict(obj: Node3D, t: Dictionary) -> void:
	obj.position = arr3(t.get("pos", [0, 0, 0]), Vector3.ZERO)
	var rd := arr3(t.get("rot_deg", [0, 0, 0]), Vector3.ZERO)
	obj.rotation = Vector3(deg_to_rad(rd.x), deg_to_rad(rd.y), deg_to_rad(rd.z))
	var sc := arr3(t.get("scale", [1, 1, 1]), Vector3.ONE)
	obj.scale = sc


static func base_fields(obj: EditorObject, d: Dictionary) -> void:
	obj.object_id = str(d.get("id", ""))
	obj.display_name = str(d.get("name", "Object"))
	obj.dimension = int(d.get("dimension", 3))
	obj.mesh_kind = str(d.get("kind", "box"))
	obj.workplane = str(d.get("workplane", "XZ"))
	obj.size_params = (d.get("size", {}) as Dictionary).duplicate(true) \
			if d.get("size", null) is Dictionary else {}
	obj.prototype_name = str(d.get("prototype_name", ""))
	obj.source_path = str(d.get("source_path", ""))
	var cells = d.get("cells", null)
	obj.nexus_cells = (cells as Array).duplicate(true) if cells is Array else []
	var phys_v = d.get("physics", {})
	var phys: Dictionary = phys_v as Dictionary if phys_v is Dictionary else {}
	obj.phys_mass = float(phys.get("mass", 1.0))
	obj.phys_friction = float(phys.get("friction", 0.6))
	obj.phys_bounce = float(phys.get("bounce", 0.0))
	obj.phys_static = bool(phys.get("static", false))
	obj.energy_max = float(phys.get("energy_max", 1000.0))
	obj.energy_j = float(phys.get("energy_j", obj.energy_max))


## Creates a primitive EditorObject from a schema dict and adds it to
## `parent`. Components named in d["components"] are attached (unlinked;
## call link_components over the whole set afterwards).
static func create_primitive(parent: Node, d: Dictionary) -> EditorObject:
	var obj := EditorObject.new()
	base_fields(obj, d)
	var mi := MeshInstance3D.new()
	mi.name = "Visual"
	mi.mesh = primitive_mesh(obj.mesh_kind, obj.size_params)
	var mat_v = d.get("material", {})
	mi.material_override = mat_from_dict(mat_v as Dictionary if mat_v is Dictionary else {})
	obj.visual = mi
	obj.add_child(mi)
	obj.pick_extents = pick_extents_for(obj.mesh_kind, obj.size_params)
	var tr_v = d.get("transform", {})
	apply_transform_dict(obj, tr_v as Dictionary if tr_v is Dictionary else {})
	parent.add_child(obj)
	var comps_v = d.get("components", [])
	add_components(obj, comps_v as Array if comps_v is Array else [])
	return obj


static func create_hyper(parent: Node, d: Dictionary) -> EditorObject:
	var obj := EditorObject.new()
	base_fields(obj, d)
	obj.dimension = 4
	obj.mesh_kind = "hyper4d"
	var h := HyperObject4D.new()
	h.name = "Hyper"
	obj.hyper = h
	obj.add_child(h)
	var hd_v = d.get("hyper", {})
	var hd: Dictionary = hd_v as Dictionary if hd_v is Dictionary else {}
	if hd.size() > 0:
		h.from_dict(hd)
	else:
		h.load_preset("tesseract")
	var r := float(obj.size_params.get("radius", 1.0))
	obj.pick_extents = Vector3.ONE * 1.5 * r
	var tr_v2 = d.get("transform", {})
	apply_transform_dict(obj, tr_v2 as Dictionary if tr_v2 is Dictionary else {})
	parent.add_child(obj)
	var comps_v2 = d.get("components", [])
	add_components(obj, comps_v2 as Array if comps_v2 is Array else [])
	return obj


static func create_imported(parent: Node, object_id: String,
		display_name: String, scene_root: Node, pos: Vector3) -> EditorObject:
	var obj := EditorObject.new()
	obj.object_id = object_id
	obj.display_name = display_name
	obj.mesh_kind = "imported"
	obj.dimension = 3
	scene_root.name = "Visual"
	obj.visual = scene_root as MeshInstance3D
	obj.add_child(scene_root)
	parent.add_child(obj)
	obj.position = pos
	obj.pick_extents = estimate_extents(scene_root)
	return obj


static func create_nexus_prototype(parent: Node, object_id: String,
		display_name: String, prototype_name: String, cells: Array,
		pos: Vector3) -> EditorObject:
	var obj := EditorObject.new()
	obj.object_id = object_id
	obj.display_name = display_name
	obj.mesh_kind = "nexus_prototype"
	obj.dimension = 3
	obj.prototype_name = prototype_name
	obj.nexus_cells = cells.duplicate(true)
	obj.phys_static = true
	# Extents from cell bounds (prototype cells are feet-relative).
	var mn := Vector3.ZERO
	var mx := Vector3.ZERO
	for c in cells:
		var a: Array = c as Array
		if a.size() < 3:
			continue
		var v := Vector3(float(a[0]), float(a[1]), float(a[2]))
		mn = mn.min(v)
		mx = mx.max(v)
	obj.pick_extents = (mx - mn) * 0.5 + Vector3.ONE * 0.8
	parent.add_child(obj)
	obj.position = pos
	return obj


static func make_component(tech_id: String, params: Dictionary) -> TechComponent:
	var tc: TechComponent = null
	match tech_id:
		"thruster":
			tc = ThrusterNode.new()
		"hinge_actuator":
			tc = HingeActuatorNode.new()
		"proximity_sensor":
			tc = ProximitySensorNode.new()
		"force_field_emitter":
			tc = ForceFieldEmitterNode.new()
		"energy_conduit":
			tc = EnergyConduitNode.new()
		"logic_gate":
			tc = LogicGateNode.new()
		"pid_stabilizer":
			tc = PIDStabilizerNode.new()
	if tc != null:
		tc.setup(params)
	return tc


static func add_components(obj: EditorObject, comps: Array) -> Array:
	var created: Array = []
	for cv in comps:
		if not (cv is Dictionary):
			continue
		var cd: Dictionary = cv as Dictionary
		var prm_v = cd.get("params", {})
		var tc := make_component(str(cd.get("tech", "")),
				prm_v as Dictionary if prm_v is Dictionary else {})
		if tc == null:
			continue
		tc.position = arr3(cd.get("offset", [0, 0, 0]), Vector3.ZERO)
		var rd := arr3(cd.get("rot_deg", [0, 0, 0]), Vector3.ZERO)
		tc.rotation = Vector3(deg_to_rad(rd.x), deg_to_rad(rd.y), deg_to_rad(rd.z))
		obj.add_child(tc)
		tc.build_gizmo()
		created.append(tc)
	return created


## Wires component links across a set of freshly built objects:
## thrusters with link_pid/gate_linked params, logic gates to the
## first proximity sensor on the same assembly, conduits to the
## object named by link_object_name.
static func link_components(objects: Array) -> void:
	var by_name: Dictionary = {}
	for ov in objects:
		var o := ov as EditorObject
		if o != null:
			by_name[o.display_name] = o
	for ov in objects:
		var o := ov as EditorObject
		if o == null:
			continue
		var comps := o.components()
		var pid: TechComponent = null
		var gate: TechComponent = null
		var sensor: TechComponent = null
		for cv in comps:
			var c := cv as TechComponent
			if c.tech_id == "pid_stabilizer" and pid == null:
				pid = c
			elif c.tech_id == "logic_gate" and gate == null:
				gate = c
			elif c.tech_id == "proximity_sensor" and sensor == null:
				sensor = c
		for cv in comps:
			var c := cv as TechComponent
			if bool(c.params.get("link_pid", false)):
				c.linked_pid = pid
			else:
				c.linked_pid = null
			if bool(c.params.get("gate_linked", false)):
				c.gate_component = gate
			else:
				c.gate_component = null
			if c is LogicGateNode:
				c.linked_a = sensor
			if c is EnergyConduitNode:
				c.linked_object = null
				var target := str(c.params.get("link_object_name", ""))
				if target != "" and by_name.has(target):
					c.linked_object = by_name[target] as EditorObject


static func estimate_extents(root: Node) -> Vector3:
	var acc := AABB()
	var found := false
	var stack: Array = [root]
	while stack.size() > 0:
		var n: Node = stack.pop_back() as Node
		if n is MeshInstance3D:
			var mi := n as MeshInstance3D
			var a: AABB = mi.global_transform * mi.get_aabb()
			if not found:
				acc = a
				found = true
			else:
				acc = acc.merge(a)
		for c in n.get_children():
			stack.append(c)
	if not found:
		return Vector3.ONE
	var s: Vector3 = acc.size * 0.5
	return Vector3(maxf(s.x, 0.1), maxf(s.y, 0.1), maxf(s.z, 0.1))


## Builds any object from its schema dict (used by scene load).
static func create_from_dict(parent: Node, d: Dictionary) -> EditorObject:
	var kind := str(d.get("kind", "box"))
	if kind == "hyper4d":
		return create_hyper(parent, d)
	if kind == "nexus_prototype":
		var o := EditorObject.new()
		base_fields(o, d)
		o.pick_extents = Vector3.ONE * 1.5
		var tr_v3 = d.get("transform", {})
		apply_transform_dict(o, tr_v3 as Dictionary if tr_v3 is Dictionary else {})
		parent.add_child(o)
		var comps_v3 = d.get("components", [])
		add_components(o, comps_v3 as Array if comps_v3 is Array else [])
		return o
	if kind == "imported":
		var sp := str(d.get("source_path", ""))
		if sp != "" and FileAccess.file_exists(sp):
			var doc := GLTFDocument.new()
			var state := GLTFState.new()
			if doc.append_from_file(sp, state) == OK:
				var inst: Node = doc.generate_scene(state)
				if inst != null:
					var o2 := create_imported(parent, str(d.get("id", "")),
							str(d.get("name", "Object")), inst,
							arr3((d.get("transform", {}) as Dictionary).get("pos", [0, 0, 0]), Vector3.ZERO))
					base_fields(o2, d)
					var tr_v4 = d.get("transform", {})
					apply_transform_dict(o2, tr_v4 as Dictionary if tr_v4 is Dictionary else {})
					o2.pick_extents = estimate_extents(inst)
					var comps_v4 = d.get("components", [])
					add_components(o2, comps_v4 as Array if comps_v4 is Array else [])
					return o2
	return create_primitive(parent, d)
