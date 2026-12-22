class_name ThrusterNode
extends TechComponent
## Applies a configured force (Newtons) along a local direction to the
## assembly body in SIMULATE mode. Optional PID link scales the output
## by the stabilizer correction; optional logic-gate link enables /
## disables the thruster. Drains the assembly energy pool.

func _init() -> void:
	tech_id = "thruster"


func param_defs() -> Array:
	return [
		{"name": "thrust_n", "label": "Thrust (N)", "type": "float",
			"min": 0.0, "max": 5000.0, "step": 10.0, "default": 400.0},
		{"name": "level", "label": "Level 0..1", "type": "float",
			"min": 0.0, "max": 1.0, "step": 0.05, "default": 1.0},
		{"name": "dir", "label": "Direction", "type": "vec3",
			"min": -1.0, "max": 1.0, "step": 0.1, "default": [0, 1, 0]},
		{"name": "energy_per_n_s", "label": "J per N·s", "type": "float",
			"min": 0.0, "max": 1.0, "step": 0.005, "default": 0.02},
		{"name": "link_pid", "label": "Linked to PID", "type": "bool",
			"default": false},
		{"name": "gate_linked", "label": "Gated by logic", "type": "bool",
			"default": false},
	]


func gizmo_color() -> Color:
	return Color(1.0, 0.45, 0.25)


func _make_gizmo_mesh() -> Mesh:
	var cone := CylinderMesh.new()
	cone.top_radius = 0.0
	cone.bottom_radius = 0.16
	cone.height = 0.42
	cone.radial_segments = 12
	return cone


func _orient_gizmo() -> void:
	if _gizmo == null:
		return
	var d := getv3("dir", Vector3.UP)
	if d.length_squared() < 1e-6:
		return
	_gizmo.transform.basis = Basis(Quaternion(Vector3.UP, d.normalized()))


func _tech_step(delta: float) -> void:
	var b := body()
	if b == null:
		output = 0.0
		return
	var lvl := getf("level", 1.0)
	if linked_pid != null:
		lvl *= clampf(linked_pid.output, 0.0, 2.0)
	if gate_component != null:
		lvl *= clampf(gate_component.output, 0.0, 1.0)
	var thrust := getf("thrust_n", 400.0) * lvl
	output = lvl
	if thrust <= 0.01:
		return
	var dir_local := getv3("dir", Vector3.UP)
	if dir_local.length_squared() < 1e-6:
		return
	var dir_global: Vector3 = global_transform.basis * dir_local
	dir_global = dir_global.normalized()
	var cost := thrust * getf("energy_per_n_s", 0.02) * delta
	if not has_energy(cost):
		return
	consume(cost)
	apply_force_at(dir_global * thrust, global_position)
