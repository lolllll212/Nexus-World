class_name ForceFieldEmitterNode
extends TechComponent
## Repulsion field: pushes nearby simulated bodies away from the
## emitter, with strength falling off linearly to `radius`. Mode
## "attract" pulls instead. Classic shield / hover-puck behaviour.

func _init() -> void:
	tech_id = "force_field_emitter"


func param_defs() -> Array:
	return [
		{"name": "radius", "label": "Radius (m)", "type": "float",
			"min": 0.5, "max": 60.0, "step": 0.5, "default": 5.0},
		{"name": "strength_n", "label": "Strength (N)", "type": "float",
			"min": 0.0, "max": 20000.0, "step": 50.0, "default": 800.0},
		{"name": "mode", "label": "Mode", "type": "enum",
			"options": ["repel", "attract"], "default": "repel"},
		{"name": "energy_per_ns", "label": "J per kN·s", "type": "float",
			"min": 0.0, "max": 5.0, "step": 0.05, "default": 0.4},
	]


func gizmo_color() -> Color:
	return Color(0.75, 0.55, 1.0)


func _make_gizmo_mesh() -> Mesh:
	var s := SphereMesh.new()
	var r := getf("radius", 5.0)
	s.radius = r
	s.height = r * 2.0
	s.radial_segments = 24
	s.rings = 12
	return s


func _tech_step(delta: float) -> void:
	var radius := maxf(getf("radius", 5.0), 0.01)
	var strength := getf("strength_n", 800.0)
	var sgn := 1.0
	if str(params.get("mode", "repel")) == "attract":
		sgn = -1.0
	var me := assembly()
	var total_force := 0.0
	for n in get_tree().get_nodes_in_group("editor_objects"):
		var other := n as EditorObject
		if other == null or other == me or other.sim_body == null:
			continue
		var to_other: Vector3 = other.sim_body.global_position - global_position
		var dist := to_other.length()
		if dist < 0.01 or dist > radius:
			continue
		var falloff := 1.0 - dist / radius
		var f: Vector3 = to_other.normalized() * strength * falloff * sgn
		other.sim_body.apply_central_force(f)
		total_force += f.length()
	output = clampf(total_force / 20000.0, 0.0, 1.0)
	if total_force > 0.01:
		var cost := (total_force / 1000.0) * getf("energy_per_ns", 0.4) * delta
		if has_energy(cost):
			consume(cost)
