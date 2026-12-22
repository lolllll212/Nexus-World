class_name ProximitySensorNode
extends TechComponent
## Measures distance to the nearest other editor object. `output` is
## a 0..1 proximity level (1 at contact, 0 at/outside `radius`); the
## raw nearest distance is kept in params["nearest_m"] for display.
## Logic gates read `output` as their boolean input.

func _init() -> void:
	tech_id = "proximity_sensor"


func param_defs() -> Array:
	return [
		{"name": "radius", "label": "Radius (m)", "type": "float",
			"min": 0.5, "max": 100.0, "step": 0.5, "default": 6.0},
	]


func gizmo_color() -> Color:
	return Color(0.55, 1.0, 0.6)


func _make_gizmo_mesh() -> Mesh:
	var s := SphereMesh.new()
	var r := getf("radius", 6.0)
	s.radius = r
	s.height = r * 2.0
	s.radial_segments = 24
	s.rings = 12
	return s


func _tech_step(_delta: float) -> void:
	var radius := maxf(getf("radius", 6.0), 0.01)
	var me := assembly()
	var best := 1e18
	for n in get_tree().get_nodes_in_group("editor_objects"):
		if n == me:
			continue
		var nd := n as Node3D
		if nd == null:
			continue
		var dist := global_position.distance_to(nd.global_position)
		if dist < best:
			best = dist
	if best > 1e17:
		output = 0.0
		params["nearest_m"] = -1.0
	else:
		output = clampf(1.0 - best / radius, 0.0, 1.0)
		params["nearest_m"] = best
