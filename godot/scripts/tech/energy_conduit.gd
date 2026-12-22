class_name EnergyConduitNode
extends TechComponent
## Transfers energy (J) from a linked assembly (`link_object_name`,
## resolved by EditorFactory.link_components) into this assembly's
## pool at up to `capacity_j_s` joules per second. Wire a battery
## chassis to a thirsty drone to keep its thrusters fed.

func _init() -> void:
	tech_id = "energy_conduit"


func param_defs() -> Array:
	return [
		{"name": "capacity_j_s", "label": "Transfer (J/s)", "type": "float",
			"min": 0.0, "max": 10000.0, "step": 10.0, "default": 200.0},
		{"name": "link_object_name", "label": "Source object name",
			"type": "string", "default": ""},
	]


func gizmo_color() -> Color:
	return Color(1.0, 0.9, 0.35)


func _make_gizmo_mesh() -> Mesh:
	var bx := BoxMesh.new()
	bx.size = Vector3(0.34, 0.12, 0.12)
	return bx


func _tech_step(delta: float) -> void:
	output = 0.0
	var a := assembly()
	if a == null or linked_object == null:
		return
	var cap := getf("capacity_j_s", 200.0) * delta
	var room := maxf(0.0, a.energy_max - a.energy_j)
	var moved := minf(cap, minf(room, linked_object.energy_j))
	if moved <= 0.0:
		return
	linked_object.energy_j -= moved
	linked_object.energy_used += 0.0  # transfer is not consumption
	a.energy_j += moved
	output = clampf(moved / maxf(getf("capacity_j_s", 200.0) * delta, 1e-6),
			0.0, 1.0)
