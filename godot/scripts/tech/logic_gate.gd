class_name LogicGateNode
extends TechComponent
## Boolean gate over two inputs. Inputs come from linked components
## (a proximity sensor is auto-linked as input A by
## EditorFactory.link_components) or from the manual in_a/in_b
## sliders. `output` (0 or 1) multiplicatively gates any thruster
## flagged gate_linked.

func _init() -> void:
	tech_id = "logic_gate"


func param_defs() -> Array:
	return [
		{"name": "gate", "label": "Gate", "type": "enum",
			"options": ["AND", "OR", "NOT", "XOR"], "default": "AND"},
		{"name": "in_a", "label": "Input A (manual)", "type": "float",
			"min": 0.0, "max": 1.0, "step": 1.0, "default": 1.0},
		{"name": "in_b", "label": "Input B (manual)", "type": "float",
			"min": 0.0, "max": 1.0, "step": 1.0, "default": 1.0},
	]


func gizmo_color() -> Color:
	return Color(0.4, 0.95, 0.9)


func _make_gizmo_mesh() -> Mesh:
	var c := CylinderMesh.new()
	c.top_radius = 0.16
	c.bottom_radius = 0.16
	c.height = 0.1
	c.radial_segments = 6
	return c


func _input_value(linked: TechComponent, manual: float) -> bool:
	if linked != null:
		return linked.output > 0.5
	return manual > 0.5


func _tech_step(_delta: float) -> void:
	var a := _input_value(linked_a, getf("in_a", 1.0))
	var b := _input_value(linked_b, getf("in_b", 1.0))
	var r := false
	match str(params.get("gate", "AND")):
		"AND":
			r = a and b
		"OR":
			r = a or b
		"NOT":
			r = not a
		"XOR":
			r = a != b
		_:
			r = a and b
	output = 1.0 if r else 0.0
