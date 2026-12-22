class_name HingeActuatorNode
extends TechComponent
## Rotary motor: applies a constant torque about a local axis to the
## assembly body (wheels, joints, spinning rotors). Optional sine
## oscillation turns it into a swinging actuator.

func _init() -> void:
	tech_id = "hinge_actuator"


func param_defs() -> Array:
	return [
		{"name": "torque_nm", "label": "Torque (N·m)", "type": "float",
			"min": -5000.0, "max": 5000.0, "step": 10.0, "default": 300.0},
		{"name": "axis", "label": "Axis", "type": "vec3",
			"min": -1.0, "max": 1.0, "step": 0.1, "default": [0, 0, 1]},
		{"name": "oscillate", "label": "Oscillate (sine)", "type": "bool",
			"default": false},
		{"name": "osc_hz", "label": "Oscillation (Hz)", "type": "float",
			"min": 0.05, "max": 10.0, "step": 0.05, "default": 1.0},
		{"name": "energy_per_nm_s", "label": "J per N·m·s", "type": "float",
			"min": 0.0, "max": 1.0, "step": 0.005, "default": 0.01},
	]


var _phase: float = 0.0


func gizmo_color() -> Color:
	return Color(0.45, 0.85, 1.0)


func _make_gizmo_mesh() -> Mesh:
	var tor := TorusMesh.new()
	tor.inner_radius = 0.14
	tor.outer_radius = 0.24
	tor.rings = 16
	tor.ring_segments = 8
	return tor


func _orient_gizmo() -> void:
	if _gizmo == null:
		return
	var d := getv3("axis", Vector3(0, 0, 1))
	if d.length_squared() < 1e-6:
		return
	# Torus lies in the XZ plane (hole along Y): face the hole along axis.
	_gizmo.transform.basis = Basis(Quaternion(Vector3.UP, d.normalized()))


func _on_enter_sim() -> void:
	_phase = 0.0


func _tech_step(delta: float) -> void:
	var b := body()
	if b == null:
		output = 0.0
		return
	_phase += delta * getf("osc_hz", 1.0) * TAU
	var gain := 1.0
	if bool(params.get("oscillate", false)):
		gain = sin(_phase)
	var torque := getf("torque_nm", 300.0) * gain
	output = torque / 5000.0
	if absf(torque) <= 0.01:
		return
	var axis_local := getv3("axis", Vector3(0, 0, 1))
	if axis_local.length_squared() < 1e-6:
		return
	var axis_global: Vector3 = global_transform.basis * axis_local
	axis_global = axis_global.normalized()
	var cost := absf(torque) * getf("energy_per_nm_s", 0.01) * delta
	if not has_energy(cost):
		return
	consume(cost)
	b.apply_torque(axis_global * torque)
