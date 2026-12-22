class_name PIDStabilizerNode
extends TechComponent
## Scalar attitude stabilizer. Reads the assembly body's tilt from
## vertical and its angular speed, and emits a correction factor
## centred on 1.0 (thrusters flagged link_pid multiply their level by
## it): output = clamp(1 - kp*tilt + kd*spin, 0, 2). A toy PID, but
## enough to keep a wobbling drone-design upright in the sandbox —
## watch `max_tilt_deg` in the test metrics drop as you tune it.

func _init() -> void:
	tech_id = "pid_stabilizer"


func param_defs() -> Array:
	return [
		{"name": "kp", "label": "Kp (tilt gain)", "type": "float",
			"min": 0.0, "max": 10.0, "step": 0.1, "default": 1.5},
		{"name": "kd", "label": "Kd (spin damping)", "type": "float",
			"min": 0.0, "max": 10.0, "step": 0.1, "default": 0.8},
		{"name": "energy_j_s", "label": "Idle draw (J/s)", "type": "float",
			"min": 0.0, "max": 100.0, "step": 0.5, "default": 5.0},
	]


func gizmo_color() -> Color:
	return Color(0.65, 0.85, 1.0)


func _make_gizmo_mesh() -> Mesh:
	var s := SphereMesh.new()
	s.radius = 0.17
	s.height = 0.34
	s.radial_segments = 16
	s.rings = 8
	return s


func _tech_step(delta: float) -> void:
	var b := body()
	if b == null:
		output = 0.0
		return
	var up: Vector3 = b.global_transform.basis.y.normalized()
	var tilt := up.angle_to(Vector3.UP)  # radians, 0..pi
	var spin := b.angular_velocity.length()
	var raw := 1.0 - getf("kp", 1.5) * tilt + getf("kd", 0.8) * spin * 0.25
	output = clampf(raw, 0.0, 2.0)
	params["error_deg"] = rad_to_deg(tilt)
	var cost := getf("energy_j_s", 5.0) * delta
	if has_energy(cost):
		consume(cost)
