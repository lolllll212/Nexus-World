class_name TechComponent
extends Node3D
## Base class for composable tech modules (thrusters, sensors, logic
## gates, ...). In EDIT mode a component is an inert marker with a
## gizmo; in SIMULATE mode _tech_step() runs every physics tick and
## may apply forces / read the world through the parent RigidBody3D
## and the shared EditorObject assembly (energy pool, sim body).
##
## Inspector schema: param_defs() returns
##   [{name, label, type: "float"|"bool"|"enum"|"vec3",
##     min, max, step, default, options}]
## The generic inspector in main.gd binds controls to these.

var tech_id: String = "component"
var params: Dictionary = {}
var output: float = 0.0
var energy_used_j: float = 0.0  # consumed during the current sim run
var linked_pid: TechComponent = null
var gate_component: TechComponent = null
var linked_a: TechComponent = null
var linked_b: TechComponent = null
var linked_object: EditorObject = null

var _gizmo: MeshInstance3D = null
var _sim_body: RigidBody3D = null


func _init() -> void:
	tech_id = "component"


func param_defs() -> Array:
	return []


func setup(p: Dictionary) -> void:
	params = p.duplicate(true)
	for d in param_defs():
		var dd: Dictionary = d as Dictionary
		var n: String = str(dd.get("name", ""))
		if n != "" and not params.has(n):
			params[n] = dd.get("default", 0.0)


func getf(pname: String, fallback: float = 0.0) -> float:
	return float(params.get(pname, fallback))


func getv3(pname: String, fallback: Vector3 = Vector3.ZERO) -> Vector3:
	var v = params.get(pname, fallback)
	if v is Array and (v as Array).size() >= 3:
		var a: Array = v as Array
		return Vector3(float(a[0]), float(a[1]), float(a[2]))
	if v is Vector3:
		return v as Vector3
	return fallback


func assembly() -> EditorObject:
	var n: Node = self
	while n != null:
		if n is EditorObject:
			return n as EditorObject
		n = n.get_parent()
	return null


func body() -> RigidBody3D:
	if _sim_body != null and is_instance_valid(_sim_body):
		return _sim_body
	var n: Node = self
	while n != null:
		if n is RigidBody3D:
			return n as RigidBody3D
		n = n.get_parent()
	return null


func consume(amount_j: float) -> void:
	energy_used_j += amount_j
	var a := assembly()
	if a != null:
		a.energy_used += amount_j
		a.energy_j = maxf(0.0, a.energy_j - amount_j)


func has_energy(amount_j: float) -> bool:
	var a := assembly()
	return a == null or a.energy_j >= amount_j


func enter_sim() -> void:
	_sim_body = body()
	energy_used_j = 0.0
	output = 0.0
	set_physics_process(true)
	_on_enter_sim()


func exit_sim() -> void:
	set_physics_process(false)
	_on_exit_sim()
	_sim_body = null


func _on_enter_sim() -> void:
	pass


func _on_exit_sim() -> void:
	pass


func _physics_process(delta: float) -> void:
	_tech_step(delta)


func _tech_step(_delta: float) -> void:
	pass


func apply_force_at(force_global: Vector3, point_global: Vector3) -> void:
	## Central force plus the equivalent torque about the body origin
	## (unambiguous across scripts, no reliance on apply_force's
	## position-space convention).
	var b := body()
	if b == null:
		return
	b.apply_central_force(force_global)
	var r: Vector3 = point_global - b.global_position
	var torque: Vector3 = r.cross(force_global)
	if torque.length_squared() > 1e-12:
		b.apply_torque(torque)


# ------------------------------------------------------------------- gizmo
func gizmo_color() -> Color:
	return Color(1.0, 0.8, 0.3)


func _make_gizmo_mesh() -> Mesh:
	var bx := BoxMesh.new()
	bx.size = Vector3(0.2, 0.2, 0.2)
	return bx


func _orient_gizmo() -> void:
	pass


func build_gizmo() -> void:
	if _gizmo != null and is_instance_valid(_gizmo):
		if _gizmo.get_parent() != null:
			_gizmo.get_parent().remove_child(_gizmo)
		_gizmo.free()
		_gizmo = null
	var mi := MeshInstance3D.new()
	mi.name = "Gizmo"
	mi.mesh = _make_gizmo_mesh()
	var m := StandardMaterial3D.new()
	var c := gizmo_color()
	m.albedo_color = Color(c.r, c.g, c.b, 0.55)
	m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.no_depth_test = true
	mi.material_override = m
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(mi)
	_gizmo = mi
	_orient_gizmo()
