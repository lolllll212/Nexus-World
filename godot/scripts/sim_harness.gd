class_name SimHarness
extends Node
## SIMULATE-mode manager (Phase 5). enter_simulation() wraps every
## dynamic editor object in a RigidBody3D (reparenting its visual +
## tech-component children under the body — their local transforms
## are relative to the object origin either way, so nothing shifts),
## lays a physics floor, wakes all components, and tracks metrics:
## displacement, tilt from vertical, top speed, energy consumed.
## exit_simulation() moves the children back and frees the bodies,
## restoring the exact edit-mode layout (Main additionally records
## the pre-sim snapshot JSON, per the phase plan).

var active: bool = false
var gravity_scale: float = 1.0
var floor_y: float = 0.0
var objects: Array = []
var sim_steps: int = 0

var _starts: Dictionary = {}
var _metrics: Dictionary = {}
var _floor_body: StaticBody3D = null


func sim_time_s() -> float:
	return float(sim_steps) / float(maxi(Engine.physics_ticks_per_second, 1))


func get_metrics() -> Dictionary:
	return _metrics.duplicate(true)


func enter_simulation(p_objects: Array, world_parent: Node) -> void:
	if active:
		return
	objects = p_objects.duplicate()
	_starts.clear()
	_ensure_floor(world_parent)
	for ov in objects:
		if not is_instance_valid(ov):
			continue
		var obj := ov as EditorObject
		if obj == null or obj.mesh_kind == "nexus_prototype":
			continue
		var body_node: Node3D = null
		if obj.phys_static:
			var sb := StaticBody3D.new()
			body_node = sb
			obj.sim_static_body = sb
		else:
			var rb := RigidBody3D.new()
			rb.mass = maxf(obj.phys_mass, 0.01)
			rb.can_sleep = false
			rb.gravity_scale = gravity_scale
			var pm := PhysicsMaterial.new()
			pm.friction = obj.phys_friction
			pm.bounce = obj.phys_bounce
			rb.physics_material_override = pm
			body_node = rb
			obj.sim_body = rb
		body_node.name = "SimBody"
		obj.add_child(body_node)
		for child in _movable_children(obj):
			obj.remove_child(child)
			body_node.add_child(child)
		var cs := CollisionShape3D.new()
		var box := BoxShape3D.new()
		var e: Vector3 = obj.pick_extents * 2.0
		box.size = Vector3(maxf(e.x, 0.1), maxf(e.y, 0.1), maxf(e.z, 0.1))
		cs.shape = box
		body_node.add_child(cs)
		if obj.sim_body != null:
			_starts[obj.object_id] = obj.sim_body.global_position
		for cv in obj.components():
			(cv as TechComponent).enter_sim()
	sim_steps = 0
	_metrics = _blank_metrics()
	active = true
	set_physics_process(true)


func exit_simulation() -> void:
	if not active:
		return
	for ov in objects:
		if not is_instance_valid(ov):
			continue
		var obj := ov as EditorObject
		if obj == null:
			continue
		for cv in obj.components():
			(cv as TechComponent).exit_sim()
		var body_node: Node = null
		if obj.sim_body != null:
			body_node = obj.sim_body
		elif obj.sim_static_body != null:
			body_node = obj.sim_static_body
		if body_node != null and is_instance_valid(body_node):
			var kids: Array = body_node.get_children().duplicate()
			for k in kids:
				if k is CollisionShape3D:
					continue
				body_node.remove_child(k)
				obj.add_child(k)
			if body_node.get_parent() != null:
				body_node.get_parent().remove_child(body_node)
			body_node.free()
		obj.sim_body = null
		obj.sim_static_body = null
	if _floor_body != null:
		if _floor_body.get_parent() != null:
			_floor_body.get_parent().remove_child(_floor_body)
		_floor_body.free()
		_floor_body = null
	active = false
	set_physics_process(false)


func _physics_process(_delta: float) -> void:
	if not active:
		return
	sim_steps += 1
	var max_disp := 0.0
	var max_tilt := 0.0
	var top_speed := 0.0
	var energy := 0.0
	for ov in objects:
		if not is_instance_valid(ov):
			continue
		var obj := ov as EditorObject
		energy += obj.energy_used
		if obj.sim_body == null or not is_instance_valid(obj.sim_body):
			continue
		var b := obj.sim_body
		if _starts.has(obj.object_id):
			var st: Vector3 = _starts[obj.object_id] as Vector3
			max_disp = maxf(max_disp, b.global_position.distance_to(st))
		var up: Vector3 = b.global_transform.basis.y.normalized()
		max_tilt = maxf(max_tilt, rad_to_deg(up.angle_to(Vector3.UP)))
		top_speed = maxf(top_speed, b.linear_velocity.length())
	_metrics = {
		"sim_time_s": sim_time_s(),
		"max_displacement_m": max_disp,
		"max_tilt_deg": max_tilt,
		"top_speed_mps": top_speed,
		"energy_used_j": energy,
		"steps": sim_steps,
	}


func _blank_metrics() -> Dictionary:
	return {
		"sim_time_s": 0.0,
		"max_displacement_m": 0.0,
		"max_tilt_deg": 0.0,
		"top_speed_mps": 0.0,
		"energy_used_j": 0.0,
		"steps": 0,
	}


func _movable_children(obj: EditorObject) -> Array:
	var out: Array = []
	for c in obj.get_children():
		if c == obj.sim_body or c == obj.sim_static_body:
			continue
		if c.name == "SimBody":
			continue
		if c is TechComponent or c == obj.visual or c == obj.hyper \
				or c is MeshInstance3D or c.name == "Visual":
			out.append(c)
	return out


func _ensure_floor(world_parent: Node) -> void:
	if _floor_body != null and is_instance_valid(_floor_body):
		return
	_floor_body = StaticBody3D.new()
	_floor_body.name = "SimFloor"
	var cs := CollisionShape3D.new()
	cs.shape = WorldBoundaryShape3D.new()
	_floor_body.add_child(cs)
	_floor_body.position = Vector3(0.0, floor_y, 0.0)
	world_parent.add_child(_floor_body)
