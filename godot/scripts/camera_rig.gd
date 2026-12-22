class_name CameraRig
extends Node3D
## Orbital camera pivot (Phase 1): middle/right-drag orbit,
## Shift+drag pan, scroll-wheel zoom, focus_on(). State is damped
## toward the desired yaw/pitch/distance/target. Input itself is
## routed by Main from StageContainer.gui_input (so picking, drag and
## orbit share one coordinate space); this rig only owns the math.

var target: Vector3 = Vector3.ZERO
var _yaw: float = 0.7
var _pitch: float = 0.5
var _dist: float = 15.0
var _t_target: Vector3 = Vector3.ZERO
var _t_yaw: float = 0.7
var _t_pitch: float = 0.5
var _t_dist: float = 15.0
var camera: Camera3D = null


func _ready() -> void:
	camera = get_node_or_null("Camera3D") as Camera3D
	if camera == null:
		camera = Camera3D.new()
		camera.name = "Camera3D"
		add_child(camera)
	camera.fov = 58.0
	camera.far = 900.0
	camera.current = true
	_snap()


func get_camera() -> Camera3D:
	return camera


func _snap() -> void:
	target = _t_target
	_yaw = _t_yaw
	_pitch = _t_pitch
	_dist = _t_dist
	_apply()


func _process(delta: float) -> void:
	var w := clampf(delta * 9.0, 0.0, 1.0)
	target = target.lerp(_t_target, w)
	_yaw = lerpf(_yaw, _t_yaw, w)
	_pitch = lerpf(_pitch, _t_pitch, w)
	_dist = lerpf(_dist, _t_dist, w)
	_apply()


func _apply() -> void:
	global_position = target
	rotation = Vector3(-_pitch, _yaw, 0.0)
	if camera != null:
		camera.position = Vector3(0, 0, _dist)


func orbit(dyaw: float, dpitch: float) -> void:
	_t_yaw -= dyaw
	_t_pitch = clampf(_t_pitch - dpitch, -1.2, 1.45)


func pan_pixels(rel: Vector2) -> void:
	var k := _t_dist * 0.0016
	var right: Vector3 = global_transform.basis.x
	var up: Vector3 = global_transform.basis.y
	_t_target += (-right * rel.x + up * rel.y) * k
	_t_target.y = clampf(_t_target.y, -1.0, 250.0)


func zoom_by(factor: float) -> void:
	_t_dist = clampf(_t_dist * factor, 2.5, 180.0)


func set_target(p: Vector3) -> void:
	_t_target = p


func focus_on(point: Vector3, radius: float) -> void:
	_t_target = point
	_t_dist = clampf(radius * 3.4 + 2.0, 4.0, 140.0)


func current_target() -> Vector3:
	return _t_target


func current_distance() -> float:
	return _t_dist
