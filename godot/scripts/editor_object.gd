class_name EditorObject
extends Node3D
## One editable object in the Godot stage (Phase 2/3): a primitive
## mesh, a 4D hyper-object projection, an imported GLB assembly, or a
## `nexus_prototype` bound to engine voxels (its visuals come from
## the bridge-exported world GLB; deletion clears those voxels).
##
## Node layout:
##   EditorObject (this)
##    |- Visual (MeshInstance3D)      [primitives / imported]
##    |- HyperObject4D                [4D objects]
##    |- TechComponent children...    [thrusters, sensors, ...]
## In SIMULATE the visual/component children are reparented under a
## SimBody RigidBody3D by SimHarness (identity locals carry over).

var object_id: String = ""
var display_name: String = "Object"
var dimension: int = 3  # 2 = planar workplane construct, 3 = solid, 4 = hyper
var mesh_kind: String = "box"
var size_params: Dictionary = {}
var workplane: String = "XZ"  # for dimension-2 constructs: "XZ" or "XY"
var pick_extents: Vector3 = Vector3.ONE
var phys_mass: float = 1.0
var phys_friction: float = 0.6
var phys_bounce: float = 0.0
var phys_static: bool = false
var energy_j: float = 1000.0
var energy_max: float = 1000.0
var energy_used: float = 0.0
var nexus_cells: Array = []  # [[x,y,z,mat], ...] for nexus prototypes
var prototype_name: String = ""
var source_path: String = ""

var visual: MeshInstance3D = null
var hyper: HyperObject4D = null
var sim_body: RigidBody3D = null
var sim_static_body: StaticBody3D = null


func _ready() -> void:
	add_to_group("editor_objects")


func components() -> Array:
	var out: Array = []
	for c in get_children():
		if c is TechComponent:
			out.append(c)
	return out


func find_child_meshes() -> Array:
	## Loose MeshInstance3D children; for imported GLBs the whole
	## subtree counts (used for selection highlight + material edits).
	var out: Array = []
	for c in get_children():
		if c is MeshInstance3D and c != visual:
			out.append(c)
	if mesh_kind == "imported":
		for c in get_children():
			_collect_meshes(c, out)
	return out


func _collect_meshes(n: Node, out: Array) -> void:
	if n == visual:
		return
	if n is MeshInstance3D and not out.has(n):
		out.append(n)
	for c in n.get_children():
		_collect_meshes(c, out)


func visual_instances() -> Array:
	var out: Array = []
	if visual != null:
		out.append(visual)
	if hyper != null:
		if hyper.lines_instance != null:
			out.append(hyper.lines_instance)
		if hyper.faces_instance != null:
			out.append(hyper.faces_instance)
	for c in find_child_meshes():
		out.append(c)
	return out


func set_material_params(albedo: Color, rough: float, metal: float) -> void:
	if hyper != null:
		# Hyper-objects keep their hologram shading; tint follows albedo.
		hyper.line_color = Color(albedo.r, albedo.g, albedo.b, 1.0)
		hyper.face_color = Color(albedo.r, albedo.g, albedo.b, 0.30)
		hyper.apply_colors()
	for mi_v in visual_instances():
		if hyper != null and (mi_v == hyper.lines_instance or mi_v == hyper.faces_instance):
			continue
		var mi := mi_v as MeshInstance3D
		var m := StandardMaterial3D.new()
		m.albedo_color = albedo
		m.roughness = rough
		m.metallic = metal
		if albedo.a < 0.999:
			m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		mi.material_override = m


func get_material_params() -> Dictionary:
	for mi_v in visual_instances():
		var mi := mi_v as MeshInstance3D
		if hyper != null and (mi == hyper.lines_instance or mi == hyper.faces_instance):
			continue
		var m = mi.material_override
		if m is StandardMaterial3D:
			var sm := m as StandardMaterial3D
			return {
				"albedo": [sm.albedo_color.r, sm.albedo_color.g,
						sm.albedo_color.b, sm.albedo_color.a],
				"roughness": sm.roughness,
				"metallic": sm.metallic,
			}
	if hyper != null:
		return {
			"albedo": [hyper.line_color.r, hyper.line_color.g,
					hyper.line_color.b, 1.0],
			"roughness": 0.5,
			"metallic": 0.0,
		}
	return {"albedo": [0.8, 0.8, 0.85, 1.0], "roughness": 0.6, "metallic": 0.0}


func to_dict() -> Dictionary:
	var d := {
		"id": object_id,
		"name": display_name,
		"dimension": dimension,
		"kind": mesh_kind,
		"workplane": workplane,
		"transform": {
			"pos": [position.x, position.y, position.z],
			"rot_deg": [rad_to_deg(rotation.x), rad_to_deg(rotation.y),
					rad_to_deg(rotation.z)],
			"scale": [scale.x, scale.y, scale.z],
		},
		"size": size_params.duplicate(true),
		"material": get_material_params(),
		"physics": {
			"mass": phys_mass,
			"friction": phys_friction,
			"bounce": phys_bounce,
			"static": phys_static,
			"energy_j": energy_j,
			"energy_max": energy_max,
		},
		"components": [],
		"cells": nexus_cells.duplicate(true),
		"prototype_name": prototype_name,
		"source_path": source_path,
	}
	for cv in components():
		var tc := cv as TechComponent
		d["components"].append({
			"tech": tc.tech_id,
			"params": tc.params.duplicate(true),
			"offset": [tc.position.x, tc.position.y, tc.position.z],
			"rot_deg": [rad_to_deg(tc.rotation.x), rad_to_deg(tc.rotation.y),
					rad_to_deg(tc.rotation.z)],
		})
	if hyper != null:
		d["hyper"] = hyper.to_dict()
	return d
