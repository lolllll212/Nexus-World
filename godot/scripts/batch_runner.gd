extends SceneTree
## Headless batch runner (Phase 5): evaluates many designs with
## fast-forwarded physics and writes per-design metric results.
##
##   godot --headless --path godot \
##       --script res://scripts/batch_runner.gd -- \
##       --designs designs.json --out results.json \
##       --seconds 3 --timescale 20
##
## designs.json shapes (any of):
##   {"designs": [{"name": "...", "blueprint": {...}}, ...]}
##   [{"name": "...", "scene": <nexus_scene dict>}, ...]
##   [{"name": "...", "text": "build a drone ..."}, ...]
## results.json: {"results": [{"name", "ok", "verdict", "metrics",
##                             "errors"}]}
## Run several in parallel by launching multiple godot processes
## (python/batch_client.py wraps this).

func _init() -> void:
	_run()


func _args() -> Dictionary:
	var out: Dictionary = {}
	var argv := OS.get_cmdline_user_args()
	var i := 0
	while i < argv.size():
		var a := str(argv[i])
		if a.begins_with("--") and i + 1 < argv.size():
			out[a] = str(argv[i + 1])
			i += 2
		else:
			i += 1
	return out


func _run() -> void:
	var args := _args()
	var designs_path := str(args.get("--designs", ""))
	var out_path := str(args.get("--out", "results.json"))
	var seconds := float(args.get("--seconds", "3.0"))
	var timescale := clampf(float(args.get("--timescale", "20.0")), 0.1, 200.0)
	var world := Node3D.new()
	world.name = "BatchWorld"
	root.add_child(world)
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-50, -30, 0)
	world.add_child(light)
	var harness := SimHarness.new()
	world.add_child(harness)
	var designs: Array = []
	if designs_path.is_empty() or not FileAccess.file_exists(designs_path):
		printerr("batch_runner: designs file not found: ", designs_path)
		quit(2)
		return
	var f := FileAccess.open(designs_path, FileAccess.READ)
	if f == null:
		printerr("batch_runner: cannot open ", designs_path)
		quit(2)
		return
	var parsed = JSON.parse_string(f.get_as_text())
	if parsed is Dictionary and (parsed as Dictionary).has("designs"):
		designs = (parsed as Dictionary)["designs"] as Array
	elif parsed is Array:
		designs = parsed as Array
	else:
		printerr("batch_runner: expected {designs:[...]} or [...]")
		quit(2)
		return
	Engine.time_scale = timescale
	Engine.max_physics_steps_per_frame = 64
	var results: Array = []
	var di := 0
	for dv in designs:
		results.append(await _run_design(world, harness, dv, di, seconds))
		di += 1
	Engine.time_scale = 1.0
	Engine.max_physics_steps_per_frame = 8
	var outf := FileAccess.open(out_path, FileAccess.WRITE)
	if outf != null:
		outf.store_string(JSON.stringify({"results": results}, "\t"))
		outf.close()
	print("batch_runner: wrote ", results.size(), " results to ", out_path)
	quit(0)


func _clear_designs(world: Node3D) -> void:
	for c in world.get_children():
		if str(c.name).begins_with("Design"):
			world.remove_child(c)
			c.queue_free()


func _run_design(world: Node3D, harness: SimHarness, dv, idx: int,
		seconds: float) -> Dictionary:
	_clear_designs(world)
	await physics_frame
	await physics_frame
	var rec := {"name": "design_%d" % idx, "ok": false, "verdict": "error",
			"metrics": {}, "errors": [] as Array}
	if not (dv is Dictionary):
		rec["errors"] = ["design entry must be an object"]
		return rec
	var dd: Dictionary = dv as Dictionary
	rec["name"] = str(dd.get("name", rec["name"]))
	var droot := Node3D.new()
	droot.name = "Design_%d" % idx
	world.add_child(droot)
	var roots: Array = []
	if dd.has("scene"):
		var errs := SceneSerializer.validate(dd.get("scene"))
		if not errs.is_empty():
			rec["errors"] = errs
			_clear_designs(world)
			return rec
		var sc: Dictionary = dd.get("scene") as Dictionary
		for ov in (sc.get("objects", []) as Array):
			roots.append(EditorFactory.create_from_dict(droot,
					ov as Dictionary))
		EditorFactory.link_components(roots)
	elif dd.has("blueprint") or dd.has("text"):
		var bp: Dictionary = {}
		if dd.has("text"):
			bp = BlueprintBuilder.parse_text(str(dd.get("text", "")))
		else:
			var bpv = dd.get("blueprint")
			if bpv is Dictionary:
				bp = bpv as Dictionary
			else:
				rec["errors"] = ["blueprint must be an object"]
				_clear_designs(world)
				return rec
		var built := BlueprintBuilder.build_assembly(droot, bp,
				Vector3(0, 2.0, 0), "batch%d_" % idx)
		roots = built.get("roots", []) as Array
		rec["errors"] = built.get("errors", []) as Array
	else:
		rec["errors"] = ["design needs 'scene', 'blueprint' or 'text'"]
		_clear_designs(world)
		return rec
	await physics_frame
	harness.enter_simulation(roots, world)
	var steps := int(maxf(seconds, 0.1) * float(Engine.physics_ticks_per_second))
	for i in range(steps):
		await physics_frame
		if i % 240 == 0:
			print("batch_runner: ", rec["name"], " step ", i, "/", steps)
	var metrics: Dictionary = harness.get_metrics()
	harness.exit_simulation()
	rec["metrics"] = metrics
	rec["ok"] = true
	var tilt := float(metrics.get("max_tilt_deg", 0.0))
	var disp := float(metrics.get("max_displacement_m", 0.0))
	if tilt < 25.0 and disp < 6.0:
		rec["verdict"] = "stable"
	elif tilt < 60.0:
		rec["verdict"] = "moved"
	else:
		rec["verdict"] = "unstable"
	print("batch_runner: ", rec["name"], " -> ", rec["verdict"],
			" tilt=", tilt, " disp=", disp)
	return rec
