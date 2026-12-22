extends Control
## Top-down occupancy minimap fed by the bridge's 4096-char occ bitstring.
## Bit index layout matches the engine: idx = lx + 16*ly + 256*lz,
## where (lx, ly, lz) is the cell inside the agent-centred 16^3 cube.

var bits: String = ""
var slice_y: int = 8  # local ly of the displayed slice (8 == agent feet)


func set_bits(new_bits: String, ly: int) -> void:
	bits = new_bits
	slice_y = clampi(ly, 0, 15)
	queue_redraw()


func _draw() -> void:
	var w: float = size.x
	var h: float = size.y
	if w <= 1.0 or h <= 1.0:
		return
	draw_rect(Rect2(Vector2.ZERO, size), Color(0.05, 0.06, 0.09, 0.9))
	var cell: float = minf(w, h) / 16.0
	var ox: float = (w - cell * 16.0) * 0.5
	var oy: float = (h - cell * 16.0) * 0.5
	for lx in range(16):
		for lz in range(16):
			var idx: int = lx + 16 * slice_y + 256 * lz
			if idx < bits.length() and bits[idx] == "1":
				# shade by slice height: ground dim, high slices bright
				var t: float = float(slice_y) / 15.0
				var col := Color(0.25 + 0.6 * t, 0.55, 0.35 + 0.4 * t)
				draw_rect(Rect2(Vector2(ox + lx * cell, oy + lz * cell),
						Vector2(cell - 1.0, cell - 1.0)), col)
	# agent marker at cube centre (8, 8)
	var c := Vector2(ox + 8.5 * cell, oy + 8.5 * cell)
	draw_circle(c, cell * 0.45, Color(1.0, 0.85, 0.25))
	draw_line(c + Vector2(-cell, 0), c + Vector2(cell, 0), Color(0, 0, 0), 2.0)
	draw_line(c + Vector2(0, -cell), c + Vector2(0, cell), Color(0, 0, 0), 2.0)
